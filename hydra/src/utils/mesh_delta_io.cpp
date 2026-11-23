#include "hydra/utils/mesh_delta_io.h"

#include <array>
#include <cstring>
#include <fstream>
#include <stdexcept>

#include "hydra/utils/pgmo_mesh_traits.h"
#include "hydra/utils/temp_path.h"

namespace hydra {
namespace {

using kimera_pgmo::MeshDelta;
constexpr std::array<char, 8> kMagic{'H', 'Y', 'D', 'R', 'A', '0', '0', '2'};
constexpr std::array<char, 8> kLegacyMagic{'H', 'Y', 'D', 'R', 'A', '0', '0', '1'};

// Fixed-width little-endian fields avoid native padding and JSON allocations.
class Writer {
 public:
  explicit Writer(std::ostream& stream) : stream_(stream) {}

  template <typename T>
  void integer(T value) {
    if (used_ + sizeof(T) > buffer_.size()) {
      flush();
    }

    for (size_t i = 0; i < sizeof(T); ++i) {
      buffer_[used_] = static_cast<char>((value >> (8 * i)) & 0xff);
      ++used_;
    }
  }

  void floating(float value) {
    uint32_t bits;
    std::memcpy(&bits, &value, sizeof(bits));
    integer(bits);
  }

  void flush() {
    stream_.write(buffer_.data(), used_);
    used_ = 0;
    if (!stream_) {
      throw std::runtime_error("Failed to write a frontend mesh delta");
    }
  }

 private:
  std::ostream& stream_;
  std::array<char, 65536> buffer_;
  size_t used_ = 0;
};

class Reader {
 public:
  explicit Reader(std::istream& stream) : stream_(stream) {}

  template <typename T>
  T integer() {
    std::array<unsigned char, sizeof(T)> bytes;
    stream_.read(reinterpret_cast<char*>(bytes.data()), bytes.size());
    if (!stream_) {
      throw std::runtime_error("Truncated frontend mesh delta");
    }

    uint64_t value = 0;
    for (size_t i = 0; i < bytes.size(); ++i) {
      value |= static_cast<uint64_t>(bytes[i]) << (8 * i);
    }

    return static_cast<T>(value);
  }

  float floating() {
    const auto bits = integer<uint32_t>();
    float value;
    std::memcpy(&value, &bits, sizeof(value));
    return value;
  }

 private:
  std::istream& stream_;
};

}  // namespace

void writeMeshDelta(std::ostream& output, const MeshDelta& delta) {
  output.write(kMagic.data(), kMagic.size());
  Writer writer(output);
  const auto& fields = delta.vertex_properties();
  writer.integer<uint8_t>(fields.has_color | (fields.has_stamp << 1) |
                          (fields.has_label << 2) | (fields.has_first_seen_stamp << 3));
  writer.integer<uint64_t>(delta.timestamp_ns);
  writer.integer<uint16_t>(delta.info.sequence_number);
  writer.integer<uint64_t>(delta.info.prev_active_vertices);
  writer.integer<uint64_t>(delta.info.prev_active_faces);
  writer.integer<uint8_t>(delta.info.prev_to_curr != nullptr);
  writer.integer<uint64_t>(delta.getNumArchivedVertices());
  writer.integer<uint64_t>(delta.getNumVertices());
  writer.integer<uint64_t>(delta.getNumArchivedFaces());
  writer.integer<uint64_t>(delta.getNumActiveFaces());
  writer.integer<uint64_t>(delta.info.prev_to_curr ? delta.info.prev_to_curr->size()
                                                   : 0);
  if (delta.info.prev_to_curr) {
    for (const auto& [previous, current] : *delta.info.prev_to_curr) {
      writer.integer<uint64_t>(previous);
      writer.integer<uint64_t>(current);
    }
  }

  for (size_t i = 0; i < delta.getNumVertices(); ++i) {
    const auto& vertex = delta.getVertex(i);
    const auto& traits = vertex.traits;
    writer.floating(vertex.pos.x());
    writer.floating(vertex.pos.y());
    writer.floating(vertex.pos.z());
    for (const auto channel : traits.color) {
      writer.integer<uint8_t>(channel);
    }

    writer.integer<uint64_t>(traits.stamp);
    writer.integer<uint32_t>(traits.label);
    writer.integer<uint64_t>(traits.first_seen_stamp);
  }

  for (size_t i = 0; i < delta.getNumFaces(); ++i) {
    for (const auto index : delta.getFace(i)) {
      writer.integer<uint64_t>(index);
    }
  }

  writer.flush();
}

MeshDelta::Ptr readMeshDelta(std::istream& input) {
  if (input.peek() == std::char_traits<char>::eof()) {
    if (input.bad()) {
      throw std::runtime_error("Failed to read a frontend mesh delta");
    }

    return nullptr;
  }

  std::array<char, kMagic.size()> magic;
  input.read(magic.data(), magic.size());
  if (!input || (magic != kMagic && magic != kLegacyMagic)) {
    throw std::runtime_error("Invalid frontend mesh delta header or version");
  }

  Reader reader(input);
  const bool legacy = magic == kLegacyMagic;
  kimera_pgmo::traits::VertexProperties properties;
  if (!legacy) {
    const auto flags = reader.integer<uint8_t>();
    properties = {bool(flags & 1), bool(flags & 2), bool(flags & 4), bool(flags & 8)};
  }

  const auto timestamp = reader.integer<uint64_t>();
  MeshDelta::TrackingInfo info;
  info.sequence_number = reader.integer<uint16_t>();
  info.prev_active_vertices = reader.integer<uint64_t>();
  info.prev_active_faces = reader.integer<uint64_t>();
  const auto has_remapping = reader.integer<uint8_t>();
  const auto archived = reader.integer<uint64_t>();
  const auto vertices = reader.integer<uint64_t>();
  const auto archived_faces = reader.integer<uint64_t>();
  const auto active_faces = reader.integer<uint64_t>();
  const auto remap_size = reader.integer<uint64_t>();
  if (has_remapping) {
    info.prev_to_curr = std::make_shared<std::map<size_t, size_t>>();
    for (size_t i = 0; i < remap_size; ++i) {
      const auto previous = reader.integer<uint64_t>();
      const auto current = reader.integer<uint64_t>();
      info.prev_to_curr->emplace_hint(info.prev_to_curr->end(), previous, current);
    }
  } else if (remap_size) {
    throw std::runtime_error("Unexpected mesh delta remapping");
  }

  if (archived > vertices) {
    throw std::runtime_error("Invalid archived vertex count in mesh delta");
  }

  MeshDelta::Ptr delta;
  if (!legacy) {
    delta = std::make_unique<MeshDelta>(info, properties);
  }

  for (size_t i = 0; i < vertices; ++i) {
    Eigen::Vector3f point;
    for (int axis = 0; axis < 3; ++axis) {
      point[axis] = reader.floating();
    }

    if (legacy) {
      const auto flags = reader.integer<uint8_t>();
      properties = {bool(flags & 1), bool(flags & 2), bool(flags & 4), bool(flags & 8)};
      if (!delta) {
        delta = std::make_unique<MeshDelta>(info, properties);
      } else if (properties != delta->vertex_properties()) {
        throw std::runtime_error("Inconsistent vertex fields in legacy mesh delta");
      }
    }

    kimera_pgmo::traits::VertexData traits;
    for (auto& channel : traits.color) {
      channel = reader.integer<uint8_t>();
    }

    traits.stamp = reader.integer<uint64_t>();
    traits.label = reader.integer<uint32_t>();
    traits.first_seen_stamp = reader.integer<uint64_t>();
    delta->addVertex(point, traits, i < archived);
  }

  if (!delta) {
    delta = std::make_unique<MeshDelta>(info, properties);
  }

  delta->timestamp_ns = timestamp;
  for (size_t i = 0; i < archived_faces + active_faces; ++i) {
    kimera_pgmo::traits::Face face;
    for (auto& index : face) {
      index = reader.integer<uint64_t>();
    }

    delta->addFace(face, i < archived_faces);
  }

  return delta;
}

spark_dsg::Mesh::Ptr loadMeshDeltaLog(const std::filesystem::path& path) {
  std::ifstream input(path, std::ios::binary);
  if (!input) {
    throw std::runtime_error("Cannot open frontend mesh deltas: " + path.string());
  }

  spark_dsg::Mesh::Ptr mesh;
  kimera_pgmo::MeshOffsetInfo offsets;
  while (const auto delta = readMeshDelta(input)) {
    if (!mesh || mesh->empty()) {
      const auto& flags = delta->vertex_properties();
      mesh = std::make_shared<spark_dsg::Mesh>(flags.has_color,
                                               flags.has_stamp,
                                               flags.has_label,
                                               flags.has_first_seen_stamp);
    }

    delta->updateMesh(*mesh, offsets);
  }

  return mesh ? mesh : std::make_shared<spark_dsg::Mesh>();
}

struct MeshDeltaLog::Impl {
  static utils::TempFile createFile(const std::filesystem::path& directory) {
    if (!std::filesystem::is_directory(directory)) {
      throw std::runtime_error("Frontend mesh recording directory does not exist: " +
                               directory.string());
    }

    return utils::TempFile(directory, ".mesh-deltas-", true);
  }

  explicit Impl(const std::filesystem::path& directory)
      : file(createFile(directory)), output(file.path, std::ios::binary) {
    output.exceptions(std::ios::failbit | std::ios::badbit);
  }

  utils::TempFile file;
  std::ofstream output;
};

MeshDeltaLog::MeshDeltaLog(const std::filesystem::path& directory)
    : impl_(std::make_unique<Impl>(directory)) {}
MeshDeltaLog::~MeshDeltaLog() = default;

void MeshDeltaLog::append(const MeshDelta& delta) {
  writeMeshDelta(impl_->output, delta);
  impl_->output.flush();
}

void MeshDeltaLog::save(const std::filesystem::path& path) const {
  impl_->output.flush();
  if (std::filesystem::absolute(path).lexically_normal() == impl_->file.path) {
    return;
  }

  const auto temporary = Impl::createFile(path.parent_path());
  std::filesystem::copy_file(impl_->file.path,
                             temporary.path,
                             std::filesystem::copy_options::overwrite_existing);
  std::filesystem::rename(temporary.path, path);
}

}  // namespace hydra
