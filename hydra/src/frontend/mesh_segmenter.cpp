/* -----------------------------------------------------------------------------
 * Copyright 2022 Massachusetts Institute of Technology.
 * All Rights Reserved
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 *  1. Redistributions of source code must retain the above copyright notice,
 *     this list of conditions and the following disclaimer.
 *
 *  2. Redistributions in binary form must reproduce the above copyright notice,
 *     this list of conditions and the following disclaimer in the documentation
 *     and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 *
 * Research was sponsored by the United States Air Force Research Laboratory and
 * the United States Air Force Artificial Intelligence Accelerator and was
 * accomplished under Cooperative Agreement Number FA8750-19-2-1000. The views
 * and conclusions contained in this document are those of the authors and should
 * not be interpreted as representing the official policies, either expressed or
 * implied, of the United States Air Force or the U.S. Government. The U.S.
 * Government is authorized to reproduce and distribute reprints for Government
 * purposes notwithstanding any copyright notation herein.
 * -------------------------------------------------------------------------- */
#include "hydra/frontend/mesh_segmenter.h"

#include <config_utilities/config.h>
#include <config_utilities/types/enum.h>
#include <config_utilities/validation.h>
#include <spark_dsg/bounding_box_extraction.h>
#include <yaml-cpp/yaml.h>

#include <deque>
#include <nlohmann/json.hpp>
#include <numeric>

#include "hydra/frontend/mesh_block_utils.h"
#include "hydra/utils/mesh_utilities.h"
#include "hydra/utils/nearest_neighbor_utilities.h"
#include "hydra/utils/timing_utilities.h"

namespace hydra {
namespace {

struct OptionalVolumeConversion {
  static YAML::Node toIntermediate(const std::optional<double>& value, std::string&) {
    return value ? YAML::Node(*value) : YAML::Node();
  }

  static void fromIntermediate(const YAML::Node& value,
                               std::optional<double>& result,
                               std::string& error) {
    if (value.IsNull()) {
      result.reset();
      return;
    }

    try {
      result = value.as<double>();
    } catch (const YAML::Exception& e) {
      error = e.what();
    }
  }
};

using spark_dsg::NodeId;
using spark_dsg::ObjectNodeAttributes;
using spark_dsg::SceneGraph;
using PieceId = size_t;

struct Piece {
  uint32_t label;
  std::vector<Eigen::Vector3f> points;
  std::unique_ptr<PointNeighborSearch> search;
  std::set<PieceId> neighbors;
  std::optional<NodeId> object;
};

struct Object {
  uint32_t label;
  std::set<PieceId> pieces;
  std::vector<Eigen::Vector3f> archived;
  ObjectNodeAttributes attrs;
  bool published = false;
};

bool connected(const Piece& lhs, const Piece& rhs, double tolerance) {
  if (lhs.label != rhs.label) {
    return false;
  }

  const auto& smaller = lhs.points.size() < rhs.points.size() ? lhs : rhs;
  const auto& larger = lhs.points.size() < rhs.points.size() ? rhs : lhs;
  const auto radius_squared = static_cast<float>(tolerance * tolerance);
  for (const auto& point : smaller.points) {
    float distance;
    size_t index;
    if (larger.search->search(point, distance, index) && distance <= radius_squared) {
      return true;
    }
  }

  return false;
}

double overlapScore(const spark_dsg::BoundingBox& lhs,
                    const spark_dsg::BoundingBox& rhs) {
  const auto bounds = [](const auto& box) {
    Eigen::Vector3f min =
        Eigen::Vector3f::Constant(std::numeric_limits<float>::infinity());
    Eigen::Vector3f max = -min;
    for (const auto& corner : box.corners()) {
      min = min.cwiseMin(corner);
      max = max.cwiseMax(corner);
    }

    return std::make_pair(min, max);
  };
  const auto [lhs_min, lhs_max] = bounds(lhs);
  const auto [rhs_min, rhs_max] = bounds(rhs);
  double score = 1;
  for (int axis = 0; axis < 3; ++axis) {
    if (lhs_min[axis] > rhs_max[axis] + 1e-6f ||
        rhs_min[axis] > lhs_max[axis] + 1e-6f) {
      return 0;
    }

    const auto overlap = std::max(0.0f,
                                  std::min(lhs_max[axis], rhs_max[axis]) -
                                      std::max(lhs_min[axis], rhs_min[axis]));
    const auto span =
        std::max(lhs_max[axis], rhs_max[axis]) - std::min(lhs_min[axis], rhs_min[axis]);
    score *= (overlap + 1e-6) / (span + 1e-6);
  }

  return score;
}

void appendUnique(const std::vector<Eigen::Vector3f>& points,
                  std::set<std::tuple<float, float, float>>& seen,
                  spark_dsg::Mesh& mesh) {
  for (const auto& point : points) {
    if (seen.emplace(point.x(), point.y(), point.z()).second) {
      mesh.points.push_back(point);
    }
  }
}

struct SinkOutput {
  spark_dsg::Mesh mesh;
  LabelIndices indices;
  MeshSegmenter::LabelClusters clusters;

  void add(const Object& object, const spark_dsg::Mesh& geometry) {
    auto& cluster = clusters[object.label].emplace_back();
    cluster.centroid = object.attrs.position;
    for (const auto& point : geometry.points) {
      const auto index = mesh.numVertices();
      mesh.resizeVertices(index + 1);
      mesh.setPos(index, point);
      mesh.setLabel(index, object.label);
      mesh.setColor(index, spark_dsg::Color(255, 255, 255));
      indices[object.label].push_back(index);
      cluster.indices.push_back(index);
    }
  }
};

}  // namespace

void declare_config(MeshSegmenter::ClusteringConfig& config) {
  using namespace config;
  name("ObjectClusteringConfig");
  field(config.cluster_tolerance, "cluster_tolerance", "m");
  field(config.min_cluster_size, "min_cluster_size");
  check(config.cluster_tolerance, GT, 0.0, "cluster_tolerance");
  check(config.min_cluster_size, GT, 0, "min_cluster_size");
  checkCondition(std::isfinite(config.cluster_tolerance), "finite cluster tolerance");
}

void declare_config(MeshSegmenter::Config& config) {
  using namespace config;
  name("MeshSegmenterConfig");
  base<VerbosityConfig>(config);
  field(config.layer_id, "layer_id");
  field(config.clustering, "clustering", false);
  enum_field(config.bounding_box_type,
             "bounding_box_type",
             {{spark_dsg::BoundingBox::Type::INVALID, "INVALID"},
              {spark_dsg::BoundingBox::Type::AABB, "AABB"},
              {spark_dsg::BoundingBox::Type::OBB, "OBB"},
              {spark_dsg::BoundingBox::Type::RAABB, "RAABB"}});
  field<OptionalVolumeConversion>(config.max_object_volume, "max_object_volume", "m^3");
  checkCondition(
      !config.max_object_volume ||
          (std::isfinite(*config.max_object_volume) && *config.max_object_volume > 0),
      "max_object_volume must be positive and finite when set");
  field(config.timer_namespace, "timer_namespace");
  field(config.sinks, "sinks");
}

struct MeshSegmenter::Impl {
  explicit Impl(const Config& config,
                const std::set<uint32_t>& labels,
                const RobotConfig& robot)
      : config(config), labels(labels), sinks(Sink::instantiate(config.sinks, robot)) {}

  const Config& config;
  std::set<uint32_t> labels;
  Sink::List sinks;
  Stats stats;
  PieceId next_piece = 0;
  uint64_t revision = 0;
  spark_dsg::NodeSymbol next_node{'O', 0};
  spatial_hash::IndexHashMap<std::vector<PieceId>> blocks;
  std::map<PieceId, Piece> pieces;
  std::map<NodeId, Object> objects;
  std::set<NodeId> dirty;
  std::set<PieceId> seeds;

  void remove(const BlockIndex& index, bool archive) {
    const auto iter = blocks.find(index);
    if (iter == blocks.end()) {
      return;
    }

    for (const auto id : iter->second) {
      auto& piece = pieces.at(id);
      if (piece.object) {
        const auto object_id = *piece.object;
        dirty.insert(object_id);
        auto& object = objects.at(object_id);
        object.pieces.erase(id);
        if (archive) {
          object.archived.insert(
              object.archived.end(), piece.points.begin(), piece.points.end());
        }
      }

      for (const auto neighbor : piece.neighbors) {
        seeds.insert(neighbor);
        pieces.at(neighbor).neighbors.erase(id);
      }

      seeds.erase(id);
      pieces.erase(id);
    }

    blocks.erase(iter);
  }

  void replace(const MeshBlock& block) {
    remove(block.index, false);
    ++stats.blocks_reclustered;
    MeshVertexSet seen;
    seen.reserve(block.numVertices());
    const auto selected = selectMeshVertices(block, labels, seen);
    auto& ids = blocks[block.index];
    for (const auto& [label, indices] : selected) {
      std::vector<Eigen::Vector3f> points;
      points.reserve(indices.size());
      for (const auto index : indices) {
        points.push_back(block.pos(index));
      }

      // Include the threshold in nanoflann's strict squared-radius search.
      const auto radius_squared =
          std::nextafter(static_cast<float>(config.clustering.cluster_tolerance *
                                            config.clustering.cluster_tolerance),
                         std::numeric_limits<float>::infinity());
      for (const auto& component : getConnectedComponents(points, radius_squared)) {
        const auto id = next_piece;
        ++next_piece;
        auto& piece = pieces[id];
        piece.label = label;
        for (const auto index : component) {
          piece.points.push_back(points[index]);
        }

        piece.search = std::make_unique<PointNeighborSearch>(piece.points);
        ids.push_back(id);
        seeds.insert(id);
      }
    }

    // Marching-cubes blocks can extend one voxel beyond their owning block.
    const int radius =
        1 + std::ceil(config.clustering.cluster_tolerance / block.block_size);
    for (int x = -radius; x <= radius; ++x) {
      for (int y = -radius; y <= radius; ++y) {
        for (int z = -radius; z <= radius; ++z) {
          const BlockIndex index = block.index + BlockIndex(x, y, z);
          const auto neighbor = blocks.find(index);
          if (index == block.index || neighbor == blocks.end()) {
            continue;
          }

          for (const auto id : ids) {
            auto& piece = pieces.at(id);
            for (const auto other : neighbor->second) {
              auto& candidate = pieces.at(other);
              if (connected(piece, candidate, config.clustering.cluster_tolerance)) {
                piece.neighbors.insert(other);
                candidate.neighbors.insert(id);
              }
            }
          }
        }
      }
    }
  }

  struct Detection {
    uint32_t label;
    std::set<PieceId> pieces;
    std::map<NodeId, size_t> support;
    spark_dsg::Mesh mesh{false, false, false, false};
    ObjectNodeAttributes attrs;
    std::optional<NodeId> match;
  };

  std::vector<Detection> detections() {
    for (const auto id : dirty) {
      const auto& remaining = objects.at(id).pieces;
      seeds.insert(remaining.begin(), remaining.end());
    }

    std::set<PieceId> visited;
    std::vector<Detection> result;
    for (const auto seed : seeds) {
      if (!pieces.count(seed) || !visited.insert(seed).second) {
        continue;
      }

      auto& detection = result.emplace_back();
      detection.label = pieces.at(seed).label;
      std::set<std::tuple<float, float, float>> seen;
      std::deque<PieceId> queue{seed};
      while (!queue.empty()) {
        const auto id = queue.front();
        queue.pop_front();
        const auto& piece = pieces.at(id);
        detection.pieces.insert(id);
        appendUnique(piece.points, seen, detection.mesh);
        if (piece.object) {
          detection.support[*piece.object] += piece.points.size();
          dirty.insert(*piece.object);
        }

        for (const auto neighbor : piece.neighbors) {
          ++stats.connections_visited;
          if (visited.insert(neighbor).second) {
            queue.push_back(neighbor);
          }
        }
      }

      std::vector<size_t> indices(detection.mesh.numVertices());
      std::iota(indices.begin(), indices.end(), 0);
      updateObjectGeometry(
          detection.mesh, detection.attrs, &indices, config.bounding_box_type);
    }

    seeds.clear();
    return result;
  }

  std::set<NodeId> associate(std::vector<Detection>& candidates) {
    // The child with the most unchanged support wins an old ID globally.
    std::vector<std::tuple<size_t, size_t, NodeId>> matches;
    for (size_t i = 0; i < candidates.size(); ++i) {
      for (const auto& [id, support] : candidates[i].support) {
        matches.emplace_back(support, i, id);
      }
    }

    std::sort(matches.rbegin(), matches.rend());
    std::set<NodeId> assigned;
    for (const auto& [support, i, id] : matches) {
      if (!candidates[i].match && assigned.insert(id).second) {
        candidates[i].match = id;
      }
    }

    // Associate fully replaced support by same-label spatial overlap, preferring
    // the strongest match globally instead of whichever old ID is visited first.
    std::vector<std::tuple<double, size_t, NodeId>> overlaps;
    for (size_t i = 0; i < candidates.size(); ++i) {
      const auto& candidate = candidates[i];
      if (candidate.match) {
        continue;
      }

      for (const auto id : dirty) {
        const auto& old = objects.at(id);
        if (assigned.count(id) || old.label != candidate.label) {
          continue;
        }

        const auto score =
            overlapScore(old.attrs.bounding_box, candidate.attrs.bounding_box);
        if (score > 0) {
          overlaps.emplace_back(score, i, id);
        }
      }
    }

    std::sort(overlaps.rbegin(), overlaps.rend());
    for (const auto& [score, i, id] : overlaps) {
      if (!candidates[i].match && assigned.insert(id).second) {
        candidates[i].match = id;
      }
    }

    return assigned;
  }

  Object makeObject(Detection& candidate,
                    NodeId id,
                    const std::set<NodeId>& assigned,
                    uint64_t stamp) {
    Object object;
    object.label = candidate.label;
    object.pieces = std::move(candidate.pieces);
    if (candidate.match) {
      object.archived = std::move(objects.at(id).archived);
    }

    // Preserve the archived contribution of merged active objects once.
    for (const auto& [old_id, support] : candidate.support) {
      if (old_id == id || assigned.count(old_id)) {
        continue;
      }

      auto& archived = objects.at(old_id).archived;
      object.archived.insert(object.archived.end(), archived.begin(), archived.end());
      archived.clear();
    }

    std::set<std::tuple<float, float, float>> seen;
    for (const auto& point : candidate.mesh.points) {
      seen.emplace(point.x(), point.y(), point.z());
    }

    appendUnique(object.archived, seen, candidate.mesh);
    std::vector<size_t> indices(candidate.mesh.numVertices());
    std::iota(indices.begin(), indices.end(), 0);
    updateObjectGeometry(
        candidate.mesh, object.attrs, &indices, config.bounding_box_type);
    object.attrs.metadata.add(
        nlohmann::json{{"hydra_object_support", candidate.mesh.numVertices()},
                       {"hydra_geometry_revision", revision}});
    object.attrs.semantic_label = object.label;
    object.attrs.last_update_time_ns = stamp;
    object.attrs.is_active = true;
    for (const auto piece : object.pieces) {
      pieces.at(piece).object = id;
    }

    return object;
  }

  void finalize(uint64_t stamp,
                const std::map<NodeId, Object>& updated,
                SceneGraph& graph) {
    for (const auto id : dirty) {
      auto& old = objects.at(id);
      if (!updated.count(id) && old.pieces.empty() && !old.archived.empty() &&
          graph.hasNode(id)) {
        auto& attrs = graph.getNode(id).attributes<ObjectNodeAttributes>();
        spark_dsg::Mesh archived(false, false, false, false);
        std::set<std::tuple<float, float, float>> seen;
        appendUnique(old.archived, seen, archived);
        std::vector<size_t> indices(archived.numVertices());
        std::iota(indices.begin(), indices.end(), 0);
        updateObjectGeometry(archived, attrs, &indices, config.bounding_box_type);
        attrs.metadata.add(
            nlohmann::json{{"hydra_geometry_revision", revision},
                           {"hydra_object_support", archived.numVertices()}});
        attrs.is_active = false;
        attrs.last_update_time_ns = stamp;
      } else if (!updated.count(id)) {
        graph.removeNode(id);
      }

      objects.erase(id);
    }
  }

  void publishSinks(uint64_t stamp) const {
    if (sinks.empty()) {
      return;
    }

    SinkOutput output;
    for (const auto& [id, object] : objects) {
      if (!object.published) {
        continue;
      }

      spark_dsg::Mesh geometry(false, false, false, false);
      std::set<std::tuple<float, float, float>> seen;
      for (const auto piece : object.pieces) {
        appendUnique(pieces.at(piece).points, seen, geometry);
      }

      appendUnique(object.archived, seen, geometry);
      output.add(object, geometry);
    }

    Sink::callAll(sinks, stamp, output.mesh, output.indices, output.clusters);
  }

  void refresh(uint64_t stamp, SceneGraph& graph) {
    auto candidates = detections();
    const auto assigned = associate(candidates);
    std::map<NodeId, Object> updated;
    for (auto& candidate : candidates) {
      const auto id = candidate.match.value_or(next_node);
      if (!candidate.match) {
        ++next_node;
      }

      auto object = makeObject(candidate, id, assigned, stamp);
      object.published =
          candidate.mesh.numVertices() >= config.clustering.min_cluster_size &&
          (!config.max_object_volume ||
           object.attrs.bounding_box.volume() <= *config.max_object_volume);
      if (object.published) {
        graph.addOrUpdateNode(config.layer_id, id, object.attrs.clone());
      } else {
        graph.removeNode(id);
      }

      updated.emplace(id, std::move(object));
    }

    finalize(stamp, updated, graph);
    objects.merge(updated);
    dirty.clear();
  }
};

MeshSegmenter::MeshSegmenter(const Config& config,
                             const std::set<uint32_t>& labels,
                             const RobotConfig& robot)
    : config(config::checkValid(config)),
      impl_(std::make_unique<Impl>(this->config, labels, robot)) {}

MeshSegmenter::~MeshSegmenter() = default;

void MeshSegmenter::call(const ActiveWindowOutput& msg,
                         SharedDsgInfo& dsg,
                         FrontendOutput& output,
                         const VolumetricWindow*) {
  timing::ScopedTimer timer(config.timer_namespace, msg.timestamp_ns);
  std::lock_guard<std::mutex> lock(dsg.mutex);
  impl_->stats = {};
  impl_->revision = output.sequence_number;
  for (const auto& block : msg.map().getMeshLayer()) {
    impl_->replace(block);
  }

  impl_->refresh(msg.timestamp_ns, *dsg.graph);
  for (const auto& index : msg.archived) {
    impl_->remove(index, true);
  }

  impl_->refresh(msg.timestamp_ns, *dsg.graph);

  impl_->publishSinks(msg.timestamp_ns);
}

void MeshSegmenter::addSink(const Sink::Ptr& sink) {
  if (sink) {
    impl_->sinks.push_back(sink);
  }
}

std::unordered_set<spark_dsg::NodeId> MeshSegmenter::getActiveNodes() const {
  std::unordered_set<spark_dsg::NodeId> result;
  for (const auto& [id, object] : impl_->objects) {
    if (object.published) {
      result.insert(id);
    }
  }

  return result;
}

const MeshSegmenter::Stats& MeshSegmenter::stats() const { return impl_->stats; }

}  // namespace hydra
