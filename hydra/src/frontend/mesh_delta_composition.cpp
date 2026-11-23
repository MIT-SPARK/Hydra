#include "hydra/frontend/mesh_delta_composition.h"

#include <stdexcept>

namespace hydra {
namespace {

using kimera_pgmo::MeshDelta;
using Face = kimera_pgmo::traits::Face;

size_t remapVertex(size_t index,
                   size_t archived,
                   size_t previous_active,
                   const MeshDelta::TrackingInfo& info) {
  // Indices into an earlier archived prefix are encoded by unsigned subtraction
  // in MeshDelta. Keep them unchanged, including those that wrap below zero.
  if (index < archived || index - archived >= previous_active || !info.prev_to_curr) {
    return index;
  }

  return archived + info.prev_to_curr->at(index - archived);
}

}  // namespace

std::shared_ptr<MeshDelta> composeMeshDeltas(
    const std::vector<std::shared_ptr<MeshDelta>>& deltas, uint16_t sequence_number) {
  if (deltas.empty()) {
    throw std::invalid_argument("Cannot compose an empty mesh delta sequence");
  }

  if (deltas.size() == 1 && deltas.front()->info.sequence_number == sequence_number) {
    return deltas.front();
  }

  const auto& properties = deltas.front()->vertex_properties();
  for (const auto& delta : deltas) {
    if (delta->vertex_properties() != properties) {
      throw std::invalid_argument("Cannot compose mesh deltas with different fields");
    }
  }

  const auto& initial = deltas.front()->info;
  std::map<size_t, size_t> remapping;
  for (size_t i = 0; i < initial.prev_active_vertices; ++i) {
    remapping.emplace_hint(remapping.end(), i, i);
  }

  std::vector<MeshDelta::Vertex> archived_vertices;
  std::vector<Face> archived_faces;
  size_t previous_active = initial.prev_active_vertices;
  for (const auto& delta : deltas) {
    const auto archived = archived_vertices.size();
    for (auto iter = remapping.begin(); iter != remapping.end();) {
      const auto index = iter->second;
      if (index >= archived && index - archived < previous_active &&
          delta->info.prev_to_curr &&
          !delta->info.prev_to_curr->count(index - archived)) {
        iter = remapping.erase(iter);
        continue;
      }

      iter->second = remapVertex(index, archived, previous_active, delta->info);
      ++iter;
    }

    for (auto& face : archived_faces) {
      for (auto& index : face) {
        index = remapVertex(index, archived, previous_active, delta->info);
      }
    }

    for (auto face : delta->archived_faces()) {
      for (auto& index : face) {
        index += archived;
      }

      archived_faces.push_back(face);
    }

    for (size_t i = 0; i < delta->getNumArchivedVertices(); ++i) {
      archived_vertices.push_back(delta->getVertex(i));
    }

    previous_active = delta->getNumActiveVertices();
  }

  auto info = MeshDelta::TrackingInfo::with_remap(sequence_number,
                                                  initial.prev_active_vertices,
                                                  initial.prev_active_faces,
                                                  remapping);
  auto result = std::make_shared<MeshDelta>(info, properties);
  for (const auto& vertex : archived_vertices) {
    result->addVertex(vertex.pos, vertex.traits, true);
  }

  const auto& last = *deltas.back();
  for (size_t i = last.getNumArchivedVertices(); i < last.getNumVertices(); ++i) {
    const auto& vertex = last.getVertex(i);
    result->addVertex(vertex.pos, vertex.traits);
  }

  for (const auto& face : archived_faces) {
    result->addFace(face, true);
  }

  const auto offset = archived_vertices.size() - last.getNumArchivedVertices();
  for (auto face : last.faces()) {
    for (auto& index : face) {
      index += offset;
    }

    result->addFace(face);
  }

  result->timestamp_ns = last.timestamp_ns;
  return result;
}

}  // namespace hydra
