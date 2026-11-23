#pragma once

#include <kimera_pgmo/mesh_delta.h>

namespace hydra {

// Compose consecutive compressor passes with identical vertex fields.
// Retain newly archived geometry and the final active suffix without a full mesh.
std::shared_ptr<kimera_pgmo::MeshDelta> composeMeshDeltas(
    const std::vector<std::shared_ptr<kimera_pgmo::MeshDelta>>& deltas,
    uint16_t sequence_number);

}  // namespace hydra
