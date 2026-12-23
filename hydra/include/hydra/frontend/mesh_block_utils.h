#pragma once

#include <cstddef>
#include <map>
#include <set>
#include <vector>

#include "hydra/utils/mesh_utilities.h"

namespace hydra {

using BlockLabelIndices = std::map<uint32_t, std::vector<size_t>>;

MeshVertexKey meshVertexKey(const MeshBlock& block, size_t index);

// Select finite, labeled vertices, counting duplicates once. A shared seen set
// also removes duplicates when selecting vertices from several blocks.
BlockLabelIndices selectMeshVertices(const MeshBlock& block,
                                     const std::set<uint32_t>& labels,
                                     MeshVertexSet& seen);

}  // namespace hydra
