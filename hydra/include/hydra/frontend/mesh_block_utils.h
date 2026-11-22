#pragma once

#include <cstddef>
#include <cstdint>
#include <map>
#include <set>
#include <unordered_set>
#include <vector>

#include "hydra/reconstruction/voxel_types.h"

namespace hydra {

// Exact position and label identify repeated vertices at mesh block boundaries.
struct MeshVertexKey {
  float x;
  float y;
  float z;
  uint32_t label;

  bool operator==(const MeshVertexKey& other) const;
};

struct MeshVertexKeyHash {
  size_t operator()(const MeshVertexKey& key) const;
};

using MeshVertexSet = std::unordered_set<MeshVertexKey, MeshVertexKeyHash>;
using BlockLabelIndices = std::map<uint32_t, std::vector<size_t>>;

MeshVertexKey meshVertexKey(const MeshBlock& block, size_t index);

// Select finite, labeled vertices, counting duplicates once. A shared seen set
// also removes duplicates when selecting vertices from several blocks.
BlockLabelIndices selectMeshVertices(const MeshBlock& block,
                                     const std::set<uint32_t>& labels,
                                     MeshVertexSet& seen);

}  // namespace hydra
