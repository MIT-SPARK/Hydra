#include "hydra/frontend/mesh_block_utils.h"

#include <functional>

namespace hydra {

bool MeshVertexKey::operator==(const MeshVertexKey& other) const {
  return x == other.x && y == other.y && z == other.z && label == other.label;
}

size_t MeshVertexKeyHash::operator()(const MeshVertexKey& key) const {
  auto hash = std::hash<float>{}(key.x);
  hash ^= std::hash<float>{}(key.y) + 0x9e3779b9 + (hash << 6) + (hash >> 2);
  hash ^= std::hash<float>{}(key.z) + 0x9e3779b9 + (hash << 6) + (hash >> 2);
  hash ^= std::hash<uint32_t>{}(key.label) + 0x9e3779b9 + (hash << 6) + (hash >> 2);

  return hash;
}

MeshVertexKey meshVertexKey(const MeshBlock& block, size_t index) {
  const auto& pos = block.pos(index);
  return {pos.x(), pos.y(), pos.z(), block.label(index)};
}

BlockLabelIndices selectMeshVertices(const MeshBlock& block,
                                     const std::set<uint32_t>& labels,
                                     MeshVertexSet& seen) {
  BlockLabelIndices result;
  if (!block.has_labels) {
    return result;
  }

  for (size_t i = 0; i < block.numVertices(); ++i) {
    const auto label = block.label(i);
    if (!labels.count(label) || !block.pos(i).allFinite()) {
      continue;
    }

    if (seen.insert(meshVertexKey(block, i)).second) {
      result[label].push_back(i);
    }
  }

  return result;
}

}  // namespace hydra
