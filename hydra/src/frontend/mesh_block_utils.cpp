#include "hydra/frontend/mesh_block_utils.h"

namespace hydra {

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
