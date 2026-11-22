#include <gtest/gtest.h>
#include <hydra/frontend/mesh_block_utils.h>

#include <cmath>

namespace hydra {

TEST(MeshBlockUtils, SelectsUniqueLabeledVertices) {
  MeshBlock block(1, {0, 0, 0}, true);
  block.resizeVertices(3);
  block.setPos(0, {0, 0, 0});
  block.setPos(1, {0, 0, 0});
  block.setPos(2, {1, 0, 0});
  block.setLabel(0, 1);
  block.setLabel(1, 1);
  block.setLabel(2, 2);
  MeshVertexSet seen;
  const auto selected = selectMeshVertices(block, {1}, seen);
  ASSERT_EQ(selected.size(), 1u);
  EXPECT_EQ(selected.at(1), std::vector<size_t>{0});
  EXPECT_TRUE(selectMeshVertices(block, {1}, seen).empty());
  EXPECT_EQ(selectMeshVertices(block, {2}, seen).at(2), std::vector<size_t>{2});
}

TEST(MeshBlockUtils, PreservesExactVertexIdentity) {
  MeshBlock block(1, {0, 0, 0}, true);
  block.resizeVertices(4);
  block.setPos(0, {1, 0, 0});
  block.setPos(1, {1, -0.0f, 0});
  block.setPos(2, {1, 0, 0});
  block.setPos(3, {std::nextafter(1.0f, 2.0f), 0, 0});
  block.setLabel(0, 1);
  block.setLabel(1, 1);
  block.setLabel(2, 2);
  block.setLabel(3, 1);
  MeshVertexSet seen;
  const auto selected = selectMeshVertices(block, {1, 2}, seen);
  EXPECT_EQ(selected.at(1), (std::vector<size_t>{0, 3}));
  EXPECT_EQ(selected.at(2), std::vector<size_t>{2});
}

}  // namespace hydra
