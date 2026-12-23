#include <gtest/gtest.h>
#include <hydra_multi/backend/utils.h>
#include <spark_dsg/node_attributes.h>
#include <spark_dsg/scene_graph.h>

namespace hydra_multi {

TEST(BackendUtils, SurfaceNeedsNoMeshOffsets) {
  auto graph =
      spark_dsg::SceneGraph::fromNames({{spark_dsg::DsgLayers::MESH_PLACES, {3, 1}}});
  auto attrs = std::make_unique<spark_dsg::Place2dNodeAttributes>();
  attrs->points = {{1, 2, 3}};
  graph->emplaceNode(spark_dsg::DsgLayers::MESH_PLACES, 0, std::move(attrs));
  reindexMeshConnections(*graph, {}, {});
  const auto& points =
      graph->getNode(0).attributes<spark_dsg::Place2dNodeAttributes>().points;
  ASSERT_EQ(points.size(), 1u);
  EXPECT_TRUE(points.front().isApprox(Eigen::Vector3f(1, 2, 3)));
}

}  // namespace hydra_multi
