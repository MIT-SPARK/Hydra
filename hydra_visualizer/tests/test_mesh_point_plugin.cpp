#include <gtest/gtest.h>
#include <spark_dsg/node_attributes.h>

#include "hydra_visualizer/plugins/mesh_point_plugin.h"

namespace hydra {

TEST(MeshPointPlugin, DrawsSurfaceWithoutMesh) {
  spark_dsg::SceneGraphLayer layer(2);
  auto attrs = std::make_unique<spark_dsg::Place2dNodeAttributes>();
  attrs->points = {{1, 2, 3}, {4, 5, 6}};
  layer.emplaceNode(0, std::move(attrs));
  MeshPointPlugin plugin(MeshPointPlugin::Config{}, "surface_test");
  visualizer::DrawingContext context;
  context.z_offset = 1;
  context.node_color = [](const auto&) { return spark_dsg::Color(255, 0, 0); };
  visualization_msgs::msg::MarkerArray msg;
  MarkerTracker tracker;
  plugin.draw(std_msgs::msg::Header{}, context, layer, nullptr, msg, tracker);
  ASSERT_EQ(msg.markers.size(), 1u);
  ASSERT_EQ(msg.markers.front().points.size(), 2u);
  EXPECT_DOUBLE_EQ(msg.markers.front().points.front().x, 1);
  EXPECT_DOUBLE_EQ(msg.markers.front().points.front().z, 4);
  EXPECT_DOUBLE_EQ(msg.markers.front().points.back().x, 4);
  EXPECT_DOUBLE_EQ(msg.markers.front().points.back().z, 7);
}

}  // namespace hydra
