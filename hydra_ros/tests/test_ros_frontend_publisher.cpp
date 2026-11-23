#include <gtest/gtest.h>
#include <hydra_ros/frontend/ros_frontend_publisher.h>
#include <kimera_pgmo/mesh_delta.h>
#include <spark_dsg/scene_graph.h>

namespace hydra {
namespace {

class FrontendPublisher : public RosFrontendPublisher {
 public:
  using RosFrontendPublisher::processMeshDeltaQuery;
  using RosFrontendPublisher::RosFrontendPublisher;
};

}  // namespace

TEST(RosFrontendPublisher, PublishesWithoutFullMesh) {
  auto nh = ianvs::NodeHandle::this_node("mesh_free_frontend");
  FrontendPublisher publisher(nh, RobotConfig{});
  EXPECT_FALSE(publisher.config.dsg_sender.serialize_dsg_mesh);
  EXPECT_FALSE(publisher.config.dsg_sender.publish_mesh);
  const auto graph = nh.as<rclcpp::node_interfaces::NodeGraphInterface>();
  const auto topics = graph->get_topic_names_and_types();
  EXPECT_TRUE(topics.count(nh.resolve_name("dsg", false)));
  EXPECT_TRUE(topics.count(nh.resolve_name("full_mesh_update", false)));
  EXPECT_FALSE(topics.count(nh.resolve_name("dsg_mesh", false)));
  const auto services = graph->get_service_names_and_types();
  EXPECT_TRUE(services.count(nh.resolve_name("mesh_delta_query", true)));

  FrontendOutput output(42, 1);
  auto info = kimera_pgmo::MeshDelta::TrackingInfo::with_remap(1, 0, 0);
  output.mesh_update = std::make_shared<kimera_pgmo::MeshDelta>(info);
  output.mesh_update->timestamp_ns = 42;
  output.mesh_update->addVertex({1, 2, 3}, kimera_pgmo::traits::VertexData{});
  spark_dsg::SceneGraph dsg;
  publisher.call(42, dsg, output);
  auto request = std::make_shared<FrontendPublisher::MeshDeltaSrv::Request>();
  auto response = std::make_shared<FrontendPublisher::MeshDeltaSrv::Response>();
  request->sequence_numbers = {1};
  publisher.processMeshDeltaQuery(request, response);
  ASSERT_EQ(response->deltas.size(), 1u);
  EXPECT_EQ(response->deltas[0].seq_number, 1u);
  EXPECT_EQ(response->deltas[0].header.stamp.nanosec, 42u);
  EXPECT_EQ(response->deltas[0].vertex_updates.data.size(), 1u);
}

TEST(RosFrontendPublisher, QueriesAcrossSequenceRollover) {
  auto nh = ianvs::NodeHandle::this_node("mesh_query_rollover");
  FrontendPublisher publisher(nh, RobotConfig{});
  spark_dsg::SceneGraph graph;
  for (uint64_t i = 0; i < 101; ++i) {
    const uint16_t sequence = i < 36 ? 65500 + i : i - 35;
    FrontendOutput output(i + 1, i + 1);
    output.mesh_update = std::make_shared<kimera_pgmo::MeshDelta>(
        kimera_pgmo::MeshDelta::TrackingInfo::with_remap(sequence, 0, 0));
    output.mesh_update->timestamp_ns = i + 1;
    publisher.call(i + 1, graph, output);
  }

  auto request = std::make_shared<FrontendPublisher::MeshDeltaSrv::Request>();
  auto response = std::make_shared<FrontendPublisher::MeshDeltaSrv::Response>();
  request->sequence_numbers = {65500, 65535, 1, 65};
  publisher.processMeshDeltaQuery(request, response);
  ASSERT_EQ(response->deltas.size(), 3u);
  EXPECT_EQ(response->deltas[0].seq_number, 65535u);
  EXPECT_EQ(response->deltas[1].seq_number, 1u);
  EXPECT_EQ(response->deltas[1].header.stamp.nanosec, 37u);
  EXPECT_EQ(response->deltas[2].seq_number, 65u);
}

}  // namespace hydra
