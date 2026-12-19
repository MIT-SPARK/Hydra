#include <gtest/gtest.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/inference/Symbol.h>
#include <kimera_pgmo/deformation_graph.h>
#include <kimera_pgmo/mesh_deformation.h>
#include <spark_dsg/node_attributes.h>
#include <spark_dsg/node_symbol.h>
#include <spark_dsg/scene_graph.h>

#include "hydra/backend/deformation_interpolator.h"
#include "hydra/utils/pgmo_mesh_traits.h"
#include "hydra_test/resources.h"
#include "hydra_test/shared_dsg_fixture.h"

namespace hydra {

using namespace spark_dsg;

TEST(DeformationInterpolator, KhronosTimestampFallback) {
  const auto output = test::makeSharedDsg();
  const auto source = output->graph->clone();
  auto attrs = std::make_unique<KhronosObjectAttributes>();
  attrs->position = Eigen::Vector3d(0, 3, 1);
  attrs->last_observed_ns = {10};
  source->emplaceNode(DsgLayers::OBJECTS, 0, std::move(attrs));
  auto deformation =
      kimera_pgmo::DeformationGraph::load(test::get_resource_path() / "graph.json");
  auto info = std::make_shared<UpdateInfo>();
  info->deformation_graph = deformation.get();
  info->full_update = true;
  const std::unordered_map<NodeId, size_t> robots{{0, 0}};
  info->robot_id = 1;
  info->node_to_robot_id = &robots;
  DeformationInterpolator interpolator(DeformationInterpolator::Config{});
  output->graph->mergeGraph(*source);
  interpolator.interpolate(
      *source, *output->graph, info, LayerView(source->getLayer(DsgLayers::OBJECTS)));
  EXPECT_TRUE(output->graph->getNode(0).attributes().position.isApprox(
      Eigen::Vector3d(1, 2, 3), 1e-6));
}

TEST(DeformationInterpolator, TransformsObjectOrientation) {
  const auto output = test::makeSharedDsg();
  const auto source = output->graph->clone();
  auto attrs = std::make_unique<ObjectNodeAttributes>();
  attrs->position = Eigen::Vector3d(0, 3, 1);
  attrs->bounding_box =
      BoundingBox(Eigen::Vector3f(1, 2, 3), {0, 3, 1}, Eigen::Quaternionf::Identity());
  Eigen::Matrix3d original_rotation;
  original_rotation << 1, 0, 0, 0, 0, -1, 0, 1, 0;
  attrs->world_R_object = original_rotation;
  attrs->last_update_time_ns = 10;
  source->emplaceNode(DsgLayers::OBJECTS, 0, std::move(attrs));
  output->graph->mergeGraph(*source);
  output->graph->getNode(0).attributes().is_active = true;
  auto deformation =
      kimera_pgmo::DeformationGraph::load(test::get_resource_path() / "graph.json");
  Eigen::Matrix3d rotation;
  rotation << 0, -1, 0, 1, 0, 0, 0, 0, 1;
  gtsam::Values values;
  for (size_t i = 0; i < 10; ++i) {
    const Eigen::Vector3d position =
        rotation * Eigen::Vector3d(i, 0, 0) + Eigen::Vector3d(4, 5, 6);
    values.insert(gtsam::Symbol('s', i), gtsam::Pose3(gtsam::Rot3(rotation), position));
  }

  deformation->updateValues(values);
  auto info = std::make_shared<UpdateInfo>();
  info->deformation_graph = deformation.get();
  const DeformationInterpolator interpolator(DeformationInterpolator::Config{});
  Eigen::Matrix3d expected_rotation;
  expected_rotation << 0, 0, 1, 1, 0, 0, 0, 1, 0;
  for (size_t i = 0; i < 2; ++i) {
    interpolator.interpolate(
        *source, *output->graph, info, LayerView(source->getLayer(DsgLayers::OBJECTS)));
    const auto& result = output->graph->getNode(0).attributes<ObjectNodeAttributes>();
    EXPECT_TRUE(result.position.isApprox(Eigen::Vector3d(1, 5, 7), 1e-6));
    EXPECT_TRUE(
        result.world_R_object.toRotationMatrix().isApprox(expected_rotation, 1e-6));
    EXPECT_TRUE(
        result.bounding_box.world_P_center.isApprox(Eigen::Vector3f(1, 5, 7), 1e-6));
    EXPECT_TRUE(
        result.bounding_box.world_R_center.isApprox(rotation.cast<float>(), 1e-6));
    EXPECT_TRUE(result.is_active);
  }

  const auto& original = source->getNode(0).attributes<ObjectNodeAttributes>();
  EXPECT_TRUE(original.position.isApprox(Eigen::Vector3d(0, 3, 1)));
  EXPECT_TRUE(original.world_R_object.toRotationMatrix().isApprox(original_rotation));
}

TEST(DeformationInterpolator, UsesAgentTimestamp) {
  auto output = test::makeSharedDsg();
  const NodeId id = NodeSymbol('a', 0);
  output->graph->emplaceNode(
      2,
      id,
      std::make_unique<AgentNodeAttributes>(std::chrono::nanoseconds(10),
                                            Eigen::Quaterniond::Identity(),
                                            Eigen::Vector3d(0, 3, 1),
                                            id),
      'a');
  const auto odometric = output->graph->clone();
  auto deformation =
      kimera_pgmo::DeformationGraph::load(test::get_resource_path() / "graph.json");
  auto info = std::make_shared<UpdateInfo>();
  info->deformation_graph = deformation.get();
  DeformationInterpolator interpolator(DeformationInterpolator::Config{});
  const auto& agents = odometric->getLayer(2, 'a');
  EXPECT_EQ(
      interpolator.interpolate(*odometric, *output->graph, info, LayerView(agents)),
      NodeUpdates{id});
  EXPECT_TRUE(output->graph->getNode(id).attributes().position.isApprox(
      Eigen::Vector3d(1, 2, 3), 1e-6));
}

TEST(DeformationInterpolator, MeshTimestampAvailabilitySelectsDeformationPath) {
  kimera_pgmo::deformation::ControlPoints controls;
  gtsam::Values values;
  for (size_t i = 0; i < 4; ++i) {
    controls.push_back({(i + 1) * 10000000000ULL, gtsam::Point3(2.0 * i, 0.0, 0.0)});
    values.insert(
        gtsam::Symbol('a', i),
        gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(2.0 * i, i == 3 ? 9.0 : 1.0, 0.0)));
  }

  for (const auto timed : {false, true}) {
    spark_dsg::Mesh mesh(true, timed, true, false);
    mesh.resizeVertices(1);
    mesh.setPos(0, Eigen::Vector3f(5.5f, 0.0f, 0.0f));
    mesh.setColor(0, spark_dsg::Color(1, 2, 3));
    mesh.setLabel(0, 7);
    if (timed) {
      mesh.setTimestamp(0, 20000000000ULL);
    }

    kimera_pgmo::deformation::deformPoints(mesh, mesh, 'a', controls, values, 2, 0.0);
    // The late control moves farther and is excluded only for the timed mesh.
    EXPECT_NEAR(mesh.pos(0).x(), 5.5f, 1.0e-5f);
    EXPECT_NEAR(mesh.pos(0).z(), 0.0f, 1.0e-5f);
    if (timed) {
      EXPECT_NEAR(mesh.pos(0).y(), 1.0f, 1.0e-5f);
    } else {
      EXPECT_GT(mesh.pos(0).y(), 1.0f);
      EXPECT_LT(mesh.pos(0).y(), 9.0f);
    }

    EXPECT_EQ(mesh.label(0), 7u);
    EXPECT_EQ(mesh.color(0), spark_dsg::Color(1, 2, 3));
    if (timed) {
      EXPECT_EQ(mesh.timestamp(0), 20000000000ULL);
    }
  }
}

}  // namespace hydra
