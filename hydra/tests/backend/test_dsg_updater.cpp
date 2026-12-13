#include <gtest/gtest.h>
#include <gtsam/geometry/Pose3.h>
#include <kimera_pgmo/deformation_graph.h>
#include <spark_dsg/node_attributes.h>
#include <spark_dsg/node_symbol.h>

#include "hydra/backend/dsg_updater.h"
#include "hydra/backend/updates/generic_update_functor.h"
#include "hydra/backend/updates/update_agents_functor.h"
#include "hydra/backend/updates/update_places_functor.h"
#include "hydra_test/resources.h"
#include "hydra_test/shared_dsg_fixture.h"

namespace hydra {
namespace {

using namespace spark_dsg;

NodeAttributes::Ptr geometry(bool active = true) {
  auto attrs = std::make_unique<SemanticNodeAttributes>();
  attrs->position = Eigen::Vector3d(0, 3, 1);
  attrs->bounding_box = BoundingBox(Eigen::Vector3f(1, 2, 3), {0, 3, 1});
  attrs->last_update_time_ns = 10;
  attrs->is_active = active;
  return attrs;
}

DsgUpdater::Config updaterConfig() {
  DsgUpdater::Config config;
  GenericUpdateFunctor::Config functor;
  functor.layer = "OBJECTS";
  functor.enable_merging = false;
  DeformationCorrector::Config correction;
  correction.layer = "OBJECTS";
  config.correctors.emplace_back("objects", correction);
  config.update_functors.emplace_back("objects", functor);
  return config;
}

}  // namespace

TEST(DsgUpdater, RepeatedUpdatesPreserveSource) {
  const auto output = test::makeSharedDsg();
  const auto source = output->graph->clone();
  source->emplaceNode(DsgLayers::OBJECTS, 0, geometry());
  auto deformation =
      kimera_pgmo::DeformationGraph::load(test::get_resource_path() / "graph.json");
  auto info = std::make_shared<UpdateInfo>();
  info->deformation_graph = deformation.get();
  DsgUpdater updater(updaterConfig(), source, output);
  for (size_t i = 0; i < 3; ++i) {
    updater.callUpdateFunctions(10, info);
    const auto& result = output->graph->getNode(0).attributes<SemanticNodeAttributes>();
    EXPECT_TRUE(result.position.isApprox(Eigen::Vector3d(1, 2, 3), 1e-6));
    EXPECT_TRUE(
        result.bounding_box.world_P_center.isApprox(Eigen::Vector3f(1, 2, 3), 1e-6));
    const auto& original = source->getNode(0).attributes<SemanticNodeAttributes>();
    EXPECT_TRUE(original.position.isApprox(Eigen::Vector3d(0, 3, 1)));
    EXPECT_TRUE(
        original.bounding_box.world_P_center.isApprox(Eigen::Vector3f(0, 3, 1)));
  }

  source->getNode(0).attributes().is_active = false;
  updater.callUpdateFunctions(20, info);
  updater.callUpdateFunctions(30, info);
  EXPECT_TRUE(output->graph->getNode(0).attributes().position.isApprox(
      Eigen::Vector3d(1, 2, 3), 1e-6));
  updater.reset(40);
  updater.callUpdateFunctions(40, info);
  updater.finalize(info);
  EXPECT_TRUE(output->graph->getNode(0).attributes().position.isApprox(
      Eigen::Vector3d(1, 2, 3), 1e-6));
  EXPECT_FALSE(source->getNode(0).attributes().is_active);
}

TEST(DsgUpdater, ArchivedArrivalAndDeletion) {
  const auto output = test::makeSharedDsg();
  const auto source = output->graph->clone();
  source->emplaceNode(DsgLayers::OBJECTS, 0, geometry(false));
  auto deformation =
      kimera_pgmo::DeformationGraph::load(test::get_resource_path() / "graph.json");
  auto info = std::make_shared<UpdateInfo>();
  info->deformation_graph = deformation.get();
  DsgUpdater updater(updaterConfig(), source, output);
  updater.callUpdateFunctions(10, info);
  EXPECT_TRUE(output->graph->getNode(0).attributes().position.isApprox(
      Eigen::Vector3d(1, 2, 3), 1e-6));
  EXPECT_FALSE(source->getNode(0).attributes().is_active);
  source->removeNode(0);
  updater.callUpdateFunctions(20, info);
  EXPECT_FALSE(output->graph->hasNode(0));
}

TEST(DsgUpdater, FinalizesPendingNodes) {
  const auto output = test::makeSharedDsg();
  const auto source = output->graph->clone();
  source->emplaceNode(DsgLayers::OBJECTS, 0, geometry());
  auto deformation =
      kimera_pgmo::DeformationGraph::load(test::get_resource_path() / "graph.json");
  auto info = std::make_shared<UpdateInfo>();
  info->deformation_graph = deformation.get();
  DsgUpdater updater(updaterConfig(), source, output);
  updater.finalize(info);
  const auto& result = output->graph->getNode(0).attributes();
  EXPECT_TRUE(result.position.isApprox(Eigen::Vector3d(1, 2, 3), 1e-6));
  EXPECT_FALSE(result.is_active);
  EXPECT_TRUE(
      source->getNode(0).attributes().position.isApprox(Eigen::Vector3d(0, 3, 1)));
}

TEST(DsgUpdater, TemporaryValuesPreserveSource) {
  const auto output = test::makeSharedDsg();
  const auto source = output->graph->clone();
  auto attrs = std::make_unique<PlaceNodeAttributes>();
  attrs->position = Eigen::Vector3d(1, 2, 3);
  attrs->is_active = true;
  source->emplaceNode(DsgLayers::PLACES, 0, std::move(attrs));
  UpdatePlacesCorrector::Config places;
  places.use_temp_values = true;
  DsgUpdater::Config config;
  config.enable_node_merging = false;
  config.correctors.emplace_back("places", places);
  DsgUpdater updater(config, source, output);
  gtsam::Values values;
  values.insert(0, gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(4, 5, 6)));
  auto info = std::make_shared<UpdateInfo>();
  info->places_values = &values;
  updater.callUpdateFunctions(10, info);
  EXPECT_TRUE(output->graph->getNode(0).attributes().position.isApprox(
      Eigen::Vector3d(4, 5, 6)));
  source->getNode(0).attributes().is_active = false;
  source->getNode(0).attributes().position = Eigen::Vector3d(2, 3, 4);
  values.update(0, gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(7, 8, 9)));
  updater.callUpdateFunctions(20, info);
  EXPECT_TRUE(output->graph->getNode(0).attributes().position.isApprox(
      Eigen::Vector3d(7, 8, 9)));
  EXPECT_TRUE(
      source->getNode(0).attributes().position.isApprox(Eigen::Vector3d(2, 3, 4)));
}

TEST(DsgUpdater, IndependentReconciliation) {
  const auto output = test::makeSharedDsg();
  const auto source = output->graph->clone();
  source->emplaceNode(DsgLayers::OBJECTS, 0, geometry(false));
  source->emplaceNode(DsgLayers::OBJECTS, 1, geometry());
  source->getNewNodes(true);
  auto deformation =
      kimera_pgmo::DeformationGraph::load(test::get_resource_path() / "graph.json");
  auto info = std::make_shared<UpdateInfo>();
  info->deformation_graph = deformation.get();
  DsgUpdater updater(updaterConfig(), source, output);
  const auto update = updater.correctGraph(10, info);
  const auto& corrected = updater.correctedGraph();
  ASSERT_EQ(corrected.numNodes(), 2u);
  EXPECT_EQ(output->graph->numNodes(), 0u);
  EXPECT_TRUE(corrected.getNode(0).attributes().position.isApprox(
      Eigen::Vector3d(1, 2, 3), 1e-6));

  GenericUpdateFunctor::Config objects;
  objects.layer = "OBJECTS";
  Reconciler::Config config;
  config.update_functors.emplace_back("objects", objects);
  Reconciler merging(config);
  auto merged = test::makeSharedDsg();
  merging.update(corrected, *merged, update);
  ASSERT_EQ(merged->graph->numNodes(), 1u);
  EXPECT_EQ(merged->merges.at(1), 0u);

  config.enable_node_merging = false;
  Reconciler preserving(config);
  auto unmerged = test::makeSharedDsg();
  preserving.update(corrected, *unmerged, update);
  EXPECT_EQ(unmerged->graph->numNodes(), 2u);
  EXPECT_EQ(corrected.numNodes(), 2u);
  EXPECT_TRUE(corrected.hasNode(1));
  EXPECT_TRUE(corrected.getNode(0).attributes().position.isApprox(
      Eigen::Vector3d(1, 2, 3), 1e-6));
  EXPECT_TRUE(
      source->getNode(0).attributes().position.isApprox(Eigen::Vector3d(0, 3, 1)));
}

TEST(DsgUpdater, MergesArchivedArrivals) {
  const auto output = test::makeSharedDsg();
  const auto source = output->graph->clone();
  source->emplaceNode(DsgLayers::OBJECTS, 0, geometry(false));
  auto deformation =
      kimera_pgmo::DeformationGraph::load(test::get_resource_path() / "graph.json");
  auto info = std::make_shared<UpdateInfo>();
  info->deformation_graph = deformation.get();
  auto config = updaterConfig();
  GenericUpdateFunctor::Config merging;
  merging.layer = "OBJECTS";
  config.update_functors.clear();
  config.update_functors.emplace_back("objects", merging);
  DsgUpdater updater(config, source, output);
  updater.callUpdateFunctions(10, info);

  auto arrival = geometry(false);
  arrival->position.x() = 0.05;
  source->emplaceNode(DsgLayers::OBJECTS, 1, std::move(arrival));
  updater.callUpdateFunctions(20, info);
  EXPECT_EQ(output->graph->numNodes(), 1u);
  EXPECT_EQ(output->merges.at(1), 0u);
  const auto& corrected = updater.correctedGraph().getNode(1).attributes();
  EXPECT_FALSE(corrected.is_active);
  EXPECT_TRUE(corrected.position.isApprox(Eigen::Vector3d(1.05, 2, 3), 1e-6));
}

TEST(DsgUpdater, RefreshesArchivedAgentPoses) {
  const auto output = test::makeSharedDsg();
  const auto source = output->graph->clone();
  const NodeId id = NodeSymbol('a', 0);
  source->emplaceNode(
      2,
      id,
      std::make_unique<AgentNodeAttributes>(std::chrono::seconds(0),
                                            Eigen::Quaterniond::Identity(),
                                            Eigen::Vector3d::Zero(),
                                            id),
      'a');
  DsgUpdater::Config config;
  config.correctors.emplace_back("agents", UpdateAgentsCorrector::Config{});
  DsgUpdater updater(config, source, output);
  gtsam::Values poses;
  poses.insert(id, gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(1, 2, 3)));
  auto info = std::make_shared<UpdateInfo>();
  info->pgmo_values = &poses;
  updater.callUpdateFunctions(10, info);
  EXPECT_FALSE(output->graph->getNode(id).attributes().is_active);

  poses.update(id, gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(4, 5, 6)));
  updater.callUpdateFunctions(20, info);
  EXPECT_TRUE(output->graph->getNode(id).attributes().position.isApprox(
      Eigen::Vector3d(4, 5, 6)));
  EXPECT_TRUE(
      source->getNode(id).attributes().position.isApprox(Eigen::Vector3d::Zero()));
}

}  // namespace hydra
