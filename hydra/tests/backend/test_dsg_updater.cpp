#include <gtest/gtest.h>
#include <gtsam/geometry/Pose3.h>
#include <kimera_pgmo/deformation_graph.h>
#include <spark_dsg/node_attributes.h>
#include <spark_dsg/node_symbol.h>

#include <nlohmann/json.hpp>

#include "hydra/backend/dsg_updater.h"
#include "hydra/backend/updates/generic_update_functor.h"
#include "hydra/backend/updates/update_agents_corrector.h"
#include "hydra/backend/updates/update_objects_functor.h"
#include "hydra/backend/updates/update_places_functor.h"
#include "hydra/utils/temp_path.h"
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

}  // namespace

TEST(DsgUpdater, CorrectsArchivedArrivals) {
  const auto output = test::makeSharedDsg();
  const auto source = output->graph->clone();
  source->emplaceNode(DsgLayers::OBJECTS, 0, geometry(false));

  auto deformation =
      kimera_pgmo::DeformationGraph::load(test::get_resource_path() / "graph.json");
  auto info = std::make_shared<UpdateInfo>();
  info->deformation_graph = deformation.get();

  DsgUpdater updater(DsgUpdater::Config{}, source, output);
  updater.callUpdateFunctions(10, info);
  EXPECT_TRUE(output->graph->getNode(0).attributes().position.isApprox(
      Eigen::Vector3d(1, 2, 3), 1e-6));
  EXPECT_FALSE(source->getNode(0).attributes().is_active);
}

TEST(DsgUpdater, RemovesDeletedNodes) {
  const auto output = test::makeSharedDsg();
  const auto source = output->graph->clone();
  source->emplaceNode(DsgLayers::OBJECTS, 0, geometry());
  const auto info = std::make_shared<UpdateInfo>();
  DsgUpdater updater(DsgUpdater::Config{}, source, output);
  updater.callUpdateFunctions(10, info);
  ASSERT_TRUE(output->graph->hasNode(0));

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
  DsgUpdater updater(DsgUpdater::Config{}, source, output);
  updater.finalize(info);
  const auto& result = output->graph->getNode(0).attributes();
  EXPECT_TRUE(result.position.isApprox(Eigen::Vector3d(1, 2, 3), 1e-6));
  EXPECT_FALSE(result.is_active);
  EXPECT_TRUE(
      source->getNode(0).attributes().position.isApprox(Eigen::Vector3d(0, 3, 1)));
}

TEST(DsgUpdater, CorrectionLeavesOutputUntouched) {
  const auto output = test::makeSharedDsg();
  const auto odometric = output->graph->clone();
  odometric->emplaceNode(DsgLayers::OBJECTS, 0, geometry());
  auto deformation =
      kimera_pgmo::DeformationGraph::load(test::get_resource_path() / "graph.json");
  auto info = std::make_shared<UpdateInfo>();
  info->deformation_graph = deformation.get();
  DsgUpdater updater(DsgUpdater::Config{}, odometric, output);
  const auto update = updater.correctGraph(10, info);
  EXPECT_EQ(output->graph->numNodes(), 0u);
  EXPECT_EQ(updater.correctedGraph().numNodes(), 1u);

  updater.reconcileGraph(update);
  EXPECT_EQ(output->graph->numNodes(), 1u);
}

TEST(DsgUpdater, MergesArchivedArrivals) {
  const auto output = test::makeSharedDsg();
  const auto source = output->graph->clone();
  source->emplaceNode(DsgLayers::OBJECTS, 0, geometry(false));
  auto deformation =
      kimera_pgmo::DeformationGraph::load(test::get_resource_path() / "graph.json");
  auto info = std::make_shared<UpdateInfo>();
  info->deformation_graph = deformation.get();
  auto config = DsgUpdater::Config{};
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
  source->emplaceNode(DsgLayers::OBJECTS, 0, geometry());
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
  config.correctors.emplace("AGENTS", UpdateAgentsCorrector::Config{});
  DsgUpdater updater(config, source, output);
  gtsam::Values poses;
  poses.insert(id, gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(1, 2, 3)));
  auto info = std::make_shared<UpdateInfo>();
  auto deformation =
      kimera_pgmo::DeformationGraph::load(test::get_resource_path() / "graph.json");
  info->deformation_graph = deformation.get();
  info->pgmo_values = &poses;
  updater.callUpdateFunctions(10, info);
  EXPECT_FALSE(output->graph->getNode(id).attributes().is_active);
  EXPECT_TRUE(output->graph->getNode(0).attributes().position.isApprox(
      Eigen::Vector3d(1, 2, 3), 1e-6));

  poses.update(id, gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(4, 5, 6)));
  updater.callUpdateFunctions(20, info);
  EXPECT_TRUE(output->graph->getNode(id).attributes().position.isApprox(
      Eigen::Vector3d(4, 5, 6)));
  EXPECT_TRUE(
      source->getNode(id).attributes().position.isApprox(Eigen::Vector3d::Zero()));
}

TEST(DsgUpdater, SavesMergeMetadata) {
  const auto tempdir = utils::TempDirectory::system_default("hydra-merges-", true);
  auto dsg = test::makeSharedDsg();
  auto& merged = *dsg->graph;
  merged.metadata.add(nlohmann::json{{"source", "test"}});
  for (size_t i = 0; i < 4; ++i) {
    merged.emplaceNode(
        DsgLayers::OBJECTS, NodeSymbol('O', i), std::make_unique<NodeAttributes>());
  }

  const auto unmerged = merged.clone();
  dsg->merges = {{"O1"_id, "O2"_id}, {"O0"_id, "O2"_id}};

  DsgUpdater updater(DsgUpdater::Config{}, unmerged, dsg);
  const DataDirectory output(tempdir.path);
  updater.save(output, "backend");
  const auto path = tempdir / "backend/dsg.json";
  auto saved = SceneGraph::load(path);
  const NodeId parent = "O2"_id;
  const nlohmann::json expected{{std::to_string("O0"_id), parent},
                                {std::to_string("O1"_id), parent}};
  EXPECT_EQ(saved->metadata.get().at("node_merges"), expected);
  EXPECT_EQ(saved->metadata.get().at("source"), "test");
  EXPECT_FALSE(std::filesystem::exists(tempdir / "backend/merges.json"));

  // Saving again replaces the map, including after all merges are cleared.
  dsg->merges.clear();
  updater.save(output, "backend");
  saved = SceneGraph::load(path);
  EXPECT_EQ(saved->metadata.get().at("node_merges"), nlohmann::json::object());
  EXPECT_EQ(saved->metadata.get().at("source"), "test");
}

TEST(DsgUpdater, OverridesOnlySelectedLayer) {
  auto output = std::make_shared<SharedDsgInfo>(SharedDsgInfo::Config{});
  SceneGraph::Ptr odometric = output->graph->empty_like();
  odometric->emplaceNode(DsgLayers::OBJECTS, 0, geometry());
  odometric->emplaceNode(DsgLayers::PLACES, 1, geometry());
  odometric->emplaceNode(DsgLayers::MESH_PLACES, 2, geometry());
  auto deformation =
      kimera_pgmo::DeformationGraph::load(test::get_resource_path() / "graph.json");
  gtsam::Values values;
  values.insert(1, gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(7, 8, 9)));
  auto info = std::make_shared<UpdateInfo>();
  info->deformation_graph = deformation.get();
  info->places_values = &values;
  DsgUpdater::Config config;
  config.correctors.emplace(DsgLayers::PLACES, UpdatePlacesCorrector::Config{});
  DsgUpdater updater(config, odometric, output);
  updater.callUpdateFunctions(10, info);
  EXPECT_TRUE(output->graph->getNode(1).attributes().position.isApprox(
      Eigen::Vector3d(7, 8, 9)));
  EXPECT_TRUE(output->graph->getNode(0).attributes().position.isApprox(
      Eigen::Vector3d(1, 2, 3), 1e-6));
  EXPECT_TRUE(output->graph->getNode(2).attributes().position.isApprox(
      Eigen::Vector3d(1, 2, 3), 1e-6));
}

TEST(DsgUpdater, CorrectsLatePartitions) {
  auto output = std::make_shared<SharedDsgInfo>(SharedDsgInfo::Config{});
  SceneGraph::Ptr odometric = output->graph->empty_like();
  auto deformation =
      kimera_pgmo::DeformationGraph::load(test::get_resource_path() / "graph.json");
  auto info = std::make_shared<UpdateInfo>();
  info->deformation_graph = deformation.get();
  DsgUpdater updater(DsgUpdater::Config{}, odometric, output);
  updater.callUpdateFunctions(10, info);
  odometric->emplaceNode(6, 0, geometry(false), 1);
  updater.callUpdateFunctions(20, info);
  EXPECT_TRUE(output->graph->getNode(0).attributes().position.isApprox(
      Eigen::Vector3d(1, 2, 3), 1e-6));
  EXPECT_FALSE(output->graph->getNode(0).attributes().is_active);
}

TEST(DsgUpdater, DisablesLayerCorrection) {
  auto output = test::makeSharedDsg();
  SceneGraph::Ptr odometric = output->graph->empty_like();
  odometric->emplaceNode(DsgLayers::OBJECTS, 0, geometry());
  auto deformation =
      kimera_pgmo::DeformationGraph::load(test::get_resource_path() / "graph.json");
  auto info = std::make_shared<UpdateInfo>();
  info->deformation_graph = deformation.get();
  DsgUpdater::Config config;
  config.correctors.emplace(DsgLayers::OBJECTS,
                            config::VirtualConfig<CorrectionFunctor, true>{});
  DsgUpdater updater(config, odometric, output);
  updater.callUpdateFunctions(10, info);
  EXPECT_TRUE(output->graph->getNode(0).attributes().position.isApprox(
      Eigen::Vector3d(0, 3, 1)));
}

TEST(DsgUpdater, RefreshesMergedGeometry) {
  auto output = test::makeSharedDsg();
  SceneGraph::Ptr source = output->graph->empty_like();
  auto mesh = std::make_shared<Mesh>();
  mesh->resizeVertices(4);
  mesh->setPos(0, Mesh::Pos(-1, -1, -1));
  mesh->setPos(1, Mesh::Pos(1, 1, 1));
  mesh->setPos(2, Mesh::Pos(-0.5, -0.5, -0.5));
  mesh->setPos(3, Mesh::Pos(1.5, 1.5, 1.5));
  output->graph->setMesh(mesh);
  for (size_t i = 0; i < 2; ++i) {
    auto attrs = std::make_unique<ObjectNodeAttributes>();
    attrs->position = Eigen::Vector3d(10 + 10 * i, 0, 0);
    attrs->bounding_box =
        BoundingBox(Eigen::Vector3f::Ones(), attrs->position.cast<float>());
    attrs->semantic_label = 1;
    attrs->mesh_connections = {2 * i, 2 * i + 1};
    attrs->is_active = i == 1;
    source->emplaceNode(DsgLayers::OBJECTS, i, std::move(attrs));
  }

  source->getNewNodes(true);
  DsgUpdater::Config config;
  config.correctors.emplace(DsgLayers::OBJECTS, UpdateObjectsCorrector::Config{});
  config.update_functors.emplace_back("objects", UpdateObjectsFunctor::Config{});
  DsgUpdater updater(config, source, output);
  auto info = std::make_shared<UpdateInfo>();
  updater.callUpdateFunctions(10, info);
  ASSERT_EQ(output->merges.size(), 1u);
  const auto parent = output->merges.at(1);
  const auto& attrs = output->graph->getNode(parent).attributes<ObjectNodeAttributes>();
  EXPECT_TRUE(attrs.position.isApprox(Eigen::Vector3d::Constant(0.25)));
  EXPECT_EQ(attrs.mesh_connections.size(), 4u);

  // A full update must recompute the aggregate from individual optimized members.
  mesh->setPos(2, Mesh::Pos(0, 0, 0));
  mesh->setPos(3, Mesh::Pos(2, 2, 2));
  info->full_update = true;
  updater.callUpdateFunctions(20, info);
  const auto& updated =
      output->graph->getNode(parent).attributes<ObjectNodeAttributes>();
  EXPECT_TRUE(updated.position.isApprox(Eigen::Vector3d::Constant(0.5)));
  EXPECT_EQ(updated.mesh_connections.size(), 4u);
  EXPECT_EQ(output->graph->numNodes(), 1u);
  EXPECT_TRUE(
      source->getNode(0).attributes().position.isApprox(Eigen::Vector3d(10, 0, 0)));
  EXPECT_TRUE(
      source->getNode(1).attributes().position.isApprox(Eigen::Vector3d(20, 0, 0)));
  EXPECT_FALSE(source->hasMesh());
}

}  // namespace hydra
