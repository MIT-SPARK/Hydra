#include <gtest/gtest.h>
#include <hydra/backend/dsg_updater.h>
#include <hydra/backend/merge_tracker.h>
#include <hydra/backend/updates/update_surface_places_functor.h>
#include <hydra/places/2d_places/place_geometry.h>
#include <kimera_pgmo/deformation_graph.h>
#include <spark_dsg/scene_graph.h>

#include "hydra_test/resources.h"

namespace hydra {
namespace {

using spark_dsg::NodeId;
using spark_dsg::Place2dNodeAttributes;

std::unique_ptr<Place2dNodeAttributes> patch(double x,
                                             double y,
                                             double z,
                                             double width = 1.5) {
  auto attrs = std::make_unique<Place2dNodeAttributes>();
  const float dx = width / 2;
  const float center_x = x;
  const float center_y = y;
  const float height = z;
  const std::vector<Eigen::Vector3f> points{{center_x - dx, center_y - 0.5f, height},
                                            {center_x + dx, center_y - 0.5f, height},
                                            {center_x + dx, center_y + 0.5f, height},
                                            {center_x - dx, center_y + 0.5f, height}};
  EXPECT_TRUE(fitSurfacePlace(points, 1, *attrs));
  attrs->points = points;
  attrs->semantic_label = 1;
  attrs->last_update_time_ns = 10;
  attrs->is_active = false;
  attrs->max_extent = 3.0;
  return attrs;
}

}  // namespace

TEST(Update2dPlacesFunctor, PreservesSupportAndSizeBound) {
  SharedDsgInfo dsg(SharedDsgInfo::Config{});
  auto first = patch(0.75, 0, 0);
  first->num_support_points = 12;
  first->max_extent = 2.5;
  auto second = patch(1.75, 0, 0);
  second->num_support_points = 4;
  dsg.graph->emplaceNode(spark_dsg::DsgLayers::MESH_PLACES, 0, std::move(first));
  dsg.graph->emplaceNode(spark_dsg::DsgLayers::MESH_PLACES, 1, std::move(second));
  Update2dPlacesFunctor functor(Update2dPlacesFunctor::Config{});
  const auto merged = functor.mergeAttributes(*dsg.graph, {0, 1});
  ASSERT_NE(merged, nullptr);
  const auto& attrs = dynamic_cast<const Place2dNodeAttributes&>(*merged);
  EXPECT_TRUE(attrs.position.isApprox(Eigen::Vector3d(1, 0, 0)));
  EXPECT_EQ(attrs.num_support_points, 16u);
  ASSERT_EQ(attrs.points.size(), 8u);
  EXPECT_TRUE(attrs.points.front().isApprox(Eigen::Vector3f(0, -0.5, 0)));
  EXPECT_TRUE(attrs.points.back().isApprox(Eigen::Vector3f(1, 0.5, 0)));
  EXPECT_EQ(attrs.max_extent, 2.5);
}

TEST(Update2dPlacesFunctor, RejectsZeroSupport) {
  SharedDsgInfo dsg(SharedDsgInfo::Config{});
  auto attrs = patch(0, 0, 0);
  attrs->num_support_points = 0;
  dsg.graph->emplaceNode(spark_dsg::DsgLayers::MESH_PLACES, 0, std::move(attrs));
  Update2dPlacesFunctor functor(Update2dPlacesFunctor::Config{});
  EXPECT_EQ(functor.mergeAttributes(*dsg.graph, {0}), nullptr);
}

TEST(Update2dPlacesFunctor, RejectsOversizedMergeGroup) {
  SharedDsgInfo dsg(SharedDsgInfo::Config{});
  for (NodeId i = 0; i < 3; ++i) {
    dsg.graph->emplaceNode(spark_dsg::DsgLayers::MESH_PLACES, i, patch(0.75 + i, 0, 0));
  }

  dsg.graph->getNode(1).attributes().is_active = true;
  const auto unmerged = dsg.graph->clone();
  Update2dPlacesFunctor functor(Update2dPlacesFunctor::Config{});
  MergeTracker tracker;
  EXPECT_EQ(tracker.applyMerges(
                *unmerged,
                {{1, 0}, {2, 1}},
                dsg,
                [&](const auto& graph, const auto& nodes) {
                  return functor.mergeAttributes(graph, nodes);
                },
                [&](const auto& graph, const auto& nodes) {
                  return functor.canMerge(graph, nodes);
                }),
            1u);
  ASSERT_EQ(dsg.graph->numNodes(), 2u);
  EXPECT_TRUE(dsg.graph->hasNode(2));
  EXPECT_EQ(dsg.merges.at(1), 0u);
  EXPECT_FALSE(dsg.merges.count(2));
  const auto& result = dsg.graph->getNode(0).attributes<Place2dNodeAttributes>();
  EXPECT_FALSE(result.is_active);
  EXPECT_NEAR(surfacePlaceSize(result.boundary), 2.5, 1e-6);
}

TEST(Update2dPlacesCorrector, SkipsMissingDeformation) {
  SharedDsgInfo dsg(SharedDsgInfo::Config{});
  dsg.graph->emplaceNode(spark_dsg::DsgLayers::MESH_PLACES, 0, patch(0, 0, 0));
  const auto original = dsg.graph->clone();
  auto info = std::make_shared<UpdateInfo>();
  info->full_update = true;
  Update2dPlacesCorrector corrector(Update2dPlacesCorrector::Config{});
  const auto layer = *original->getLayerKey(spark_dsg::DsgLayers::MESH_PLACES);
  EXPECT_TRUE(corrector.call(*original, *dsg.graph, layer, info).empty());
  EXPECT_EQ(dsg.graph->getNode(0).attributes(), original->getNode(0).attributes());
}

TEST(Update2dPlacesCorrector, DeformsOriginalBoundaryRepeatedly) {
  SharedDsgInfo dsg(SharedDsgInfo::Config{});
  auto attrs = patch(0, 3, 1, 1);
  attrs->is_active = true;
  const auto original_boundary = attrs->boundary;
  dsg.graph->emplaceNode(spark_dsg::DsgLayers::MESH_PLACES, 0, std::move(attrs));
  const auto original = dsg.graph->clone();
  auto deformation =
      kimera_pgmo::DeformationGraph::load(test::get_resource_path() / "graph.json");
  auto info = std::make_shared<UpdateInfo>();
  info->deformation_graph = deformation.get();
  info->full_update = true;
  Update2dPlacesCorrector corrector(Update2dPlacesCorrector::Config{});
  const auto layer = *original->getLayerKey(spark_dsg::DsgLayers::MESH_PLACES);
  corrector.call(*original, *dsg.graph, layer, info);
  const auto first = dsg.graph->getNode(0).attributes<Place2dNodeAttributes>();
  EXPECT_TRUE(first.position.isApprox(Eigen::Vector3d(1, 2, 3), 1e-6));
  ASSERT_FALSE(first.boundary.empty());
  EXPECT_FALSE(first.boundary.front().isApprox(original_boundary.front()));
  for (size_t i = 0; i < 3; ++i) {
    corrector.call(*original, *dsg.graph, layer, info);
    const auto& result = dsg.graph->getNode(0).attributes<Place2dNodeAttributes>();
    EXPECT_TRUE(result.position.isApprox(first.position));
    ASSERT_FALSE(result.points.empty());
    EXPECT_TRUE(result.points.front().isApprox(first.points.front()));
    ASSERT_EQ(result.boundary.size(), first.boundary.size());
    for (size_t j = 0; j < result.boundary.size(); ++j) {
      EXPECT_TRUE(result.boundary[j].isApprox(first.boundary[j], 1e-6));
    }

    EXPECT_TRUE(result.ellipse_matrix_compress.isApprox(first.ellipse_matrix_compress));
  }
}

TEST(Update2dPlacesFunctor, RestoresOversizedGroupDuringUpdates) {
  auto dsg = std::make_shared<SharedDsgInfo>(SharedDsgInfo::Config{});
  auto source = dsg->graph->clone();
  source->emplaceNode(spark_dsg::DsgLayers::MESH_PLACES, 0, patch(0.75, 0, 0));
  auto active = patch(1.75, 0, 0);
  active->is_active = true;
  source->emplaceNode(spark_dsg::DsgLayers::MESH_PLACES, 1, std::move(active));
  source->getNewNodes(true);
  DsgUpdater::Config config;
  config.correctors.emplace(spark_dsg::DsgLayers::MESH_PLACES,
                            Update2dPlacesCorrector::Config{});
  config.update_functors.emplace_back("surface_places",
                                      Update2dPlacesFunctor::Config{});
  DsgUpdater updater(config, source, dsg);
  auto info = std::make_shared<UpdateInfo>();
  updater.callUpdateFunctions(10, info);
  ASSERT_EQ(dsg->merges.size(), 1u);
  ASSERT_EQ(dsg->merges.at(1), 0u);
  ASSERT_FALSE(dsg->graph->hasNode(1));

  auto moved = patch(5, 0, 0);
  moved->is_active = true;
  moved->last_update_time_ns = 20;
  source->setNodeAttributes(1, std::move(moved));
  updater.callUpdateFunctions(20, info);
  EXPECT_TRUE(dsg->merges.empty());
  ASSERT_TRUE(dsg->graph->hasNode(1));
  const auto& restored = dsg->graph->getNode(1).attributes<Place2dNodeAttributes>();
  EXPECT_NEAR(restored.position.x(), 5.0, 1e-6);
  EXPECT_NEAR(surfacePlaceSize(restored.boundary), 1.5, 1e-6);
}

TEST(Update2dPlacesFunctor, ReconcilesCorrectedArchivedEdges) {
  auto output = std::make_shared<SharedDsgInfo>(SharedDsgInfo::Config{});
  spark_dsg::SceneGraph::Ptr source = output->graph->empty_like();
  source->emplaceNode(spark_dsg::DsgLayers::MESH_PLACES, 0, patch(0, 0, 0));
  source->emplaceNode(spark_dsg::DsgLayers::MESH_PLACES, 1, patch(1, 0, 0));
  source->insertEdge(0, 1);
  source->getNewNodes(true);
  Reconciler::Config config;
  config.enable_node_merging = false;
  config.update_functors.emplace_back("surface_places",
                                      Update2dPlacesFunctor::Config{});
  Reconciler reconciler(config);
  auto info = std::make_shared<ReconciliationInfo>();
  reconciler.update(*source, *output, info);
  ASSERT_TRUE(output->graph->hasEdge(0, 1));

  source->setNodeAttributes(0, patch(0, 0, 2));
  info->updated_nodes = {0};
  reconciler.update(*source, *output, info);
  EXPECT_FALSE(output->graph->hasEdge(0, 1));

  info->updated_nodes.clear();
  reconciler.update(*source, *output, info);
  EXPECT_FALSE(output->graph->hasEdge(0, 1));
}

}  // namespace hydra
