#include <gtest/gtest.h>
#include <hydra/backend/dsg_updater.h>
#include <hydra/backend/updates/update_surface_places_functor.h>
#include <hydra/places/2d_places/place_geometry.h>
#include <spark_dsg/scene_graph.h>

namespace hydra {
namespace {

using spark_dsg::NodeId;
using PlaceAttrs = spark_dsg::Place2dNodeAttributes;

PlaceAttrs::Ptr patch(double x, double y, double z, double width = 1.5) {
  auto attrs = std::make_unique<PlaceAttrs>();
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
  return attrs;
}

DsgUpdater::Config updaterConfig() {
  DsgUpdater::Config config;
  config.update_functors.emplace_back("surface_places",
                                      Update2dPlacesFunctor::Config{});
  config.exhaustive_functors = {"surface_places"};
  return config;
}

struct SurfaceUpdate {
  SharedDsgInfo::Ptr output = std::make_shared<SharedDsgInfo>(SharedDsgInfo::Config{});
  spark_dsg::SceneGraph::Ptr source = output->graph->empty_like();
  DsgUpdater updater{updaterConfig(), source, output};
  uint64_t timestamp = 0;

  void add(NodeId id, double x, bool active = false) {
    auto attrs = patch(x, 0, 0);
    attrs->is_active = active;
    source->emplaceNode(spark_dsg::DsgLayers::MESH_PLACES, id, std::move(attrs));
  }

  void step(bool full_update = false) {
    auto info = std::make_shared<UpdateInfo>();
    info->full_update = full_update;
    ++timestamp;
    updater.callUpdateFunctions(timestamp, info);
  }
};

}  // namespace

TEST(Update2dPlacesFunctor, MergesFinalizedRevisit) {
  SurfaceUpdate update;
  update.add(0, 0, true);
  update.step();
  update.add(1, 0.25, true);
  update.source->getNode(0).attributes().is_active = false;
  update.step();
  ASSERT_TRUE(update.output->graph->hasEdge(0, 1));
  const auto original = update.output->graph->getNode(0).attributes().clone();
  update.step(true);
  EXPECT_EQ(update.output->graph->numNodes(), 2u);
  EXPECT_TRUE(update.output->merges.empty());
  ASSERT_TRUE(update.output->graph->hasEdge(0, 1));

  update.source->getNode(1).attributes().is_active = false;
  update.step();
  ASSERT_EQ(update.output->graph->numNodes(), 1u);
  ASSERT_EQ(update.output->merges.at(1), 0u);
  EXPECT_EQ(update.output->graph->getNode(0).attributes(), *original);
}

TEST(Update2dPlacesFunctor, ExcludesNewlyArchivedTargets) {
  SurfaceUpdate update;
  update.add(0, 0, true);
  update.add(1, 0.25, true);
  update.step();
  update.source->getNode(0).attributes().is_active = false;
  update.source->getNode(1).attributes().is_active = false;
  update.step(true);
  EXPECT_EQ(update.output->graph->numNodes(), 2u);
  EXPECT_TRUE(update.output->merges.empty());
  update.step();
  EXPECT_EQ(update.output->graph->numNodes(), 2u);
  EXPECT_TRUE(update.output->merges.empty());
}

TEST(Update2dPlacesFunctor, ChoosesOneArchivedTarget) {
  SurfaceUpdate update;
  update.add(0, 0);
  update.add(1, 1);
  update.step();
  update.add(2, 0.4);
  update.step();
  ASSERT_EQ(update.output->graph->numNodes(), 2u);
  EXPECT_TRUE(update.output->graph->hasNode(0));
  EXPECT_TRUE(update.output->graph->hasNode(1));
  ASSERT_EQ(update.output->merges.size(), 1u);
  EXPECT_EQ(update.output->merges.at(2), 0u);
}

TEST(Update2dPlacesFunctor, UpdatesTemporaryOverlapEdges) {
  SurfaceUpdate update;
  update.add(0, 0);
  update.step();
  update.add(1, 0.25, true);
  update.step();
  ASSERT_TRUE(update.output->graph->hasEdge(0, 1));

  auto moved = patch(5, 0, 0);
  moved->is_active = true;
  update.source->setNodeAttributes(1, std::move(moved));
  update.step();
  EXPECT_FALSE(update.output->graph->hasEdge(0, 1));
  EXPECT_TRUE(update.output->merges.empty());
}

TEST(Update2dPlacesFunctor, IgnoresMergedAwayGeometry) {
  SurfaceUpdate update;
  update.add(0, 0);
  update.step();
  update.add(1, 0.25);
  update.step();
  ASSERT_EQ(update.output->merges.at(1), 0u);

  update.add(2, 1.6);
  update.step();
  EXPECT_TRUE(update.output->graph->hasNode(2));
  EXPECT_FALSE(update.output->merges.count(2));
}

TEST(Update2dPlacesFunctor, PreservesFrontendNeighbors) {
  SurfaceUpdate update;
  update.add(0, 0);
  update.step();
  update.add(1, 0.25, true);
  update.source->insertEdge(0, 1);
  update.step();
  update.source->getNode(1).attributes().is_active = false;
  update.step();
  EXPECT_EQ(update.output->graph->numNodes(), 2u);
  EXPECT_TRUE(update.output->merges.empty());
  EXPECT_TRUE(update.output->graph->hasEdge(0, 1));
}

TEST(Update2dPlacesFunctor, SeparatesDifferentLabels) {
  SurfaceUpdate update;
  update.add(0, 0);
  update.step();
  update.add(1, 0.25);
  update.source->getNode(1).attributes<PlaceAttrs>().semantic_label = 2;
  update.step();
  EXPECT_EQ(update.output->graph->numNodes(), 2u);
  EXPECT_TRUE(update.output->merges.empty());
}

TEST(Update2dPlacesFunctor, SeparatesDifferentHeights) {
  SurfaceUpdate update;
  update.add(0, 0);
  update.step();
  update.source->emplaceNode(spark_dsg::DsgLayers::MESH_PLACES, 1, patch(0.25, 0, 2));
  update.step();
  EXPECT_EQ(update.output->graph->numNodes(), 2u);
  EXPECT_TRUE(update.output->merges.empty());
}

TEST(Update2dPlacesFunctor, KeepsDisjointFootprints) {
  SurfaceUpdate update;
  update.add(0, 0);
  update.step();
  update.add(1, 1.6);
  update.step();
  EXPECT_EQ(update.output->graph->numNodes(), 2u);
  EXPECT_TRUE(update.output->merges.empty());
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

TEST(Update2dPlacesFunctor, PreservesTransformedContacts) {
  SharedDsgInfo dsg(SharedDsgInfo::Config{});
  auto first = patch(0, 0, 0, 0.1);
  auto second = first->clone();
  Eigen::Isometry3d shift = Eigen::Isometry3d::Identity();
  shift.translation().x() = 0.1;
  second->transform(shift);
  Eigen::Isometry3d correction = Eigen::Isometry3d::Identity();
  correction.linear() =
      Eigen::AngleAxisd(0.4, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  correction.translation() = Eigen::Vector3d(10, 20, 0);
  first->transform(correction);
  second->transform(correction);
  auto edge = std::make_unique<spark_dsg::EdgeAttributes>();
  edge->weighted = true;
  edge->weight = 0.1;
  dsg.graph->emplaceNode(spark_dsg::DsgLayers::MESH_PLACES, 0, std::move(first));
  dsg.graph->emplaceNode(spark_dsg::DsgLayers::MESH_PLACES, 1, std::move(second));
  dsg.graph->insertEdge(0, 1, std::move(edge));
  Update2dPlacesFunctor::Config config;
  config.connection_overlap_threshold = 2;
  Update2dPlacesFunctor functor(config);
  functor.cleanup(nullptr, dsg);
  ASSERT_TRUE(dsg.graph->hasEdge(0, 1));
  EXPECT_DOUBLE_EQ(dsg.graph->getEdge(0, 1).info->weight, 0.1);
}

}  // namespace hydra
