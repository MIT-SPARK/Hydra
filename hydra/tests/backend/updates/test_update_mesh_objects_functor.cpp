#include <gtest/gtest.h>
#include <kimera_pgmo/deformation_graph.h>
#include <spark_dsg/node_attributes.h>
#include <spark_dsg/scene_graph.h>

#include "hydra/backend/dsg_updater.h"
#include "hydra/backend/updates/update_mesh_objects_functor.h"
#include "hydra_test/resources.h"
#include "hydra_test/shared_dsg_fixture.h"

namespace hydra {
namespace {

using spark_dsg::BoundingBox;
using spark_dsg::DsgLayers;
using spark_dsg::NodeId;
using spark_dsg::ObjectNodeAttributes;
using spark_dsg::SceneGraph;

void addObject(SceneGraph& graph, NodeId id, uint32_t label) {
  auto attrs = std::make_unique<ObjectNodeAttributes>();
  attrs->position = Eigen::Vector3d(0.5 * id, 0, 0);
  attrs->bounding_box =
      BoundingBox(Eigen::Vector3f::Constant(2), attrs->position.cast<float>());
  attrs->semantic_label = label;
  attrs->is_active = id == 1;
  attrs->mesh = spark_dsg::Mesh(false, false, false, false);
  attrs->mesh.points = {{-0.25, 0, 0}, {0.25, 0, 0}, {0, 0.25, 0}};
  graph.emplaceNode(DsgLayers::OBJECTS, id, std::move(attrs));
}

}  // namespace

TEST(UpdateMeshObjectsFunctor, ProposesOverlappingMerge) {
  auto dsg = test::makeSharedDsg();
  addObject(*dsg->graph, 0, 1);
  addObject(*dsg->graph, 1, 1);
  UpdateMeshObjectsFunctor functor(UpdateMeshObjectsFunctor::Config{});
  const auto info = std::make_shared<ReconciliationInfo>();
  functor.call(*dsg->graph, *dsg, info);
  const MergeList expected{{1, 0}};
  EXPECT_EQ(functor.findMerges(*dsg->graph, info), expected);
}

TEST(UpdateMeshObjectsFunctor, RejectsDifferentLabels) {
  auto dsg = test::makeSharedDsg();
  addObject(*dsg->graph, 0, 1);
  addObject(*dsg->graph, 1, 2);
  UpdateMeshObjectsFunctor functor(UpdateMeshObjectsFunctor::Config{});
  const auto info = std::make_shared<ReconciliationInfo>();
  functor.call(*dsg->graph, *dsg, info);
  EXPECT_TRUE(functor.findMerges(*dsg->graph, info).empty());
}

TEST(UpdateMeshObjectsFunctor, RejectsIndexedObjects) {
  auto dsg = test::makeSharedDsg();
  addObject(*dsg->graph, 0, 1);
  addObject(*dsg->graph, 1, 1);
  dsg->graph->getNode(1).attributes<ObjectNodeAttributes>().mesh_connections = {0};
  UpdateMeshObjectsFunctor functor(UpdateMeshObjectsFunctor::Config{});
  const auto info = std::make_shared<ReconciliationInfo>();
  functor.call(*dsg->graph, *dsg, info);
  EXPECT_TRUE(functor.findMerges(*dsg->graph, info).empty());
  EXPECT_EQ(functor.mergeAttributes(*dsg->graph, {0, 1}), nullptr);
}

TEST(UpdateMeshObjectsFunctor, RejectsEmptyGeometry) {
  auto dsg = test::makeSharedDsg();
  addObject(*dsg->graph, 0, 1);
  addObject(*dsg->graph, 1, 1);
  dsg->graph->getNode(1).attributes<ObjectNodeAttributes>().mesh.clear();
  UpdateMeshObjectsFunctor functor(UpdateMeshObjectsFunctor::Config{});
  const auto info = std::make_shared<ReconciliationInfo>();
  functor.call(*dsg->graph, *dsg, info);
  EXPECT_TRUE(functor.findMerges(*dsg->graph, info).empty());
  EXPECT_EQ(functor.mergeAttributes(*dsg->graph, {0, 1}), nullptr);
}

TEST(UpdateMeshObjectsFunctor, RejectsSurfaceMeshes) {
  auto dsg = test::makeSharedDsg();
  addObject(*dsg->graph, 0, 1);
  addObject(*dsg->graph, 1, 1);
  dsg->graph->getNode(1).attributes<ObjectNodeAttributes>().mesh.faces = {{0, 1, 2}};
  UpdateMeshObjectsFunctor functor(UpdateMeshObjectsFunctor::Config{});
  const auto info = std::make_shared<ReconciliationInfo>();
  functor.call(*dsg->graph, *dsg, info);
  EXPECT_TRUE(functor.findMerges(*dsg->graph, info).empty());
  EXPECT_EQ(functor.mergeAttributes(*dsg->graph, {0, 1}), nullptr);
}

TEST(UpdateMeshObjectsFunctor, RejectsDifferentVertexFields) {
  auto dsg = test::makeSharedDsg();
  addObject(*dsg->graph, 0, 1);
  addObject(*dsg->graph, 1, 1);
  auto& mesh = dsg->graph->getNode(1).attributes<ObjectNodeAttributes>().mesh;
  mesh = spark_dsg::Mesh(true, false, false, false);
  mesh.resizeVertices(1);
  mesh.setPos(0, Eigen::Vector3f::Zero());
  UpdateMeshObjectsFunctor functor(UpdateMeshObjectsFunctor::Config{});
  const auto info = std::make_shared<ReconciliationInfo>();
  functor.call(*dsg->graph, *dsg, info);
  EXPECT_TRUE(functor.findMerges(*dsg->graph, info).empty());
  EXPECT_EQ(functor.mergeAttributes(*dsg->graph, {0, 1}), nullptr);
}

TEST(UpdateMeshObjectsFunctor, MergesStoredGeometry) {
  auto dsg = test::makeSharedDsg();
  addObject(*dsg->graph, 0, 1);
  addObject(*dsg->graph, 1, 1);
  auto& first = dsg->graph->getNode(0).attributes<ObjectNodeAttributes>();
  first.bounding_box.type = BoundingBox::Type::OBB;
  first.mesh = spark_dsg::Mesh(true, false, true, false);
  first.mesh.points = {{-0.5, 0, 0}, {0.5, 0, 0}, {0, 0.5, 0}};
  first.mesh.labels = {1, 1, 1};
  first.mesh.colors = {spark_dsg::Color(255, 0, 0),
                       spark_dsg::Color(0, 255, 0),
                       spark_dsg::Color(0, 0, 255)};
  auto& second = dsg->graph->getNode(1).attributes<ObjectNodeAttributes>();
  second.mesh = spark_dsg::Mesh(true, false, true, false);
  second.mesh.points = {{0, 0, 0}, {0.5, 0.5, 0.5}};
  second.mesh.labels = {2, 2};
  second.mesh.colors = {spark_dsg::Color(255, 0, 255), spark_dsg::Color(255, 255, 255)};
  Eigen::Matrix3f rotation;
  rotation << 0, -1, 0, 1, 0, 0, 0, 0, 1;
  second.bounding_box.type = BoundingBox::Type::OBB;
  second.bounding_box.world_R_center = rotation;

  UpdateMeshObjectsFunctor functor(UpdateMeshObjectsFunctor::Config{});
  const auto merged = functor.mergeAttributes(*dsg->graph, {0, 1});
  ASSERT_NE(merged, nullptr);
  const auto& attrs = dynamic_cast<const ObjectNodeAttributes&>(*merged);
  ASSERT_EQ(attrs.mesh.numVertices(), 4u);
  EXPECT_EQ(attrs.mesh.numFaces(), 0u);
  EXPECT_EQ(attrs.bounding_box.type, BoundingBox::Type::AABB);
  EXPECT_TRUE(attrs.position.isApprox(Eigen::Vector3d(0, 0.25, 0.125)));
  EXPECT_TRUE(attrs.bounding_box.dimensions.isApprox(Eigen::Vector3f(1, 0.5, 0.5)));
  EXPECT_TRUE(attrs.bounding_box.pointToWorldFrame(attrs.mesh.pos(3))
                  .isApprox(Eigen::Vector3f(0, 0.5, 0.5)));
  EXPECT_EQ(attrs.mesh.color(1), spark_dsg::Color(0, 255, 0));
  EXPECT_TRUE(attrs.mesh_connections.empty());
  EXPECT_TRUE(attrs.is_active);
}

TEST(UpdateMeshObjectsFunctor, SamplesMergedWorldGeometry) {
  auto dsg = test::makeSharedDsg();
  addObject(*dsg->graph, 0, 1);
  addObject(*dsg->graph, 1, 1);
  auto& first = dsg->graph->getNode(0).attributes<ObjectNodeAttributes>();
  first.bounding_box.world_P_center.setZero();
  first.mesh = spark_dsg::Mesh(true, false, false, false);
  first.mesh.points = {{0.1, 0.1, 0.1}, {0.3, 0.1, 0.1}};
  first.mesh.colors = {spark_dsg::Color(255, 0, 0), spark_dsg::Color(0, 255, 0)};
  auto& second = dsg->graph->getNode(1).attributes<ObjectNodeAttributes>();
  second.bounding_box.world_P_center = Eigen::Vector3f::UnitX();
  second.mesh = spark_dsg::Mesh(true, false, false, false);
  second.mesh.points = {{0.1, 0.1, 0.1}};
  second.mesh.colors = {spark_dsg::Color(0, 0, 255)};
  UpdateMeshObjectsFunctor::Config config;
  config.geometry_sampling = {1.0};
  UpdateMeshObjectsFunctor functor(config);
  const auto merged = functor.mergeAttributes(*dsg->graph, {0, 1});
  ASSERT_NE(merged, nullptr);
  const auto& attrs = dynamic_cast<const ObjectNodeAttributes&>(*merged);
  ASSERT_EQ(attrs.mesh.numVertices(), 2u);
  EXPECT_TRUE(attrs.position.isApprox(Eigen::Vector3d(0.5, 0.1, 0.1), 1e-6));
  EXPECT_TRUE(attrs.bounding_box.dimensions.isApprox(Eigen::Vector3f(1, 0, 0)));
  EXPECT_TRUE(attrs.bounding_box.pointToWorldFrame(attrs.mesh.pos(0))
                  .isApprox(Eigen::Vector3f(0.2, 0.1, 0.1)));
  EXPECT_TRUE(attrs.bounding_box.pointToWorldFrame(attrs.mesh.pos(1))
                  .isApprox(Eigen::Vector3f(1.1, 0.1, 0.1)));
  EXPECT_EQ(attrs.mesh.color(0), spark_dsg::Color(255, 0, 0));
  EXPECT_EQ(attrs.mesh.color(1), spark_dsg::Color(0, 0, 255));
}

TEST(UpdateMeshObjectsFunctor, MergesCorrectedIndexFreeGeometry) {
  auto output = test::makeSharedDsg();
  SceneGraph::Ptr source = output->graph->empty_like();
  for (NodeId id = 0; id < 2; ++id) {
    auto attrs = std::make_unique<ObjectNodeAttributes>();
    attrs->position = Eigen::Vector3d(0.2 * id, 3, 1);
    attrs->bounding_box =
        BoundingBox(Eigen::Vector3f::Constant(2), attrs->position.cast<float>());
    attrs->semantic_label = 1;
    attrs->last_update_time_ns = 10;
    attrs->is_active = id == 1;
    attrs->mesh = spark_dsg::Mesh(false, false, false, false);
    attrs->mesh.points = {{0, 0, 0}};
    if (id == 0) {
      attrs->mesh.points = {{-0.25, 0, 0}, {0, 0, 0}, {0.25, 0, 0}};
    }

    source->emplaceNode(DsgLayers::OBJECTS, id, std::move(attrs));
  }

  source->getNewNodes(true);
  DsgUpdater::Config config;
  config.update_functors.emplace_back("objects", UpdateMeshObjectsFunctor::Config{});
  DsgUpdater updater(config, source, output);
  auto deformation =
      kimera_pgmo::DeformationGraph::load(test::get_resource_path() / "graph.json");
  auto info = std::make_shared<UpdateInfo>();
  info->deformation_graph = deformation.get();
  const auto correction = updater.correctGraph(10, info);
  const auto& corrected = updater.correctedGraph();
  EXPECT_TRUE(corrected.getPosition(0).isApprox(Eigen::Vector3d(1, 2, 3), 1e-6));
  const Eigen::Vector3d expected =
      (3 * corrected.getPosition(0) + corrected.getPosition(1)) / 4;
  updater.reconcileGraph(correction);
  ASSERT_EQ(output->merges.size(), 1u);
  const auto parent = output->merges.at(1);
  const auto& result =
      output->graph->getNode(parent).attributes<ObjectNodeAttributes>();
  EXPECT_TRUE(result.position.isApprox(expected, 1e-6));
  EXPECT_TRUE(result.mesh_connections.empty());
  EXPECT_EQ(result.mesh.numVertices(), 4u);
  EXPECT_TRUE(source->getPosition(0).isApprox(Eigen::Vector3d(0, 3, 1)));

  auto& observation = source->getNode(1).attributes<ObjectNodeAttributes>();
  observation.position.x() = 0.3;
  observation.bounding_box.world_P_center.x() = 0.3;
  observation.mesh.points = {{-0.1, 0, 0}, {0.1, 0, 0}};
  observation.last_update_time_ns = 11;
  const auto next = updater.correctGraph(11, info);
  const Eigen::Vector3d next_expected =
      (3 * corrected.getPosition(0) + 2 * corrected.getPosition(1)) / 5;
  updater.reconcileGraph(next);
  const auto& refreshed =
      output->graph->getNode(parent).attributes<ObjectNodeAttributes>();
  EXPECT_TRUE(refreshed.position.isApprox(next_expected, 1e-6));
  EXPECT_EQ(refreshed.mesh.numVertices(), 5u);
  EXPECT_TRUE(observation.mesh.pos(0).isApprox(Eigen::Vector3f(-0.1, 0, 0)));
}

}  // namespace hydra
