/* -----------------------------------------------------------------------------
 * Copyright 2022 Massachusetts Institute of Technology.
 * All Rights Reserved
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 *  1. Redistributions of source code must retain the above copyright notice,
 *     this list of conditions and the following disclaimer.
 *
 *  2. Redistributions in binary form must reproduce the above copyright notice,
 *     this list of conditions and the following disclaimer in the documentation
 *     and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 *
 * Research was sponsored by the United States Air Force Research Laboratory and
 * the United States Air Force Artificial Intelligence Accelerator and was
 * accomplished under Cooperative Agreement Number FA8750-19-2-1000. The views
 * and conclusions contained in this document are those of the authors and should
 * not be interpreted as representing the official policies, either expressed or
 * implied, of the United States Air Force or the U.S. Government. The U.S.
 * Government is authorized to reproduce and distribute reprints for Government
 * purposes notwithstanding any copyright notation herein.
 * -------------------------------------------------------------------------- */
#include <gtest/gtest.h>
#include <spark_dsg/node_attributes.h>
#include <spark_dsg/scene_graph.h>

#include "hydra/backend/updates/update_objects_functor.h"
#include "hydra_test/shared_dsg_fixture.h"

namespace hydra {

using spark_dsg::BoundingBox;
using spark_dsg::DsgLayers;
using spark_dsg::Mesh;
using spark_dsg::NodeId;
using spark_dsg::ObjectNodeAttributes;
using spark_dsg::SceneGraph;

namespace {

void addObject(SceneGraph& graph, NodeId id, uint32_t label) {
  auto attrs = std::make_unique<ObjectNodeAttributes>();
  attrs->position = Eigen::Vector3d::Zero();
  attrs->bounding_box =
      BoundingBox(Eigen::Vector3f::Constant(2), Eigen::Vector3f::Zero());
  attrs->semantic_label = label;
  attrs->is_active = id == 1;
  attrs->mesh_connections = {2 * id, 2 * id + 1};
  graph.emplaceNode(DsgLayers::OBJECTS, id, std::move(attrs));
}

inline Eigen::Vector3d nodePos(const SceneGraph& graph, NodeId id) {
  return graph.getNode(id).attributes().position;
}

}  // namespace

TEST(UpdateObjectsCorrector, UsesOptimizedMesh) {
  auto dsg = test::makeSharedDsg();
  auto attrs = std::make_unique<ObjectNodeAttributes>();
  attrs->position = Eigen::Vector3d(10, 10, 10);
  attrs->bounding_box.type = BoundingBox::Type::AABB;
  attrs->mesh_connections = {0, 1};
  attrs->is_active = true;
  dsg->graph->emplaceNode(DsgLayers::OBJECTS, 0, std::move(attrs));

  const auto odometric = dsg->graph->clone();
  auto mesh = std::make_shared<Mesh>();
  mesh->resizeVertices(2);
  mesh->setPos(0, Mesh::Pos(-1, -2, -3));
  mesh->setPos(1, Mesh::Pos(1, 2, 3));
  dsg->graph->setMesh(mesh);

  UpdateObjectsCorrector corrector(UpdateObjectsCorrector::Config{});
  corrector.call(*odometric, *dsg->graph, 2, std::make_shared<UpdateInfo>());

  const auto& result = dsg->graph->getNode(0).attributes<ObjectNodeAttributes>();
  EXPECT_TRUE(result.position.isApprox(Eigen::Vector3d::Zero()));
  EXPECT_TRUE(result.bounding_box.dimensions.isApprox(Eigen::Vector3f(2, 4, 6)));
  EXPECT_TRUE(nodePos(*odometric, 0).isApprox(Eigen::Vector3d(10, 10, 10)));
}

TEST(UpdateObjectsFunctor, ProposesOverlappingMerge) {
  auto dsg = test::makeSharedDsg();
  addObject(*dsg->graph, 0, 1);
  addObject(*dsg->graph, 1, 1);
  UpdateObjectsFunctor functor(UpdateObjectsFunctor::Config{});
  const auto info = std::make_shared<ReconciliationInfo>();
  functor.call(*dsg->graph, *dsg, info);
  const MergeList expected{{1, 0}};
  EXPECT_EQ(functor.findMerges(*dsg->graph, info), expected);
}

TEST(UpdateObjectsFunctor, RejectsDifferentLabels) {
  auto dsg = test::makeSharedDsg();
  addObject(*dsg->graph, 0, 1);
  addObject(*dsg->graph, 1, 2);
  UpdateObjectsFunctor functor(UpdateObjectsFunctor::Config{});
  const auto info = std::make_shared<ReconciliationInfo>();
  functor.call(*dsg->graph, *dsg, info);
  EXPECT_TRUE(functor.findMerges(*dsg->graph, info).empty());
}

TEST(UpdateObjectsFunctor, CombinesIndividualGeometry) {
  auto dsg = test::makeSharedDsg();
  addObject(*dsg->graph, 0, 1);
  addObject(*dsg->graph, 1, 1);
  auto mesh = std::make_shared<Mesh>();
  mesh->resizeVertices(4);
  mesh->setPos(0, Mesh::Pos(-1, -1, -1));
  mesh->setPos(1, Mesh::Pos(1, 1, 1));
  mesh->setPos(2, Mesh::Pos(0, 0, 0));
  mesh->setPos(3, Mesh::Pos(2, 2, 2));
  dsg->graph->setMesh(mesh);
  UpdateObjectsFunctor functor(UpdateObjectsFunctor::Config{});
  const auto result = functor.mergeAttributes(*dsg->graph, {0, 1});
  ASSERT_TRUE(result);
  const auto& attrs = dynamic_cast<const ObjectNodeAttributes&>(*result);
  EXPECT_TRUE(attrs.position.isApprox(Eigen::Vector3d::Constant(0.5)));
  EXPECT_EQ(attrs.mesh_connections, (std::list<size_t>{0, 1, 2, 3}));
  EXPECT_TRUE(
      dsg->graph->getNode(0).attributes().position.isApprox(Eigen::Vector3d::Zero()));
}

}  // namespace hydra
