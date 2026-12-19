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
#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/Values.h>
#include <spark_dsg/node_attributes.h>
#include <spark_dsg/node_symbol.h>
#include <spark_dsg/scene_graph.h>

#include "hydra/backend/updates/update_places_functor.h"
#include "hydra_test/shared_dsg_fixture.h"

namespace hydra {
namespace {

inline Eigen::Vector3d nodePos(const spark_dsg::SceneGraph& graph,
                               spark_dsg::NodeId id) {
  return graph.getNode(id).attributes().position;
}

}  // namespace

using spark_dsg::DsgLayers;
using spark_dsg::NodeId;
using spark_dsg::PlaceNodeAttributes;

TEST(UpdatePlacesCorrector, ValueUpdateCorrect) {
  auto dsg = test::makeSharedDsg();
  for (NodeId id = 0; id < 2; ++id) {
    auto attrs = std::make_unique<PlaceNodeAttributes>();
    attrs->position = Eigen::Vector3d(1, 2, 3);
    attrs->is_active = true;
    dsg->graph->emplaceNode(DsgLayers::PLACES, id, std::move(attrs));
  }

  const auto odometric = dsg->graph->clone();

  gtsam::Values values;
  values.insert(0, gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(4, 5, 6)));
  auto info = std::make_shared<UpdateInfo>();
  info->places_values = &values;

  UpdatePlacesCorrector corrector(UpdatePlacesCorrector::Config{});
  const auto updated = corrector.call(*odometric, *dsg->graph, 3, info);
  EXPECT_EQ(updated, NodeUpdates{0});
  EXPECT_TRUE(nodePos(*dsg->graph, 0).isApprox(Eigen::Vector3d(4, 5, 6)));
  EXPECT_TRUE(nodePos(*dsg->graph, 1).isApprox(Eigen::Vector3d(1, 2, 3)));
  EXPECT_TRUE(nodePos(*odometric, 0).isApprox(Eigen::Vector3d(1, 2, 3)));
}

TEST(UpdatePlacesFunctor, ProposesNearbyMerge) {
  auto dsg = test::makeSharedDsg();
  for (NodeId id = 0; id < 3; ++id) {
    auto attrs = std::make_unique<PlaceNodeAttributes>();
    attrs->position = Eigen::Vector3d(id == 0 ? 1.0 : 7.0, 0, 0);
    attrs->distance = 1.0;
    attrs->is_active = id == 2;
    dsg->graph->emplaceNode(DsgLayers::PLACES, id, std::move(attrs));
  }

  UpdatePlacesFunctor functor(UpdatePlacesFunctor::Config{});
  const auto info = std::make_shared<ReconciliationInfo>();
  functor.call(*dsg->graph, *dsg, info);
  const MergeList expected{{2, 1}};
  EXPECT_EQ(functor.findMerges(*dsg->graph, info), expected);
}

TEST(UpdatePlacesFunctor, RejectsUnequalClearance) {
  auto dsg = test::makeSharedDsg();
  for (NodeId id = 0; id < 2; ++id) {
    auto attrs = std::make_unique<PlaceNodeAttributes>();
    attrs->position = Eigen::Vector3d::Zero();
    attrs->distance = id == 0 ? 1.0 : 2.0;
    attrs->is_active = id == 1;
    dsg->graph->emplaceNode(DsgLayers::PLACES, id, std::move(attrs));
  }

  UpdatePlacesFunctor functor(UpdatePlacesFunctor::Config{});
  const auto info = std::make_shared<ReconciliationInfo>();
  functor.call(*dsg->graph, *dsg, info);
  EXPECT_TRUE(functor.findMerges(*dsg->graph, info).empty());
}

}  // namespace hydra
