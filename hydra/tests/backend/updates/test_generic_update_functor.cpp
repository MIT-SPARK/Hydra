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
#include <kimera_pgmo/deformation_graph.h>
#include <spark_dsg/node_attributes.h>
#include <spark_dsg/scene_graph.h>

#include "hydra/backend/association_strategies.h"
#include "hydra/backend/updates/generic_update_functor.h"
#include "hydra_test/resources.h"
#include "hydra_test/shared_dsg_fixture.h"

namespace hydra {
namespace {

inline Eigen::Vector3d nodePos(const spark_dsg::SceneGraph& graph,
                               spark_dsg::NodeId id) {
  return graph.getNode(id).attributes().position;
}

}  // namespace

using kimera_pgmo::DeformationGraph;
using spark_dsg::DsgLayers;
using spark_dsg::NodeAttributes;
using spark_dsg::NodeId;

TEST(DeformationCorrector, RepeatedDeformationCorrect) {
  auto deformation = DeformationGraph::load(test::get_resource_path() / "graph.json");
  auto info = std::make_shared<UpdateInfo>();
  info->deformation_graph = deformation.get();

  auto dsg = test::makeSharedDsg();
  auto& graph = *dsg->graph;

  auto attrs = std::make_unique<NodeAttributes>();
  attrs->position << 0.0, 3.0, 1.0;
  attrs->is_active = true;
  attrs->last_update_time_ns = 10;
  graph.emplaceNode(DsgLayers::OBJECTS, 0, std::move(attrs));

  const auto source = graph.clone();

  DeformationCorrector::Config config;
  const DeformationCorrector corrector(config);

  const Eigen::Vector3d expected(1.0, 2.0, 3.0);
  corrector.call(*source, graph, 2, info);
  EXPECT_TRUE(nodePos(graph, 0).isApprox(expected, 1e-6));

  // second call will still result in expected node
  corrector.call(*source, graph, 2, info);
  EXPECT_TRUE(nodePos(graph, 0).isApprox(expected, 1e-6));

  // source graph is unchanged
  EXPECT_TRUE(nodePos(*source, 0).isApprox(Eigen::Vector3d(0, 3, 1)));
}

TEST(GenericUpdateFunctor, DisabledMerging) {
  auto input = test::makeSharedDsg();
  for (NodeId id = 0; id < 2; ++id) {
    auto attrs = std::make_unique<NodeAttributes>();
    attrs->position = Eigen::Vector3d::Zero();
    attrs->is_active = id == 1;
    input->graph->emplaceNode(DsgLayers::OBJECTS, id, std::move(attrs));
  }

  GenericUpdateFunctor::Config objects;
  objects.layer = "OBJECTS";
  objects.enable_merging = false;
  GenericUpdateFunctor functor(objects);
  const auto info = std::make_shared<ReconciliationInfo>();
  functor.call(*input->graph, *input, info);
  EXPECT_TRUE(functor.findMerges(*input->graph, info).empty());
}

TEST(GenericUpdateFunctor, FiltersCandidatePairs) {
  auto input = test::makeSharedDsg();
  for (NodeId id = 0; id < 3; ++id) {
    auto attrs = std::make_unique<NodeAttributes>();
    attrs->is_active = id == 0;
    input->graph->emplaceNode(DsgLayers::OBJECTS, id, std::move(attrs));
  }

  GenericUpdateFunctor::Config config;
  config.layer = DsgLayers::OBJECTS;
  config.merge_proposer.strategy = association::Pairwise::Config{};
  GenericUpdateFunctor unfiltered(config);
  const auto info = std::make_shared<ReconciliationInfo>();
  unfiltered.call(*input->graph, *input, info);
  const MergeList all{{0, 1}, {0, 2}};
  EXPECT_EQ(unfiltered.findMerges(*input->graph, info), all);

  GenericUpdateFunctor filtered(
      config, [](const auto&, const auto& rhs) { return rhs.id == 2; });
  filtered.call(*input->graph, *input, info);
  const MergeList expected{{0, 2}};
  EXPECT_EQ(filtered.findMerges(*input->graph, info), expected);
}

}  // namespace hydra
