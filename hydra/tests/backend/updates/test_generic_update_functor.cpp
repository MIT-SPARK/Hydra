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
#include <config_utilities/printing.h>
#include <gtest/gtest.h>
#include <hydra/backend/graph_reconciler.h>
#include <hydra/backend/updates/generic_update_functor.h>
#include <kimera_pgmo/deformation_graph.h>
#include <spark_dsg/scene_graph.h>

#include "hydra/utils/logging.h"
#include "hydra_test/resources.h"
#include "hydra_test/shared_dsg_fixture.h"

using namespace spark_dsg;

namespace hydra {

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
  Reconciler::Config config;
  config.update_functors.emplace_back("objects", objects);
  const auto output = Reconciler(config).reconcile(*input->graph);
  EXPECT_EQ(output->numNodes(), 2u);
  EXPECT_TRUE(output->hasNode(0));
  EXPECT_TRUE(output->hasNode(1));
}

TEST(DeformationCorrector, PreservesOdometricGeometry) {
  auto dsg = test::makeSharedDsg();
  auto& graph = *dsg->graph;
  auto attrs = std::make_unique<NodeAttributes>();
  attrs->position << 0, 3, 1;
  attrs->is_active = true;
  attrs->last_update_time_ns = 10;
  graph.emplaceNode(DsgLayers::OBJECTS, 0, std::move(attrs));
  const auto source = graph.clone();
  DeformationCorrector::Config config;
  config.layer = "OBJECTS";
  DeformationCorrector corrector(config);
  auto info = std::make_shared<UpdateInfo>();
  corrector.call(*source, graph, info);
  EXPECT_TRUE(
      graph.getNode(0).attributes().position.isApprox(Eigen::Vector3d(0, 3, 1)));

  auto deformation =
      kimera_pgmo::DeformationGraph::load(test::get_resource_path() / "graph.json");
  info->deformation_graph = deformation.get();
  for (size_t i = 0; i < 2; ++i) {
    corrector.call(*source, graph, info);
    EXPECT_TRUE(graph.getNode(0).attributes().position.isApprox(
        Eigen::Vector3d(1, 2, 3), 1e-6));
  }

  EXPECT_TRUE(
      source->getNode(0).attributes().position.isApprox(Eigen::Vector3d(0, 3, 1)));
}

}  // namespace hydra
