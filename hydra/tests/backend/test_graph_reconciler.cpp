#include <gtest/gtest.h>
#include <spark_dsg/node_attributes.h>
#include <spark_dsg/node_symbol.h>

#include <nlohmann/json.hpp>

#include "hydra/backend/graph_reconciler.h"
#include "hydra/backend/updates/generic_update_functor.h"
#include "hydra_test/shared_dsg_fixture.h"

namespace hydra {
using namespace spark_dsg;

TEST(Reconciler, PreservesMergeMetadata) {
  auto dsg = test::makeSharedDsg();
  dsg->graph->emplaceNode(
      DsgLayers::OBJECTS, "O2"_id, std::make_unique<NodeAttributes>());
  const NodeId original = "O0"_id;
  const NodeId parent = "O2"_id;
  const nlohmann::json mapping{{std::to_string(original), parent}};
  dsg->graph->metadata.add(nlohmann::json{{"node_merges", mapping}});

  Reconciler reconciler(Reconciler::Config{});
  const auto result = reconciler.reconcile(*dsg->graph);
  ASSERT_TRUE(result);
  EXPECT_EQ(result->metadata.get().at("node_merges"), mapping);
}

TEST(Reconciler, PreservesArchivedAnnotations) {
  auto input = test::makeSharedDsg();
  auto attrs = std::make_unique<SemanticNodeAttributes>();
  attrs->semantic_label = 3;
  attrs->is_active = false;
  input->graph->emplaceNode(DsgLayers::OBJECTS, 0, std::move(attrs));
  auto output = test::makeSharedDsg();
  Reconciler reconciler(Reconciler::Config{});
  const auto info = std::make_shared<ReconciliationInfo>();
  reconciler.update(*input->graph, *output, info);
  output->graph->getNode(0).attributes<SemanticNodeAttributes>().semantic_label = 12;
  reconciler.update(*input->graph, *output, info);
  EXPECT_EQ(
      output->graph->getNode(0).attributes<SemanticNodeAttributes>().semantic_label,
      12u);
  EXPECT_EQ(
      input->graph->getNode(0).attributes<SemanticNodeAttributes>().semantic_label, 3u);
}

TEST(Reconciler, IndependentMergePolicies) {
  auto input = test::makeSharedDsg();
  for (NodeId id = 0; id < 2; ++id) {
    auto attrs = std::make_unique<NodeAttributes>();
    attrs->position = Eigen::Vector3d(1, 2, 3);
    attrs->is_active = id == 1;
    input->graph->emplaceNode(DsgLayers::OBJECTS, id, std::move(attrs));
  }

  GenericUpdateFunctor::Config objects;
  objects.layer = DsgLayers::OBJECTS;
  Reconciler::Config config;
  config.update_functors.emplace_back("objects", objects);
  const auto merged = Reconciler(config).reconcile(*input->graph);
  ASSERT_EQ(merged->numNodes(), 1u);
  EXPECT_TRUE(
      merged->getNode(0).attributes().position.isApprox(Eigen::Vector3d(1, 2, 3)));

  config.enable_node_merging = false;
  const auto unmerged = Reconciler(config).reconcile(*input->graph);
  EXPECT_EQ(unmerged->numNodes(), 2u);
  EXPECT_EQ(input->graph->numNodes(), 2u);
}

}  // namespace hydra
