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
#include <config_utilities/parsing/yaml.h>
#include <gtest/gtest.h>
#include <hydra/loop_closure/detector.h>
#include <spark_dsg/node_attributes.h>
#include <spark_dsg/node_symbol.h>

#include <array>

#include "hydra_test_config.h"

using namespace spark_dsg;

namespace hydra::lcd {
namespace {

struct TestRegistrationSolver : DsgRegistrationSolver {
  RegistrationSolution solve(const SceneGraph&,
                             const DsgRegistrationInput&,
                             NodeId query_agent) const override {
    return {true,
            query_agent,
            "a0"_id,
            Eigen::Vector3d(1.0, 2.0, 3.0),
            Eigen::Quaterniond::Identity(),
            0};
  }
};

struct LcdRegistrationTests : public ::testing::Test {
  void SetUp() override {
    using namespace std::chrono_literals;
    const std::array<Eigen::Vector3d, 5> object_positions{Eigen::Vector3d::Zero(),
                                                          Eigen::Vector3d::UnitX(),
                                                          Eigen::Vector3d::UnitY(),
                                                          Eigen::Vector3d::UnitZ(),
                                                          Eigen::Vector3d::Ones()};
    for (size_t i = 0; i < 2; ++i) {
      const Eigen::Vector3d origin(10.0 * i, 0.0, 0.0);
      const auto place = NodeSymbol('p', i);
      const auto agent = NodeSymbol('a', i);
      auto place_attrs = std::make_unique<PlaceNodeAttributes>(1.0, 0);
      place_attrs->position = origin;
      graph.emplaceNode(DsgLayers::PLACES, place, std::move(place_attrs));
      graph.emplaceNode(2,
                        agent,
                        std::make_unique<AgentNodeAttributes>(
                            40s * i, Eigen::Quaterniond::Identity(), origin, 0),
                        'a');
      graph.insertEdge(place, agent);

      for (size_t j = 0; j < object_positions.size(); ++j) {
        auto attrs = std::make_unique<ObjectNodeAttributes>();
        attrs->position = origin + object_positions[j];
        attrs->semantic_label = j;
        const auto object = NodeSymbol('O', i * object_positions.size() + j);
        graph.emplaceNode(DsgLayers::OBJECTS, object, std::move(attrs));
        graph.insertEdge(place, object);
      }
    }

    const auto profile = YAML::LoadFile(HYDRA_PACKAGE_PATH "/config/lcd/default.yaml");
    config = config::fromYaml<LcdDetector::Config>(profile["lcd"]);
  }

  SceneGraph graph;
  LcdDetector::Config config;
};

TEST_F(LcdRegistrationTests, DefaultObjectRegistrationUsesAvailableSolver) {
  LcdDetector detector(config, 10);
  detector.updateDescriptorCache(graph, {"p0"_id});
  const auto results = detector.detect(graph, "a1"_id);

  const auto level = detector.getLayerRemapping().at(DsgLayers::OBJECTS);
  EXPECT_EQ(detector.getLatestMatches().at(level).match_root,
            std::vector<NodeId>{"p0"_id});
#if HYDRA_USE_TEASER
  ASSERT_EQ(results.size(), 1u);
  EXPECT_EQ(results.front().from_node, "a1"_id);
  EXPECT_EQ(results.front().to_node, "a0"_id);
  EXPECT_TRUE(results.front().to_T_from().matrix().isIdentity(1.0e-6));
#else
  EXPECT_TRUE(results.empty());
#endif
}

TEST_F(LcdRegistrationTests, InjectedSolverProducesObjectConstraint) {
  LcdDetector detector(config, 10);
  detector.setRegistrationSolver(detector.getLayerRemapping().at(DsgLayers::OBJECTS),
                                 std::make_unique<TestRegistrationSolver>());
  detector.updateDescriptorCache(graph, {"p0"_id});
  const auto results = detector.detect(graph, "a1"_id);

  ASSERT_EQ(results.size(), 1u);
  EXPECT_EQ(results.front().from_node, "a1"_id);
  EXPECT_EQ(results.front().to_node, "a0"_id);
  EXPECT_TRUE(results.front().to_p_from.isApprox(Eigen::Vector3d(1.0, 2.0, 3.0)));
}

}  // namespace

struct LcdDetectorTests : public ::testing::Test {
  LcdDetectorTests() = default;

  virtual ~LcdDetectorTests() = default;

  virtual void SetUp() override {
    dsg.reset(new SceneGraph());

    config.object_extraction = SubgraphConfig(5.0);
    config.places_extraction = SubgraphConfig(5.0);
    config.place_histogram_config = HistogramConfig<double>(0.5, 2.5, 30);
    DescriptorMatchConfig matching;
    matching.min_score = 0.8;
    matching.min_registration_score = 0.8;
    matching.max_registration_matches = 1;
    matching.min_score_ratio = 0.0;
    matching.min_match_separation_m = 0.0;
    config.agent_search_config = matching;
    config.objects.matching = matching;
    config.places.matching = matching;
  }

  LcdDetector::Config config;
  SceneGraph::Ptr dsg;
};

TEST_F(LcdDetectorTests, TestEmptyUpdate) {
  LcdDetector detector(config, 20);
  std::unordered_set<NodeId> active_places;
  detector.updateDescriptorCache(*dsg, active_places);
  EXPECT_EQ(0u, detector.numGraphDescriptors(DsgLayers::PLACES));
  EXPECT_EQ(0u, detector.numGraphDescriptors(DsgLayers::OBJECTS));
  EXPECT_EQ(0u, detector.numAgentDescriptors());
}

TEST_F(LcdDetectorTests, TestInvalidNodeUpdate) {
  LcdDetector detector(config, 20);
  std::unordered_set<NodeId> active_places{1, 2, 3, 4, 5};
  detector.updateDescriptorCache(*dsg, active_places);
  EXPECT_EQ(0u, detector.numGraphDescriptors(DsgLayers::PLACES));
  EXPECT_EQ(0u, detector.numGraphDescriptors(DsgLayers::OBJECTS));
  EXPECT_EQ(0u, detector.numAgentDescriptors());
}

TEST_F(LcdDetectorTests, TestNoChildren) {
  dsg->emplaceNode(DsgLayers::PLACES, 1, std::make_unique<NodeAttributes>());
  dsg->emplaceNode(DsgLayers::PLACES, 2, std::make_unique<NodeAttributes>());
  dsg->emplaceNode(DsgLayers::PLACES, 3, std::make_unique<NodeAttributes>());
  dsg->emplaceNode(DsgLayers::PLACES, 4, std::make_unique<NodeAttributes>());
  dsg->emplaceNode(DsgLayers::PLACES, 5, std::make_unique<NodeAttributes>());

  LcdDetector detector(config, 20);
  std::unordered_set<NodeId> active_places{1, 2, 3, 4, 5};
  detector.updateDescriptorCache(*dsg, active_places);
  EXPECT_EQ(0u, detector.numGraphDescriptors(DsgLayers::PLACES));
  EXPECT_EQ(0u, detector.numGraphDescriptors(DsgLayers::OBJECTS));
  EXPECT_EQ(0u, detector.numAgentDescriptors());
}

TEST_F(LcdDetectorTests, TestNoDynamicChildren) {
  dsg->emplaceNode(DsgLayers::PLACES, 1, std::make_unique<NodeAttributes>());
  dsg->emplaceNode(DsgLayers::OBJECTS, 2, std::make_unique<NodeAttributes>());
  dsg->emplaceNode(DsgLayers::OBJECTS, 3, std::make_unique<NodeAttributes>());
  dsg->insertEdge(1, 2);
  dsg->insertEdge(1, 3);

  LcdDetector detector(config, 20);
  std::unordered_set<NodeId> active_places{1, 2, 3, 4, 5};
  detector.updateDescriptorCache(*dsg, active_places);
  EXPECT_EQ(0u, detector.numGraphDescriptors(DsgLayers::PLACES));
  EXPECT_EQ(0u, detector.numGraphDescriptors(DsgLayers::OBJECTS));
  EXPECT_EQ(0u, detector.numAgentDescriptors());
}

TEST_F(LcdDetectorTests, TestActualChildren) {
  using namespace std::chrono_literals;
  dsg->emplaceNode(DsgLayers::PLACES, 1, std::make_unique<PlaceNodeAttributes>());
  dsg->emplaceNode(DsgLayers::OBJECTS, 2, std::make_unique<ObjectNodeAttributes>());
  dsg->emplaceNode(
      2,
      "a0"_id,
      std::make_unique<AgentNodeAttributes>(
          10ns, Eigen::Quaterniond::Identity(), Eigen::Vector3d::Zero(), 0),
      'a');
  dsg->emplaceNode(
      2,
      "a1"_id,
      std::make_unique<AgentNodeAttributes>(
          20ns, Eigen::Quaterniond::Identity(), Eigen::Vector3d::Zero(), 0),
      'a');
  dsg->insertEdge(1, 2);
  dsg->insertEdge(1, NodeSymbol('a', 0));
  dsg->insertEdge(1, NodeSymbol('a', 1));

  LcdDetector detector(config, 20);
  std::unordered_set<NodeId> active_places{1};
  detector.updateDescriptorCache(*dsg, active_places);
  EXPECT_EQ(1u, detector.numGraphDescriptors(DsgLayers::PLACES));
  EXPECT_EQ(1u, detector.numGraphDescriptors(DsgLayers::OBJECTS));
  EXPECT_EQ(2u, detector.numAgentDescriptors());
}

TEST_F(LcdDetectorTests, TestEmptySearch) {
  using namespace std::chrono_literals;
  dsg->emplaceNode(
      2,
      "a0"_id,
      std::make_unique<AgentNodeAttributes>(
          10ns, Eigen::Quaterniond::Identity(), Eigen::Vector3d::Zero(), 0),
      'a');

  LcdDetector detector(config, 20);
  std::unordered_set<NodeId> active_places{1};

  const auto results = detector.detect(*dsg, NodeSymbol('a', 0));
  EXPECT_EQ(0u, results.size());
}

TEST_F(LcdDetectorTests, TestNonEmptySearch) {
  using namespace std::chrono_literals;
  dsg->emplaceNode(DsgLayers::PLACES, 1, std::make_unique<PlaceNodeAttributes>());
  dsg->emplaceNode(DsgLayers::OBJECTS, 2, std::make_unique<ObjectNodeAttributes>());
  dsg->emplaceNode(
      2,
      "a0"_id,
      std::make_unique<AgentNodeAttributes>(
          10ns, Eigen::Quaterniond::Identity(), Eigen::Vector3d::Zero(), 0),
      'a');
  dsg->emplaceNode(
      2,
      "a1"_id,
      std::make_unique<AgentNodeAttributes>(
          20ns, Eigen::Quaterniond::Identity(), Eigen::Vector3d::Zero(), 0),
      'a');
  dsg->insertEdge(1, 2);
  dsg->insertEdge(1, NodeSymbol('a', 0));
  dsg->insertEdge(1, NodeSymbol('a', 1));

  LcdDetector detector(config, 20);
  std::unordered_set<NodeId> active_places{1};
  detector.updateDescriptorCache(*dsg, active_places);
  EXPECT_EQ(1u, detector.numGraphDescriptors(DsgLayers::PLACES));
  EXPECT_EQ(1u, detector.numGraphDescriptors(DsgLayers::OBJECTS));
  EXPECT_EQ(2u, detector.numAgentDescriptors());

  const auto results = detector.detect(*dsg, NodeSymbol('a', 0));
  EXPECT_EQ(0u, results.size());
}

}  // namespace hydra::lcd
