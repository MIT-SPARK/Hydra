/* -----------------------------------------------------------------------------
 * Copyright 2022 Massachusetts Institute of Technology.
 * all rights reserved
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

#include <algorithm>

#include "hydra/frontend/mesh_object_detector.h"

namespace hydra {

using spark_dsg::DsgLayers;
using spark_dsg::NodeId;
using spark_dsg::ObjectNodeAttributes;

namespace {

struct Detector : public MeshObjectDetector {
  explicit Detector(MeshObjectDetector::Config config = {})
      : MeshObjectDetector(config, {1, 2}), dsg(SharedDsgInfo::Config{}) {}

  void step(const std::map<int, std::vector<Eigen::Vector3f>>& blocks,
            const std::vector<int>& archived = {},
            uint32_t label = 1);

  const ObjectNodeAttributes& attrs(NodeId id) const;

  std::unordered_set<NodeId> getActiveNodes() const;

  SharedDsgInfo dsg;
  uint64_t timestamp = 0;
};

void Detector::step(const std::map<int, std::vector<Eigen::Vector3f>>& blocks,
                    const std::vector<int>& archived,
                    uint32_t label) {
  auto data = std::make_shared<InputData>(nullptr);
  ++timestamp;
  data->timestamp_ns = timestamp;
  ActiveWindowOutput msg(data);
  auto map = std::make_shared<VolumetricMap>(VolumetricMap::Config{});
  for (const auto& [index, points] : blocks) {
    auto& block = map->getMeshLayer().allocateBlock(BlockIndex(index, 0, 0), true);
    block.resizeVertices(points.size());
    for (size_t i = 0; i < points.size(); ++i) {
      block.setPos(i, points[i]);
      block.setLabel(i, label);
    }
  }

  msg.setMap(map);
  for (const auto index : archived) {
    msg.archived.emplace_back(index, 0, 0);
  }

  FrontendOutput output(timestamp, timestamp);
  call(msg, dsg, output, nullptr);
}

const ObjectNodeAttributes& Detector::attrs(NodeId id) const {
  return dsg.graph->getNode(id).attributes<ObjectNodeAttributes>();
}

std::unordered_set<NodeId> Detector::getActiveNodes() const {
  std::unordered_set<NodeId> result;
  for (const auto& [id, object] : objects_) {
    if (object.published) {
      result.insert(id);
    }
  }

  return result;
}

MeshObjectDetector::Config config(size_t minimum = 1, double tolerance = 0.6) {
  MeshObjectDetector::Config result;
  result.min_cluster_size = minimum;
  result.cluster_tolerance = tolerance;
  return result;
}

std::vector<Eigen::Vector3f> cube(float side) {
  std::vector<Eigen::Vector3f> result;
  for (int x = 0; x < 2; ++x) {
    for (int y = 0; y < 2; ++y) {
      for (int z = 0; z < 2; ++z) {
        result.emplace_back(x * side, y * side, z * side);
      }
    }
  }

  return result;
}

}  // namespace

TEST(MeshObjectDetector, JoinsBeforeSizeFiltering) {
  Detector detector(config(2));
  detector.step({{0, {{0, 0, 0}}}, {1, {{0.5, 0, 0}}}, {2, {{1, 0, 0}}}});
  const auto ids = detector.getActiveNodes();
  ASSERT_EQ(ids.size(), 1u);
  const auto id = *ids.begin();
  EXPECT_NEAR(detector.attrs(id).position.x(), 0.5, 1e-6);
  EXPECT_TRUE(detector.attrs(id).mesh_connections.empty());
  EXPECT_FALSE(detector.dsg.graph->hasMesh());
  detector.step({{1, {}}});
  EXPECT_TRUE(detector.getActiveNodes().empty());
  EXPECT_EQ(detector.dsg.graph->numNodes(), 0u);
}

TEST(MeshObjectDetector, BridgeSplitRetainsStrongestIdentity) {
  Detector split(config());
  split.step({{0, {{0, 0, 0}, {0.1, 0, 0}}}, {1, {{0.5, 0, 0}}}, {2, {{1, 0, 0}}}});
  ASSERT_EQ(split.getActiveNodes().size(), 1u);
  const auto old = *split.getActiveNodes().begin();
  split.step({{1, {}}});
  ASSERT_EQ(split.getActiveNodes().size(), 2u);
  EXPECT_NEAR(split.attrs(old).position.x(), 0.05, 1e-6);
}

TEST(MeshObjectDetector, BreaksSupportTiesDeterministically) {
  Detector detector(config());
  detector.step({{0, {{0, 0, 0}, {1, 0, 0}}}, {1, {{0.5, 0, 0}}}});
  const auto ids = detector.getActiveNodes();
  ASSERT_EQ(ids.size(), 1u);
  const auto id = *ids.begin();
  detector.step({{1, {}}});
  ASSERT_EQ(detector.getActiveNodes().size(), 2u);
  EXPECT_TRUE(detector.getActiveNodes().count(id));
  EXPECT_NEAR(detector.attrs(id).position.x(), 1.0, 1e-6);
}

TEST(MeshObjectDetector, FinalizesArchivedGeometry) {
  Detector detector(config());
  detector.step({{0, {{0, 0, 0}}}, {1, {{0.5, 0, 0}}}});
  const auto id = *detector.getActiveNodes().begin();
  detector.step({}, {0});
  ASSERT_EQ(detector.getActiveNodes().size(), 1u);
  EXPECT_NEAR(detector.attrs(id).position.x(), 0.25, 1e-6);
  const auto& node = detector.dsg.graph->getNode(id);
  node.attributes<ObjectNodeAttributes>().semantic_feature = Eigen::VectorXf::Ones(2);
  detector.step({}, {1});
  EXPECT_TRUE(detector.getActiveNodes().empty());
  EXPECT_FALSE(detector.attrs(id).is_active);
  EXPECT_NEAR(detector.attrs(id).position.x(), 0.25, 1e-6);
  ASSERT_EQ(detector.attrs(id).mesh.numVertices(), 2u);
  EXPECT_EQ(detector.attrs(id).mesh.numFaces(), 0u);
  EXPECT_EQ(detector.attrs(id).semantic_feature.size(), 2);
  EXPECT_TRUE(detector.attrs(id).semantic_feature.isOnes());
}

TEST(MeshObjectDetector, ArchivesFinalObservation) {
  Detector detector(config(2));
  detector.step({{0, {{0, 0, 0}, {0.5, 0, 0}}}}, {0});
  EXPECT_TRUE(detector.getActiveNodes().empty());
  const auto& nodes = detector.dsg.graph->getLayer(DsgLayers::OBJECTS).nodes();
  ASSERT_EQ(nodes.size(), 1u);
  const auto& attrs = (*nodes.begin()).attributes<ObjectNodeAttributes>();
  EXPECT_FALSE(attrs.is_active);
  EXPECT_EQ(attrs.mesh.numVertices(), 2u);
  EXPECT_NEAR(attrs.position.x(), 0.25, 1e-6);
}

TEST(MeshObjectDetector, SplitsOnBridgeArchival) {
  Detector detector(config());
  detector.step({{0, {{0, 0, 0}, {0.1, 0, 0}}}, {1, {{0.5, 0, 0}}}, {2, {{1, 0, 0}}}});
  const auto ids = detector.getActiveNodes();
  ASSERT_EQ(ids.size(), 1u);
  const auto old = *ids.begin();
  detector.step({}, {1});
  ASSERT_EQ(detector.getActiveNodes().size(), 2u);
  EXPECT_EQ(detector.attrs(old).mesh.numVertices(), 3u);
  EXPECT_NEAR(detector.attrs(old).position.x(), 0.2, 1e-6);
}

TEST(MeshObjectDetector, DeduplicatesArchivedSupport) {
  Detector detector(config());
  detector.step({{0, {{0, 0, 0}, {0.5, 0, 0}}}, {1, {{0.5, 0, 0}, {0.75, 0, 0}}}});
  const auto ids = detector.getActiveNodes();
  ASSERT_EQ(ids.size(), 1u);
  const auto id = *ids.begin();
  detector.step({}, {0});
  EXPECT_EQ(detector.attrs(id).mesh.numVertices(), 3u);
  EXPECT_NEAR(detector.attrs(id).position.x(), 5.0 / 12.0, 1e-6);
  detector.step({}, {1});
  EXPECT_EQ(detector.attrs(id).mesh.numVertices(), 3u);
  EXPECT_NEAR(detector.attrs(id).position.x(), 5.0 / 12.0, 1e-6);
}

TEST(MeshObjectDetector, ReplacesAndRelabelsSupport) {
  Detector detector(config());
  detector.step({{0, {{0, 0, 0}, {0.2, 0, 0}}}});
  const auto id = *detector.getActiveNodes().begin();
  detector.step({{0, {{0.1, 0, 0}, {0.3, 0, 0}}}});
  EXPECT_TRUE(detector.getActiveNodes().count(id));
  EXPECT_NEAR(detector.attrs(id).position.x(), 0.2, 1e-6);
  detector.step({{0, {{0.1, 0, 0}, {0.3, 0, 0}}}}, {}, 2);
  EXPECT_FALSE(detector.dsg.graph->hasNode(id));
  ASSERT_EQ(detector.getActiveNodes().size(), 1u);
  EXPECT_EQ(detector.attrs(*detector.getActiveNodes().begin()).semantic_label, 2u);
}

TEST(MeshObjectDetector, RejectsSeparatedReplacement) {
  Detector detector(config());
  detector.step({{0, {{0, 0, 0}}}});
  const auto id = *detector.getActiveNodes().begin();
  detector.step({{0, {{0.0000005f, 0, 0}}}});
  ASSERT_EQ(detector.getActiveNodes().size(), 1u);
  EXPECT_FALSE(detector.dsg.graph->hasNode(id));
}

TEST(MeshObjectDetector, RejectsTouchingReplacement) {
  Detector detector(config(1, 1.1));
  detector.step({{0, {{0, 0, 0}, {1, 0, 0}}}});
  const auto id = *detector.getActiveNodes().begin();
  detector.step({{0, {{1, 0, 0}, {2, 0, 0}}}});
  ASSERT_EQ(detector.getActiveNodes().size(), 1u);
  EXPECT_FALSE(detector.dsg.graph->hasNode(id));
}

TEST(MeshObjectDetector, RetainsCoincidentPointIdentity) {
  Detector detector(config());
  detector.step({{0, {{0, 0, 0}}}});
  const auto id = *detector.getActiveNodes().begin();
  detector.step({{0, {{0, 0, 0}}}});
  ASSERT_EQ(detector.getActiveNodes().size(), 1u);
  EXPECT_TRUE(detector.getActiveNodes().count(id));
}

TEST(MeshObjectDetector, StoresBoxRelativeGeometry) {
  Detector detector(config());
  const std::vector<Eigen::Vector3f> points{
      {10, 20, 30}, {10.5, 20, 30}, {10, 20.5, 30}, {10, 20, 30.5}};
  detector.step({{0, points}});
  const auto ids = detector.getActiveNodes();
  ASSERT_EQ(ids.size(), 1u);
  const auto& attrs = detector.attrs(*ids.begin());
  ASSERT_EQ(attrs.mesh.numVertices(), points.size());
  EXPECT_EQ(attrs.mesh.numFaces(), 0u);
  EXPECT_TRUE(attrs.mesh_connections.empty());
  EXPECT_TRUE(attrs.position.isApprox(Eigen::Vector3d(10.125, 20.125, 30.125)));
  for (const auto& expected : points) {
    bool found = false;
    for (const auto& local : attrs.mesh.points) {
      found = found || attrs.bounding_box.pointToWorldFrame(local).isApprox(expected);
    }

    EXPECT_TRUE(found);
  }
}

TEST(MeshObjectDetector, SamplesGeometryPreservingSupport) {
  auto settings = config(4);
  settings.geometry_sampling = {1.0};
  Detector detector(settings);
  detector.step(
      {{0, {{0.1, 0.1, 0.1}, {0.3, 0.1, 0.1}, {0.1, 0.3, 0.1}, {0.1, 0.1, 0.3}}}});
  const auto ids = detector.getActiveNodes();
  ASSERT_EQ(ids.size(), 1u);
  const auto id = *ids.begin();
  EXPECT_EQ(detector.attrs(id).mesh.numVertices(), 1u);
  EXPECT_TRUE(
      detector.attrs(id).position.isApprox(Eigen::Vector3d::Constant(0.15), 1e-6));
  EXPECT_TRUE(detector.attrs(id).bounding_box.dimensions.isApprox(
      Eigen::Vector3f::Constant(0.2)));
  detector.step({}, {0});
  EXPECT_FALSE(detector.attrs(id).is_active);
  EXPECT_EQ(detector.attrs(id).mesh.numVertices(), 1u);
  EXPECT_TRUE(
      detector.attrs(id).position.isApprox(Eigen::Vector3d::Constant(0.15), 1e-6));
}

TEST(MeshObjectDetector, FiltersVolumeUntilSplit) {
  for (const double limit : {0.99, 1.0, 1.01}) {
    auto settings = config(1, 2.1);
    settings.max_object_volume = limit;
    Detector detector(settings);
    detector.step({{0, cube(1)}});
    EXPECT_EQ(detector.getActiveNodes().size(), limit < 1 ? 0u : 1u);
    detector.step({{0, cube(0.5)}});
    ASSERT_EQ(detector.getActiveNodes().size(), 1u);
    EXPECT_NEAR(
        detector.attrs(*detector.getActiveNodes().begin()).bounding_box.volume(),
        0.125,
        1e-6);
    detector.step({{0, cube(2)}});
    EXPECT_TRUE(detector.getActiveNodes().empty());
    EXPECT_EQ(detector.dsg.graph->numNodes(), 0u);
  }
}

TEST(MeshObjectDetector, AcceptsDenseCompactObjects) {
  Detector detector(config(40, 0.0011));
  std::vector<Eigen::Vector3f> points;
  for (int x = 0; x < 47; ++x) {
    for (int y = 0; y < 47; ++y) {
      for (int z = 0; z < 47; ++z) {
        points.emplace_back(0.001f * x, 0.001f * y, 0.001f * z);
      }
    }
  }

  ASSERT_GT(points.size(), 100000u);
  detector.step({{0, points}});
  ASSERT_EQ(detector.getActiveNodes().size(), 1u);
  EXPECT_NEAR(
      detector.attrs(*detector.getActiveNodes().begin()).position.x(), 0.023, 1e-6);
}

TEST(MeshObjectDetector, ReclustersChangedBlocksOnly) {
  Detector detector(config());
  for (int index = 0; index < 100; ++index) {
    detector.step({{index, {{2.0f * index, 0, 0}}}});
  }

  detector.step({{0, {{0.1, 0, 0}}}});
  EXPECT_EQ(detector.stats().blocks_reclustered, 1u);
  EXPECT_EQ(detector.stats().connections_visited, 0u);
  ASSERT_EQ(detector.getActiveNodes().size(), 100u);
  detector.step({});
  EXPECT_EQ(detector.stats().blocks_reclustered, 0u);
}

TEST(MeshObjectDetector, SplitsOnlyBridgedObjects) {
  Detector detector(config(1, 0.26));
  const auto has_position = [&](const Eigen::Vector3d& expected) {
    const auto ids = detector.getActiveNodes();
    return std::any_of(ids.begin(), ids.end(), [&](const auto id) {
      return detector.attrs(id).position.isApprox(expected, 1e-6);
    });
  };

  detector.step({{0, {{0, 0, 0}, {0.2, 0, 0}, {0, 2, 0}}},
                 {1, {{0.4, 0, 0}, {0.6, 0, 0}}},
                 {2, {{0.8, 0, 0}, {1, 0, 0}}}});
  ASSERT_EQ(detector.getActiveNodes().size(), 2u);
  EXPECT_TRUE(has_position({0.5, 0, 0}));
  EXPECT_TRUE(has_position({0, 2, 0}));

  detector.step({{1, {}}});
  ASSERT_EQ(detector.getActiveNodes().size(), 3u);
  EXPECT_TRUE(has_position({0.1, 0, 0}));
  EXPECT_TRUE(has_position({0.9, 0, 0}));
  EXPECT_TRUE(has_position({0, 2, 0}));
}

TEST(MeshObjectDetector, AssociatesByStrongestOverlap) {
  Detector detector(config(1, 0.15));
  std::vector<Eigen::Vector3f> outer;
  for (int i = 0; i < 14; ++i) {
    const auto x = 0.1f + 0.1f * i;
    outer.insert(outer.end(),
                 {{x, 0.1, 0.1}, {x, 1.5, 0.1}, {0.1, x, 0.1}, {1.5, x, 0.1}});
  }

  std::vector<Eigen::Vector3f> inner;
  for (int i = 0; i < 5; ++i) {
    const auto x = 0.6f + 0.1f * i;
    inner.insert(inner.end(),
                 {{x, 0.6, 0.1}, {x, 1.0, 0.1}, {0.6, x, 0.1}, {1.0, x, 0.1}});
  }

  auto initial = outer;
  initial.insert(initial.end(), inner.begin(), inner.end());
  detector.step({{0, initial}});
  const auto ids = detector.getActiveNodes();
  ASSERT_EQ(ids.size(), 2u);
  std::map<NodeId, float> widths;
  for (const auto id : ids) {
    widths.emplace(id, detector.attrs(id).bounding_box.dimensions.x());
  }

  auto reordered = inner;
  reordered.insert(reordered.end(), outer.begin(), outer.end());
  detector.step({{0, reordered}});
  EXPECT_EQ(detector.getActiveNodes(), ids);
  for (const auto& [id, width] : widths) {
    EXPECT_NEAR(detector.attrs(id).bounding_box.dimensions.x(), width, 1e-6);
  }
}

TEST(MeshObjectDetector, MatchesToleranceAcrossBlocks) {
  const std::vector<Eigen::Vector3f> points{{1.6, 0, 0}, {1.6, 0.3, 0}};
  Detector local(config(1, 0.3));
  local.step({{0, points}});
  ASSERT_EQ(local.getActiveNodes().size(), 1u);

  Detector across(config(1, 0.3));
  across.step({{0, {points[0]}}, {1, {points[1]}}});
  ASSERT_EQ(across.getActiveNodes().size(), 1u);
  const auto local_id = *local.getActiveNodes().begin();
  const auto across_id = *across.getActiveNodes().begin();
  EXPECT_TRUE(
      local.attrs(local_id).position.isApprox(across.attrs(across_id).position));
}

}  // namespace hydra
