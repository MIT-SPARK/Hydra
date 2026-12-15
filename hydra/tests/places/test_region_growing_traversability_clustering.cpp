#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <limits>
#include <vector>

#include "hydra/places/region_growing_traversability_clustering.h"

namespace hydra::places {

using VoxelSet = RegionGrowingTraversabilityClustering::VoxelSet;
using Clustering = RegionGrowingTraversabilityClustering;

namespace {

VoxelSet makeSet(const std::vector<std::array<int, 2>>& pts) {
  VoxelSet s;
  for (const auto& p : pts) {
    s.insert(VoxelIndex(p[0], p[1], 0));
  }

  return s;
}

}  // namespace

TEST(RegionGrowingTraversabilityClustering, DiagonalGapBlockedBy4Connectivity) {
  const auto candidates = makeSet({{0, 0}, {1, 1}});

  // 8-connected means single cluster
  const auto c8 = Clustering::growRegion(candidates, VoxelIndex(0, 0, 0), 8u);
  EXPECT_EQ(c8.size(), 2u);

  // 4-connected means two cluster
  const auto c4 = Clustering::growRegion(candidates, VoxelIndex(0, 0, 0), 4u);
  EXPECT_EQ(c4.size(), 1u);
  EXPECT_TRUE(c4.count(VoxelIndex(0, 0, 0)));
  EXPECT_FALSE(c4.count(VoxelIndex(1, 1, 0)));
}

TEST(RegionGrowingTraversabilityClustering, RevisitsPreviouslyReachableStairs) {
  TraversabilityLayer layer(0.1f, 10);
  layer.multi_surface = true;
  const auto add_column = [&layer](int x, int z) {
    for (int y = 0; y < 3; ++y) {
      const VoxelIndex index(x, y, z);
      auto& block = layer.allocateBlock(layer.blockIndexFromGlobal(index), 10);
      auto& voxel = block.voxel(layer.voxelIndexFromGlobal(index));
      voxel.height = (z + 0.5f) * layer.voxel_size;
      voxel.state = spark_dsg::TraversabilityState::TRAVERSABLE;
      voxel.is_active = true;
    }
  };
  for (int x = 0; x < 3; ++x) {
    add_column(x, 0);
    add_column(x, 30);
  }

  Clustering::Config config;
  config.max_radius = 0.4f;
  config.max_height_variation_m = 0.15f;
  Clustering clustering(config);
  spark_dsg::SceneGraph graph;
  auto input = std::make_shared<InputData>(nullptr);
  input->world_T_body.translation() = Eigen::Vector3d(0.15, 0.15, 0.05);
  ActiveWindowOutput msg(input);
  msg.timestamp_ns = 1000000000;
  clustering.updateGraph(layer, msg, graph, "PLACES");
  ASSERT_GT(graph.getLayer("PLACES").numNodes(), 0u);

  // New stair support becomes available after the robot moves to another floor.
  for (auto& block : layer) {
    for (auto& voxel : block.voxels) {
      voxel.is_active = false;
    }
  }

  for (int x = 0; x < 3; ++x) {
    add_column(x, 30);
  }

  for (int x = 3; x < 9; ++x) {
    add_column(x, 2 * (x - 2));
  }

  input->world_T_body.translation().z() = 3.05;
  msg.timestamp_ns += 1000000000;
  clustering.updateGraph(layer, msg, graph, "PLACES");
  bool reached_stairs = false;
  for (const auto& node : graph.getLayer("PLACES").nodes()) {
    const auto height = node.attributes().position.z();
    reached_stairs |= height > 1.0 && height < 2.0;
  }

  EXPECT_TRUE(reached_stairs);
  for (const auto& edge : graph.getLayer("PLACES").edges()) {
    const auto first = graph.getNode(edge.source).attributes().position.z();
    const auto second = graph.getNode(edge.target).attributes().position.z();
    EXPECT_EQ(first < 2.0, second < 2.0);
  }
}

TEST(RegionGrowingTraversabilityClustering, NarrowSupportHasCompleteFootprint) {
  TraversabilityLayer layer(0.1f, 10);
  layer.multi_surface = true;
  for (int y = 0; y < 10; ++y) {
    const VoxelIndex index(-2, y, 0);
    auto& block = layer.allocateBlock(layer.blockIndexFromGlobal(index), 10);
    auto& voxel = block.voxel(layer.voxelIndexFromGlobal(index));
    voxel.height = 0.05f;
    voxel.state = spark_dsg::TraversabilityState::TRAVERSABLE;
  }

  Clustering::Config config;
  config.num_orientation_bins = 32;
  Clustering clustering(config);
  spark_dsg::SceneGraph graph;
  auto input = std::make_shared<InputData>(nullptr);
  input->world_T_body.translation() = Eigen::Vector3d(-0.15, 0.5, 0.05);
  ActiveWindowOutput msg(input);
  msg.timestamp_ns = 1000000000;
  clustering.updateGraph(layer, msg, graph, "PLACES");
  ASSERT_EQ(graph.getLayer("PLACES").numNodes(), 1u);
  const auto& node = *graph.getLayer("PLACES").nodes().begin();
  const auto& attrs = node.attributes<spark_dsg::TravNodeAttributes>();
  for (size_t i = 0; i < attrs.radii.size(); ++i) {
    const auto angle = 2.0 * std::acos(-1.0) * i / attrs.radii.size();
    const Eigen::Vector2d direction(std::cos(angle), std::sin(angle));
    auto expected = std::numeric_limits<double>::infinity();
    for (int axis = 0; axis < 2; ++axis) {
      if (std::abs(direction[axis]) < 1.0e-10) {
        continue;
      }

      const Eigen::Vector2d lower(-0.2, 0.0);
      const Eigen::Vector2d upper(-0.1, 1.0);
      const auto boundary = direction[axis] > 0 ? upper[axis] : lower[axis];
      expected =
          std::min(expected, (boundary - attrs.position[axis]) / direction[axis]);
    }

    EXPECT_NEAR(attrs.radii[i], expected, 1.0e-6);
  }
}

}  // namespace hydra::places
