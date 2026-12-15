#include <gtest/gtest.h>

#include <cmath>

#include "hydra/frontend/traversability_place_extractor.h"
#include "hydra/places/multi_surface_traversability_estimator.h"
#include "hydra/places/region_growing_traversability_clustering.h"

namespace hydra::places {
namespace {

std::shared_ptr<VolumetricMap> stackedFloors(float voxel_size = 0.1f) {
  VolumetricMap::Config config;
  config.voxel_size = voxel_size;
  config.voxels_per_side = 16;
  auto map = std::make_shared<VolumetricMap>(config);
  auto& layer = map->getTsdfLayer();
  for (int bx = -1; bx <= 0; ++bx) {
    for (int bz = 0; bz <= 2; ++bz) {
      auto& block = layer.allocateBlock(BlockIndex(bx, 0, bz));
      for (size_t i = 0; i < block.numVoxels(); ++i) {
        const auto point = block.getVoxelPosition(i);
        auto& voxel = block.getVoxel(i);
        voxel.weight = 1.0f;
        voxel.distance = point.z() - (point.z() < 2.0f ? 0.15f : 2.15f);
      }
    }
  }

  return map;
}

}  // namespace

TEST(MultiSurfacePlaces, StepClearanceUsesPhysicalHeight) {
  for (const auto voxel_size : {0.1f, 0.05f}) {
    auto map = stackedFloors(voxel_size);
    for (auto& block : map->getTsdfLayer()) {
      for (size_t i = 0; i < block.numVoxels(); ++i) {
        const auto point = block.getVoxelPosition(i);
        const auto height = point.x() < 0.2f ? 0.15f : 0.33f;
        block.getVoxel(i).distance = point.z() - height;
      }
    }

    ActiveWindowOutput msg(std::make_shared<InputData>(nullptr));
    msg.setMap(map);
    MultiSurfaceTraversabilityEstimator::Config config;
    config.clearance_radius_m = 0.1f;
    MultiSurfaceTraversabilityEstimator estimator(config, RobotConfig());
    TraversabilityLayer layer(voxel_size, 16);
    estimator.updateTraversability(msg, layer);
    const auto x = static_cast<int>(std::round(0.2f / voxel_size)) - 1;
    const auto y = static_cast<int>(std::round(0.5f / voxel_size));
    std::optional<float> traversability;
    for (int z = 0; z < 5; ++z) {
      const auto voxel = layer.voxel(VoxelIndex(x, y, z));
      if (voxel && voxel->height) {
        traversability = voxel->traversability;
      }
    }

    EXPECT_EQ(traversability, 1.0f) << "voxel size: " << voxel_size;
  }
}

TEST(MultiSurfacePlaces, ClearanceRadiusRejectsSupportBesideAnObstacle) {
  auto map = stackedFloors();
  for (auto& block : map->getTsdfLayer()) {
    for (size_t i = 0; i < block.numVoxels(); ++i) {
      const auto point = block.getVoxelPosition(i);
      if (point.x() > 0.2f && point.x() < 0.3f && point.z() > 0.3f &&
          point.z() < 1.5f) {
        block.getVoxel(i).distance = -0.05f;
      }
    }
  }

  ActiveWindowOutput msg(std::make_shared<InputData>(nullptr));
  msg.setMap(map);
  const auto traversability = [&msg](float radius) -> std::optional<float> {
    MultiSurfaceTraversabilityEstimator::Config config;
    config.clearance_radius_m = radius;
    MultiSurfaceTraversabilityEstimator estimator(config, RobotConfig());
    TraversabilityLayer layer(0.1f, 16);
    estimator.updateTraversability(msg, layer);
    for (int z = 0; z < 3; ++z) {
      const auto voxel = layer.voxel(VoxelIndex(1, 5, z));
      if (voxel && voxel->height) {
        return voxel->traversability;
      }
    }

    return std::nullopt;
  };
  EXPECT_EQ(traversability(0.0f), 1.0f);
  EXPECT_EQ(traversability(0.1f), 0.0f);
}

TEST(MultiSurfacePlaces, StackedFloorsRemainDisconnectedAndSurviveArchival) {
  TraversabilityPlaceExtractor::Config config;
  config.layer = spark_dsg::DsgLayers::PLACES;
  config.estimator = MultiSurfaceTraversabilityEstimator::Config();
  RegionGrowingTraversabilityClustering::Config clustering;
  clustering.max_radius = 0.8f;
  clustering.support_height_below_body_m = 1.5f;
  config.clustering = clustering;
  auto context = std::make_shared<RunContext>(RunContext::Config());
  TraversabilityPlaceExtractor extractor(config, context);
  SharedDsgInfo dsg({});
  FrontendOutput output(0, {});
  auto input = std::make_shared<InputData>(nullptr);
  input->world_T_body = Eigen::Isometry3d::Identity();
  input->world_T_body.translation() = Eigen::Vector3d(0.5, 0.5, 1.65);
  ActiveWindowOutput msg(input);
  msg.timestamp_ns = 1000000000;
  msg.setMap(stackedFloors());
  extractor.call(msg, dsg, output, nullptr);

  for (const auto& node : dsg.graph->getLayer(spark_dsg::DsgLayers::PLACES).nodes()) {
    EXPECT_LT(node.attributes().position.z(), 1.0);
  }

  input->world_T_body.translation().z() = 3.65;
  msg.timestamp_ns += 200000000;
  extractor.call(msg, dsg, output, nullptr);

  const auto& places = dsg.graph->getLayer(spark_dsg::DsgLayers::PLACES);
  ASSERT_GT(places.numNodes(), 2u);
  std::set<spark_dsg::NodeId> lower;
  size_t upper = 0;
  for (const auto& node : places.nodes()) {
    if (node.attributes().position.z() < 1.0) {
      lower.insert(node.id);
    } else {
      ++upper;
    }
  }

  ASSERT_FALSE(lower.empty());
  ASSERT_GT(upper, 0u);
  for (const auto& edge : places.edges()) {
    EXPECT_EQ(lower.count(edge.source), lower.count(edge.target));
  }

  const auto count = places.numNodes();
  auto empty = std::make_shared<VolumetricMap>(msg.map().config);
  msg.archived = msg.map().getTsdfLayer().allocatedBlockIndices();
  msg.setMap(empty);
  msg.timestamp_ns += 200000000;
  extractor.call(msg, dsg, output, nullptr);
  EXPECT_EQ(places.numNodes(), count);
  for (const auto id : lower) {
    EXPECT_TRUE(dsg.graph->hasNode(id));
    EXPECT_FALSE(dsg.graph->getNode(id).attributes().is_active);
  }

  msg.archived.clear();
  auto partial = stackedFloors();
  for (auto& block : partial->getTsdfLayer()) {
    for (size_t i = 0; i < block.numVoxels(); ++i) {
      block.getVoxel(i).weight = 0.0f;
    }
  }

  msg.setMap(partial);
  msg.timestamp_ns += 200000000;
  extractor.call(msg, dsg, output, nullptr);
  EXPECT_EQ(places.numNodes(), count);
  for (const auto id : lower) {
    EXPECT_TRUE(dsg.graph->hasNode(id));
  }

  msg.setMap(stackedFloors());
  msg.timestamp_ns += 200000000;
  extractor.call(msg, dsg, output, nullptr);
  for (const auto id : lower) {
    EXPECT_TRUE(dsg.graph->hasNode(id));
    EXPECT_TRUE(dsg.graph->getNode(id).attributes().is_active);
  }
}

TEST(MultiSurfacePlaces, RampConnectsHeightBands) {
  auto map = stackedFloors();
  for (auto& block : map->getTsdfLayer()) {
    for (size_t i = 0; i < block.numVoxels(); ++i) {
      const auto point = block.getVoxelPosition(i);
      block.getVoxel(i).distance = point.z() - 0.15f - 0.3f * point.x();
    }
  }

  TraversabilityPlaceExtractor::Config config;
  config.layer = spark_dsg::DsgLayers::PLACES;
  config.estimator = MultiSurfaceTraversabilityEstimator::Config();
  RegionGrowingTraversabilityClustering::Config clustering;
  clustering.max_radius = 0.4f;
  clustering.support_height_below_body_m = 1.5f;
  config.clustering = clustering;
  auto context = std::make_shared<RunContext>(RunContext::Config());
  TraversabilityPlaceExtractor extractor(config, context);
  SharedDsgInfo dsg({});
  FrontendOutput output(0, 0);
  auto input = std::make_shared<InputData>(nullptr);
  input->world_T_body = Eigen::Isometry3d::Identity();
  input->world_T_body.translation() = Eigen::Vector3d(0.5, 0.5, 1.8);
  ActiveWindowOutput msg(input);
  msg.timestamp_ns = 1000000000;
  msg.setMap(map);
  extractor.call(msg, dsg, output, nullptr);

  const auto& places = dsg.graph->getLayer(spark_dsg::DsgLayers::PLACES);
  ASSERT_GT(places.numNodes(), 4u);
  auto min_height = std::numeric_limits<double>::max();
  auto max_height = std::numeric_limits<double>::lowest();
  std::set<spark_dsg::NodeId> reached;
  std::vector<spark_dsg::NodeId> pending{(*places.nodes().begin()).id};
  while (!pending.empty()) {
    const auto id = pending.back();
    pending.pop_back();
    if (!reached.insert(id).second) {
      continue;
    }

    const auto& node = dsg.graph->getNode(id);
    min_height = std::min(min_height, node.attributes().position.z());
    max_height = std::max(max_height, node.attributes().position.z());
    pending.insert(pending.end(), node.siblings().begin(), node.siblings().end());
  }

  EXPECT_EQ(reached.size(), places.numNodes());
  EXPECT_GT(max_height - min_height, 0.2);
}

}  // namespace hydra::places
