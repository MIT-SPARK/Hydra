#include "hydra/places/multi_surface_traversability_estimator.h"

#include <config_utilities/config.h>
#include <config_utilities/validation.h>

#include <algorithm>
#include <cmath>

namespace hydra::places {
namespace {

const auto registration =
    config::RegistrationWithConfig<TraversabilityEstimator,
                                   MultiSurfaceTraversabilityEstimator,
                                   MultiSurfaceTraversabilityEstimator::Config,
                                   RobotConfig>("MultiSurfaceTraversabilityEstimator");

VoxelKey surfaceKey(const TsdfLayer& layer, const Point& point) {
  const auto vps = static_cast<int>(layer.voxels_per_side);
  const VoxelIndex global = (point / layer.voxel_size).array().floor().cast<int>();
  const BlockIndex block = (global.cast<float>() / vps).array().floor().cast<int>();
  return {block, global - block * vps};
}

}  // namespace

void declare_config(MultiSurfaceTraversabilityEstimator::Config& config) {
  using namespace config;
  name("MultiSurfaceTraversabilityEstimator::Config");
  base<TraversabilityEstimator::Config>(config);
  field(config.min_weight, "min_weight");
  field(config.clearance_m, "clearance_m", "m");
  field(config.clearance_start_m, "clearance_start_m", "m");
  field(config.clearance_radius_m, "clearance_radius_m", "m");
  field(config.min_clearance_fraction, "min_clearance_fraction");
  check(config.min_weight, GT, 0.0f, "min_weight");
  check(config.clearance_start_m, GE, 0.0f, "clearance_start_m");
  check(config.clearance_m, GT, config.clearance_start_m, "clearance_m");
  check(config.clearance_radius_m, GE, 0.0f, "clearance_radius_m");
  check(config.min_clearance_fraction, GT, 0.0f, "min_clearance_fraction");
  check(config.min_clearance_fraction, LE, 1.0f, "min_clearance_fraction");
}

MultiSurfaceTraversabilityEstimator::MultiSurfaceTraversabilityEstimator(
    const Config& config, const RobotConfig&)
    : TraversabilityEstimator(config), config(config::checkValid(config)) {}

void MultiSurfaceTraversabilityEstimator::updateTraversability(
    const ActiveWindowOutput& msg, TraversabilityLayer& layer) {
  layer.multi_surface = true;
  updateTsdf(msg);
  refreshSurfaces(layer);
  extractSurfaces(layer);
}

void MultiSurfaceTraversabilityEstimator::updateTsdf(const ActiveWindowOutput& msg) {
  if (!tsdf_) {
    tsdf_ = std::make_unique<TsdfLayer>(msg.map().config.voxel_size,
                                        msg.map().config.voxels_per_side);
    const auto radius =
        static_cast<int>(std::ceil(config.clearance_radius_m / tsdf_->voxel_size));
    for (int x = -radius; x <= radius; ++x) {
      for (int y = -radius; y <= radius; ++y) {
        const Point offset(x * tsdf_->voxel_size, y * tsdf_->voxel_size, 0);
        if (offset.norm() <= config.clearance_radius_m + 1.0e-6f) {
          clearance_offsets_.push_back(offset);
        }
      }
    }
  }

  tsdf_->removeBlocks(msg.archived);
  for (const auto& block : msg.map().getTsdfLayer()) {
    tsdf_->allocateBlock(block.index) = block;
  }
}

std::optional<bool> MultiSurfaceTraversabilityEstimator::checkClearance(
    const Point& surface) const {
  size_t observed = 0;
  size_t samples = 0;
  const auto start = std::max(2.0f * tsdf_->voxel_size, config.clearance_start_m);
  for (float dz = start; dz <= config.clearance_m; dz += tsdf_->voxel_size) {
    for (const auto& offset : clearance_offsets_) {
      ++samples;
      const Point point = surface + offset + Point(0, 0, dz);
      const auto voxel = tsdf_->getVoxelPtr(surfaceKey(*tsdf_, point));
      if (!voxel || voxel->weight < config.min_weight) {
        continue;
      }

      if (voxel->distance <= 0.0f) {
        return false;
      }

      ++observed;
    }
  }

  if (!samples || observed < config.min_clearance_fraction * samples) {
    return std::nullopt;
  }

  return true;
}

void MultiSurfaceTraversabilityEstimator::refreshSurfaces(
    TraversabilityLayer& layer) const {
  for (auto& block : layer) {
    block.updated = false;
    for (size_t i = 0; i < block.voxels.size(); ++i) {
      auto& surface = block.voxels[i];
      surface.is_active = false;
      if (!surface.height) {
        continue;
      }

      const auto index = block.globalFromLocalIndex(block.indexFromLinear(i));
      const Point point((index.x() + 0.5f) * layer.voxel_size,
                        (index.y() + 0.5f) * layer.voxel_size,
                        *surface.height);
      const auto voxel = tsdf_->getVoxelPtr(surfaceKey(*tsdf_, point));
      const auto clearance = checkClearance(point);
      const auto changed = voxel && voxel->weight >= config.min_weight &&
                           std::abs(voxel->distance) > 2.0f * layer.voxel_size;
      if (changed) {
        surface.resetGeometry();
        block.updated = true;
      } else if (clearance && !*clearance) {
        surface.traversability = 0.0f;
        surface.confidence = 1.0f;
        block.updated = true;
      }
    }
  }
}

void MultiSurfaceTraversabilityEstimator::extractSurfaces(
    TraversabilityLayer& layer) const {
  for (const auto& block : *tsdf_) {
    for (size_t i = 0; i < block.numVoxels(); ++i) {
      const auto& below = block.getVoxel(i);
      if (below.weight < config.min_weight || below.distance > 0.0f) {
        continue;
      }

      const Point position = block.getVoxelPosition(i);
      const Point above_position = position + Point(0, 0, tsdf_->voxel_size);
      const auto above = tsdf_->getVoxelPtr(surfaceKey(*tsdf_, above_position));
      if (!above || above->weight < config.min_weight || above->distance <= 0.0f) {
        continue;
      }

      const auto fraction = -below.distance / (above->distance - below.distance);
      const Point point = position + Point(0, 0, fraction * tsdf_->voxel_size);
      const auto clearance = checkClearance(point);
      if (!clearance) {
        continue;
      }

      const auto index = block.getGlobalVoxelIndex(i);
      for (int dz : {-1, 1}) {
        const VoxelIndex other = index + VoxelIndex(0, 0, dz);
        const auto previous = layer.voxel(other);
        if (previous && previous->height &&
            std::abs(*previous->height - point.z()) < layer.voxel_size) {
          previous->resetGeometry();
          layer.getBlock(layer.blockIndexFromGlobal(other)).updated = true;
        }
      }

      auto& surface_block =
          layer.allocateBlock(layer.blockIndexFromGlobal(index), layer.voxels_per_side);
      auto& surface = surface_block.voxel(layer.voxelIndexFromGlobal(index));
      surface.height = point.z();
      surface.traversability = *clearance ? 1.0f : 0.0f;
      surface.confidence = 1.0f;
      surface.is_active = true;
      surface_block.updated = true;
    }
  }
}

}  // namespace hydra::places
