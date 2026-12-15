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
#include "hydra/places/region_growing_traversability_clustering.h"

#include <config_utilities/config.h>
#include <config_utilities/factory.h>
#include <config_utilities/types/conversions.h>
#include <config_utilities/validation.h>
#include <hydra/utils/nearest_neighbor_utilities.h>
#include <spark_dsg/edge_attributes.h>
#include <spark_dsg/node_symbol.h>

#include <cmath>
#include <optional>
#include <queue>

#include "hydra/utils/logging.h"
#include "hydra/utils/timing_utilities.h"

namespace hydra::places {
namespace {

double supportBoundaryDistance(
    const RegionGrowingTraversabilityClustering::VoxelSet& projected,
    const Eigen::Vector3d& position,
    const Eigen::Vector2d& direction,
    double voxel_size) {
  Eigen::Vector2i index = (position.head<2>() / voxel_size).array().floor().cast<int>();
  Eigen::Vector2i step;
  Eigen::Vector2d next;
  Eigen::Vector2d delta;
  for (int axis = 0; axis < 2; ++axis) {
    if (std::abs(direction[axis]) < 1.0e-10) {
      step[axis] = 0;
      next[axis] = std::numeric_limits<double>::infinity();
      delta[axis] = std::numeric_limits<double>::infinity();
      continue;
    }

    step[axis] = direction[axis] > 0 ? 1 : -1;
    const auto boundary = (index[axis] + (step[axis] > 0 ? 1 : 0)) * voxel_size;
    next[axis] = (boundary - position[axis]) / direction[axis];
    delta[axis] = voxel_size / std::abs(direction[axis]);
  }

  auto distance = 0.0;
  while (projected.count(VoxelIndex(index.x(), index.y(), 0))) {
    distance = next.minCoeff();
    for (int axis = 0; axis < 2; ++axis) {
      if (next[axis] <= distance + 1.0e-10) {
        index[axis] += step[axis];
        next[axis] += delta[axis];
      }
    }
  }

  return distance;
}

static const auto registration =
    config::RegistrationWithConfig<TraversabilityClustering,
                                   RegionGrowingTraversabilityClustering,
                                   RegionGrowingTraversabilityClustering::Config>(
        "RegionGrowingTraversabilityClustering");

}  // namespace

using spark_dsg::NodeId;
using spark_dsg::SceneGraph;
using spark_dsg::TravNodeAttributes;

using Timer = hydra::timing::ScopedTimer;
using State = spark_dsg::TraversabilityState;
using VoxelSet = RegionGrowingTraversabilityClustering::VoxelSet;
using VoxelMap = RegionGrowingTraversabilityClustering::VoxelMap;

void declare_config(RegionGrowingTraversabilityClustering::Config& config) {
  using namespace config;
  name("RegionGrowingTraversabilityClustering::Config");
  field<CharConversion>(config.node_prefix, "node_prefix");
  field(config.max_radius, "max_radius", "m");
  field(config.num_orientation_bins, "num_orientation_bins");
  field(config.use_diagonal_connectivity, "use_diagonal_connectivity");
  field(config.max_step_m, "max_step_m", "m");
  field(config.max_slope, "max_slope");
  field(config.max_height_variation_m, "max_height_variation_m", "m");
  field(config.support_height_below_body_m, "support_height_below_body_m", "m");
  field(config.max_seed_distance_m, "max_seed_distance_m", "m");
  field(config.max_seed_height_difference_m, "max_seed_height_difference_m", "m");
  check(config.max_radius, GT, 0.0f, "max_radius");
  check(config.num_orientation_bins, GE, 3, "num_orientation_bins");
  check(config.max_step_m, GE, 0.0f, "max_step_m");
  check(config.max_slope, GT, 0.0f, "max_slope");
  check(config.max_height_variation_m, GT, 0.0f, "max_height_variation_m");
  check(config.support_height_below_body_m, GE, 0.0f, "support_height_below_body_m");
  check(config.max_seed_distance_m, GT, 0.0f, "max_seed_distance_m");
  check(config.max_seed_height_difference_m, GT, 0.0f, "max_seed_height_difference_m");
}

RegionGrowingTraversabilityClustering::RegionGrowingTraversabilityClustering(
    const Config& config)
    : config(config::checkValid(config)) {}

void RegionGrowingTraversabilityClustering::updateGraph(
    const TraversabilityLayer& layer,
    const ActiveWindowOutput& msg,
    SceneGraph& graph,
    const std::string& layer_name) {
  // Compute all updated places and store them in the place_infos.
  if (!graph.hasLayer(layer_name)) {
    HYDRA_LOG(WARNING, "Layer '{}' does not exist in the DSG.", layer_name);
    return;
  }

  // Cache params for this pass.
  current_time_ns_ = msg.timestamp_ns;
  max_region_size_ = std::round(config.max_radius / layer.voxel_size);
  max_height_voxels_ = config.max_height_variation_m / layer.voxel_size;

  // Initialize regions and voxels for this pass.
  auto all_voxels = initializeVoxels(layer, msg.world_T_body().translation());
  if (all_voxels.empty() && !layer.multi_surface) {
    return;
  }

  // Run voxel clustering.
  auto assignment = initializeRegions(layer, all_voxels);
  for (const auto& [index, id] : assignment) {
    all_voxels.erase(index);
  }

  if (!all_voxels.empty()) {
    growRegions(all_voxels, assignment, layer);
  }

  // Compute neighbors and simplification.
  mergeRegions(assignment, graph, layer);

  // Update the DSG.
  updatePlaceNodesInDsg(graph, layer_name, msg, layer);
  updatePlaceEdgesInDsg(graph);
  visualizeAssignments(layer, assignment);
  pruneRegions(layer);
}

VoxelSet RegionGrowingTraversabilityClustering::initializeVoxels(
    const TraversabilityLayer& layer, const Eigen::Vector3d& start_position) const {
  VoxelSet candidates;
  for (const auto& block : layer) {
    for (size_t i = 0; i < block.voxels.size(); ++i) {
      const auto voxel_index = block.globalFromLocalIndex(block.indexFromLinear(i));
      if (block.voxels[i].state == State::TRAVERSABLE &&
          (!layer.multi_surface || block.voxels[i].height)) {
        candidates.insert(voxel_index);
      }
    }
  }

  const size_t num_neighbors = config.use_diagonal_connectivity ? 8 : 4;
  if (!layer.multi_surface) {
    auto start = start_position.cast<float>().eval();
    start.z() = 0.0f;
    return growRegion(candidates, layer.globalIndexFromPoint(start), num_neighbors);
  }

  auto support = start_position.cast<float>().eval();
  support.z() -= config.support_height_below_body_m;
  std::optional<VoxelIndex> seed;
  auto distance = config.max_seed_distance_m * config.max_seed_distance_m;
  for (const auto& index : candidates) {
    const auto voxel = layer.voxel(index);
    const Point point((index.x() + 0.5f) * layer.voxel_size,
                      (index.y() + 0.5f) * layer.voxel_size,
                      *voxel->height);
    const auto candidate = (point - support).squaredNorm();
    if (voxel->is_active && candidate < distance &&
        std::abs(point.z() - support.z()) <= config.max_seed_height_difference_m) {
      seed = index;
      distance = candidate;
    }
  }

  auto reachable = seed ? growRegion(
                              candidates,
                              *seed,
                              num_neighbors,
                              [](const VoxelIndex&) { return true; },
                              &layer,
                              config.max_step_m,
                              config.max_slope)
                        : VoxelSet();
  for (const auto& [id, region] : regions_) {
    for (const auto& index : region.voxels) {
      if (!candidates.count(index) || reachable.count(index)) {
        continue;
      }

      // Revisit known reachable support when new neighboring surfaces appear.
      const auto connected = growRegion(
          candidates,
          index,
          num_neighbors,
          [](const VoxelIndex&) { return true; },
          &layer,
          config.max_step_m,
          config.max_slope);
      reachable.insert(connected.begin(), connected.end());
    }
  }

  return reachable;
}

VoxelMap RegionGrowingTraversabilityClustering::initializeRegions(
    const TraversabilityLayer& layer, const VoxelSet& all_voxels) {
  // Assign all archived voxels to their regions and remove others.
  VoxelMap assigned_voxels;
  for (auto& [id, region] : regions_) {
    VoxelSet inactive_voxels;
    for (const auto& voxel_index : region.voxels) {
      const auto voxel = layer.voxel(voxel_index);
      if (!voxel || (layer.multi_surface && !voxel->is_active &&
                     voxel->state == State::TRAVERSABLE)) {
        inactive_voxels.insert(voxel_index);
        assigned_voxels[voxel_index] = id;
      }
    }

    region.voxels = std::move(inactive_voxels);
    region.is_active = false;
  }

  // Initialize a new region if none exist.
  if (!all_voxels.empty() && regions_.empty()) {
    Region& region = allocateNewRegion();
    region.centroid = all_voxels.begin()->cast<float>();
  }

  return assigned_voxels;
}

void RegionGrowingTraversabilityClustering::growRegions(
    VoxelSet& all_voxels, VoxelMap& assigned_voxels, const TraversabilityLayer& layer) {
  const size_t num_neighbors = config.use_diagonal_connectivity ? 8 : 4;

  // Try to grow existing regions into the closest voxels to each region.
  const auto max_dist_sq = static_cast<float>(max_region_size_ * max_region_size_);
  std::vector<Eigen::Vector3f> centroids;
  std::vector<NodeId> region_ids;
  for (const auto& [id, region] : regions_) {
    centroids.push_back(region.centroid);
    region_ids.push_back(id);
  }

  hydra::PointNeighborSearch nn(centroids);
  std::map<NodeId, VoxelSet> region_candidates;
  for (const auto& voxel_index : all_voxels) {
    size_t nn_index;
    float nn_dist_sq;
    const Eigen::Vector3f voxel_pos = voxel_index.cast<float>();
    if (nn.search(voxel_pos, nn_dist_sq, nn_index) && nn_dist_sq <= max_dist_sq) {
      if (layer.multi_surface && std::abs(voxel_pos.z() - centroids[nn_index].z()) >
                                     max_height_voxels_ / 2.0f) {
        continue;
      }

      const NodeId nn_region_id = region_ids[nn_index];
      region_candidates[nn_region_id].insert(voxel_index);
    }
  }

  // Grow each region from its candidates.
  for (auto& [region_id, candidates] : region_candidates) {
    Region& region = regions_.at(region_id);
    region.is_active = true;
    VoxelSet grown_voxels = growRegion(
        candidates,
        *candidates.begin(),
        num_neighbors,
        [](const VoxelIndex&) { return true; },
        &layer,
        config.max_step_m,
        config.max_slope);
    region.voxels.insert(grown_voxels.begin(), grown_voxels.end());
    for (const auto& voxel_index : grown_voxels) {
      assigned_voxels[voxel_index] = region_id;
      all_voxels.erase(voxel_index);
    }
  }

  // Grow new regions from remaining unassigned voxels.
  while (!all_voxels.empty()) {
    Region& new_region = allocateNewRegion();
    new_region.is_active = true;
    const auto seed_index = *all_voxels.begin();
    new_region.centroid = seed_index.cast<float>();
    VoxelSet grown_voxels = growRegion(
        all_voxels,
        seed_index,
        num_neighbors,
        [&](const VoxelIndex& index) {
          const auto offset = (index.cast<float>() - new_region.centroid).eval();
          return offset.squaredNorm() <= max_dist_sq &&
                 (!layer.multi_surface ||
                  std::abs(offset.z()) <= max_height_voxels_ / 2.0f);
        },
        &layer,
        config.max_step_m,
        config.max_slope);
    new_region.voxels = std::move(grown_voxels);
    for (const auto& voxel_index : new_region.voxels) {
      assigned_voxels[voxel_index] = new_region.id;
      all_voxels.erase(voxel_index);
    }
  }
}

void RegionGrowingTraversabilityClustering::mergeRegions(
    const VoxelMap& assigned_voxels,
    SceneGraph& graph,
    const TraversabilityLayer& layer) {
  // Update neighbors and boundaries for all regions.
  for (auto& [id, region] : regions_) {
    region.computeBoundary();
    if (!layer.multi_surface) {
      region.computeNeighbors(assigned_voxels);
      continue;
    }

    region.neighbors.clear();
    for (const auto& index : region.voxels) {
      const auto adjacent = neighborCandidates(index,
                                               config.use_diagonal_connectivity ? 8 : 4,
                                               &layer,
                                               config.max_step_m,
                                               config.max_slope);
      for (const auto& neighbor : adjacent) {
        const auto other = assigned_voxels.find(neighbor);
        if (other != assigned_voxels.end() && other->second != id) {
          ++region.neighbors[other->second];
        }
      }
    }
  }

  // Merge all regions that don't exceed the max size.
  bool merged = true;
  while (merged) {
    merged = false;
    for (auto it = regions_.begin(); it != regions_.end(); ++it) {
      auto& region = it->second;
      if (!region.is_active) {
        continue;  // Only active regions.
      }

      for (auto n_it = region.neighbors.begin(); n_it != region.neighbors.end();) {
        const auto [neighbor_id, num_connecting_voxels] = *n_it;
        auto neighbor_it = regions_.find(neighbor_id);
        if (neighbor_it == regions_.end()) {
          n_it = region.neighbors.erase(n_it);  // drop stale neighbor
          continue;
        }

        auto& neighbor = neighbor_it->second;
        if (!neighbor.is_active) {
          ++n_it;
          continue;
        }

        // Check size constraint.
        const Eigen::Vector2i combined_min =
            region.min_coordinates.cwiseMin(neighbor.min_coordinates);
        const Eigen::Vector2i combined_max =
            region.max_coordinates.cwiseMax(neighbor.max_coordinates);
        const auto height = std::max(region.max_height, neighbor.max_height) -
                            std::min(region.min_height, neighbor.min_height);
        if (layer.multi_surface && height > max_height_voxels_) {
          ++n_it;
          continue;
        }

        if ((combined_max - combined_min).maxCoeff() <= max_region_size_) {
          region.merge(neighbor);
          regions_.erase(neighbor_it);
          graph.removeNode(neighbor_id);
          n_it = region.neighbors.erase(n_it);
          merged = true;
          break;
        }

        ++n_it;
      }

      if (merged) {
        break;
      }
    }
  }
}

void RegionGrowingTraversabilityClustering::updatePlaceNodesInDsg(
    SceneGraph& graph,
    const std::string& layer_name,
    const ActiveWindowOutput& msg,
    const TraversabilityLayer& layer) {
  for (auto& [id, region] : regions_) {
    const bool is_valid = region.voxels.size() > 0;
    const auto node = graph.findNode(id);

    if (!node) {
      // Node does not exist yet, create a new place node.
      if (is_valid) {
        auto attrs = std::make_unique<TravNodeAttributes>();
        updatePlaceNodeAttributes(*attrs, region, msg, layer);
        graph.emplaceNode(layer_name, id, std::move(attrs));
      }

      continue;
    }

    if (!is_valid) {
      // Node exists but is no longer valid, remove it.
      graph.removeNode(id);
      continue;
    }

    // Update the place attributes.
    auto& attrs = node->attributes<TravNodeAttributes>();
    updatePlaceNodeAttributes(attrs, region, msg, layer);
  }
}

void RegionGrowingTraversabilityClustering::updatePlaceEdgesInDsg(
    SceneGraph& graph) const {
  for (const auto& [id, region] : regions_) {
    // Remove edges that should no longer exist.
    const auto node = graph.findNode(id);
    if (!node) {
      continue;
    }

    std::unordered_set<NodeId> to_remove;
    for (const auto n_id : node->siblings()) {
      // Do not remove edges to archived regions.
      // TODO(lschmid): Revisit this assumption for regions that move away from archived
      // ones.
      if (!region.neighbors.count(n_id) && regions_.count(n_id)) {
        to_remove.insert(n_id);
      }
    }

    for (const auto n_id : to_remove) {
      graph.removeEdge(id, n_id);
    }

    // Add or update all current and new edges.
    for (const auto& [n_id, num_connecting_voxels] : region.neighbors) {
      auto attrs = std::make_unique<spark_dsg::EdgeAttributes>(num_connecting_voxels);
      graph.addOrUpdateEdge(id, n_id, std::move(attrs));
    }
  }
}

void RegionGrowingTraversabilityClustering::pruneRegions(
    const TraversabilityLayer& layer) {
  // Remove all regions that are inactive and have no voxels assigned.
  auto it = regions_.begin();
  while (it != regions_.end()) {
    const Region& region = it->second;
    if (!region.is_active && (!layer.multi_surface || region.voxels.empty())) {
      it = regions_.erase(it);
    } else {
      ++it;
    }
  }
}

void RegionGrowingTraversabilityClustering::visualizeAssignments(
    const TraversabilityLayer& layer, const VoxelMap& assigned_voxels) const {
  for (const auto& block : layer) {
    for (size_t i = 0; i < block.voxels_per_side * block.voxels_per_side; ++i) {
      const auto global_index = block.globalFromLocalIndex(block.indexFromLinear(i));
      const auto it = assigned_voxels.find(global_index);
      if (it != assigned_voxels.end()) {
        block.voxels[i].debug_value =
            static_cast<float>(spark_dsg::NodeSymbol(it->second).categoryId());
      } else {
        block.voxels[i].debug_value = -1.0f;
      }
    }
  }
}

void RegionGrowingTraversabilityClustering::updatePlaceNodeAttributes(
    TravNodeAttributes& attrs,
    Region& region,
    const ActiveWindowOutput& msg,
    const TraversabilityLayer& layer) const {
  // Position. Remember the previous height since the 2D position below clobbers z.
  const double prev_z = attrs.position.z();
  const Eigen::Vector3d offset =
      layer.multi_surface
          ? Eigen::Vector3d(layer.voxel_size / 2.0, layer.voxel_size / 2.0, 0.0)
          : Eigen::Vector3d::Zero();
  const auto centroid_index = region.centroid.cast<int>();
  std::optional<VoxelIndex> support_index;
  if (!layer.multi_surface && region.voxels.count(centroid_index)) {
    attrs.position = region.centroid.cast<double>() * layer.voxel_size + offset;
  } else {
    // Centroid is not in the voxel set, pick the closest voxel to the centroid.
    // TODO(lschmid): Consider splitting up regions, as the resulting areas look bad if
    // the center is on the boundary.
    float min_dist_sq = std::numeric_limits<float>::max();
    VoxelIndex closest_index = VoxelIndex::Zero();
    for (const auto& voxel_index : region.voxels) {
      const float dist_sq = (voxel_index.cast<float>() - region.centroid).squaredNorm();
      if (dist_sq < min_dist_sq) {
        min_dist_sq = dist_sq;
        closest_index = voxel_index;
      }
    }

    attrs.position = closest_index.cast<double>() * layer.voxel_size + offset;
    support_index = closest_index;
  }

  // Compute the boundary from the exterior boundary voxels.
  std::vector<Eigen::Vector3d> points;
  spark_dsg::TraversabilityStates states;
  points.reserve(region.exterior_boundary.size());
  states.reserve(region.exterior_boundary.size());
  attrs.radii.resize(config.num_orientation_bins);

  for (const auto& index : region.exterior_boundary) {
    auto point = (index.cast<double>() * layer.voxel_size + offset).eval();
    if (layer.multi_surface) {
      point.z() = attrs.position.z();
    }

    points.push_back(point);
    // Classify boundary points.
    const auto voxel = layer.voxel(index);
    if (voxel) {
      states.push_back(voxel->state);
      region.archived_boundary[index] = voxel->state;
    } else {
      const auto it = region.archived_boundary.find(index);
      states.push_back(it == region.archived_boundary.end() ? State::UNKNOWN
                                                            : it->second);
    }
  }

  attrs.fromExteriorPoints(points, states);

  if (layer.multi_surface) {
    VoxelSet projected;
    for (const auto& index : region.voxels) {
      projected.insert(VoxelIndex(index.x(), index.y(), 0));
    }

    // Trace each footprint ray to its first exit from the supported cells.
    attrs.min_radius = std::numeric_limits<double>::infinity();
    attrs.max_radius = 0.0;
    for (size_t i = 0; i < attrs.radii.size(); ++i) {
      const auto angle = 2.0 * std::acos(-1.0) * i / attrs.radii.size();
      const Eigen::Vector2d direction(std::cos(angle), std::sin(angle));
      const auto radius = supportBoundaryDistance(
          projected, attrs.position, direction, layer.voxel_size);
      attrs.radii[i] = radius;
      attrs.min_radius = std::min(attrs.min_radius, radius);
      attrs.max_radius = std::max(attrs.max_radius, radius);
    }
  }

  // Active and timing attributes.
  if (layer.multi_surface) {
    region.is_active = std::any_of(
        region.voxels.begin(), region.voxels.end(), [&layer](const auto& index) {
          const auto voxel = layer.voxel(index);
          return voxel && voxel->is_active;
        });
  }

  attrs.is_active = region.is_active;
  attrs.last_update_time_ns = current_time_ns_;
  if (attrs.first_observed_ns == 0) {
    attrs.first_observed_ns = current_time_ns_;
  }

  if (region.is_active) {
    attrs.last_observed_ns = current_time_ns_;
  }

  // has to come after setting the points because spark-dsg uses position to set radii
  size_t num_valid = 0;
  size_t num_active = 0;
  float z_value = 0.0f;
  for (const auto& idx : region.voxels) {
    const auto voxel = layer.voxel(idx);
    if (!voxel) {
      continue;
    }

    ++num_active;
    if (!voxel->height) {
      continue;
    }

    z_value += *voxel->height;
    ++num_valid;
  }

  if (num_valid) {
    attrs.position.z() = z_value / num_valid;
  } else if (num_active) {
    attrs.position.z() = msg.world_T_body().translation().z();
  } else {
    attrs.position.z() = prev_z;
  }

  if (layer.multi_surface && support_index) {
    const auto voxel = layer.voxel(*support_index);
    if (voxel && voxel->height) {
      attrs.position.z() = *voxel->height;
    }
  }
}

RegionGrowingTraversabilityClustering::Region&
RegionGrowingTraversabilityClustering::allocateNewRegion() {
  ++current_id_;
  const NodeId id = spark_dsg::NodeSymbol(config.node_prefix, current_id_);
  auto& region = regions_[id];
  region.id = id;
  return region;
}

RegionGrowingTraversabilityClustering::Voxels
RegionGrowingTraversabilityClustering::neighborCandidates(
    const VoxelIndex& index,
    size_t num_neighbors,
    const TraversabilityLayer* layer,
    float max_step_m,
    float max_slope) {
  Voxels result;
  const auto center = layer && layer->multi_surface ? layer->voxel(index) : nullptr;
  if (layer && layer->multi_surface && (!center || !center->height)) {
    return result;
  }

  for (size_t k = 0; k < std::min(num_neighbors, neighbors_.size()); ++k) {
    const auto& offset = neighbors_[k];
    if (!center) {
      result.push_back(index + offset);
      continue;
    }

    const auto step = std::max(
        max_step_m, max_slope * layer->voxel_size * offset.cast<float>().norm());
    const auto range = static_cast<int>(std::ceil(step / layer->voxel_size)) + 1;
    for (int dz = -range; dz <= range; ++dz) {
      const VoxelIndex neighbor = index + offset + VoxelIndex(0, 0, dz);
      const auto voxel = layer->voxel(neighbor);
      if (voxel && voxel->height &&
          std::abs(*voxel->height - *center->height) <= step) {
        result.push_back(neighbor);
      }
    }
  }

  return result;
}

VoxelSet RegionGrowingTraversabilityClustering::growRegion(
    const VoxelSet& candidates,
    const VoxelIndex& seed_index,
    size_t num_neighbors,
    std::function<bool(const VoxelIndex&)> condition,
    const TraversabilityLayer* layer,
    float max_step_m,
    float max_slope) {
  VoxelSet result;
  if (!candidates.count(seed_index)) {
    return result;
  }

  std::queue<VoxelIndex> queue;
  queue.push(seed_index);
  result.insert(seed_index);
  while (!queue.empty()) {
    const auto current = queue.front();
    queue.pop();
    for (const auto& neighbor :
         neighborCandidates(current, num_neighbors, layer, max_step_m, max_slope)) {
      if (!candidates.count(neighbor) || !condition(neighbor)) {
        continue;
      }

      if (result.insert(neighbor).second) {
        queue.push(neighbor);
      }
    }
  }

  return result;
}

void RegionGrowingTraversabilityClustering::Region::merge(const Region& other) {
  voxels.insert(other.voxels.begin(), other.voxels.end());
  for (const auto& [n_id, n_count] : other.neighbors) {
    if (n_id == id) {
      continue;
    }

    neighbors[n_id] += n_count;
  }

  // Leave other.id in `neighbors`; mergeRegions() erases it in place so the
  // caller's iterator stays valid.
  computeBoundary();
}

void RegionGrowingTraversabilityClustering::Region::computeBoundary() {
  VoxelSet projected;
  double height_sum = 0.0;
  min_height = std::numeric_limits<int>::max();
  max_height = std::numeric_limits<int>::lowest();
  for (const auto& index : voxels) {
    projected.insert(VoxelIndex(index.x(), index.y(), 0));
    height_sum += index.z();
    min_height = std::min(min_height, index.z());
    max_height = std::max(max_height, index.z());
  }

  VoxelSet boundary;
  std::optional<VoxelIndex> furthest;
  min_coordinates = Eigen::Vector2i::Constant(std::numeric_limits<int>::max());
  max_coordinates = Eigen::Vector2i::Constant(std::numeric_limits<int>::lowest());
  for (const auto& voxel : projected) {
    for (const auto& offset : neighbors_) {
      const VoxelIndex neighbor = voxel + offset;
      if (projected.count(neighbor)) {
        continue;
      }

      boundary.insert(neighbor);
      if (!furthest ||
          neighbor.head<2>().squaredNorm() > furthest->head<2>().squaredNorm()) {
        furthest = neighbor;
      }

      min_coordinates = min_coordinates.cwiseMin(neighbor.head<2>());
      max_coordinates = max_coordinates.cwiseMax(neighbor.head<2>());
    }
  }

  const auto exterior = furthest ? growRegion(boundary, *furthest) : VoxelSet();
  const auto height = voxels.empty() ? 0.0 : height_sum / voxels.size();
  exterior_boundary.clear();
  interior_boundary.clear();
  for (auto index : boundary) {
    const auto outside = exterior.count(index);
    index.z() = static_cast<int>(std::round(height));
    if (outside) {
      exterior_boundary.insert(index);
    } else {
      interior_boundary.insert(index);
    }
  }

  centroid = Eigen::Vector3f::Constant(std::numeric_limits<float>::quiet_NaN());
  if (!exterior_boundary.empty()) {
    centroid = Eigen::Vector3f::Zero();
    for (const auto& index : exterior_boundary) {
      centroid += index.cast<float>();
    }

    centroid /= exterior_boundary.size();
    centroid.z() = height;
  }
}

void RegionGrowingTraversabilityClustering::Region::computeNeighbors(
    const VoxelMap& assigned_voxels) {
  neighbors.clear();
  for (const auto& voxel : exterior_boundary) {
    const auto it = assigned_voxels.find(voxel);
    if (it != assigned_voxels.end() && it->second != id) {
      neighbors[it->second]++;
    }
  }
}

}  // namespace hydra::places
