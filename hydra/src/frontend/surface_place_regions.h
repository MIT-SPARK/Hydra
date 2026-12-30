#pragma once

#include <algorithm>
#include <deque>
#include <map>
#include <optional>
#include <set>
#include <unordered_map>

#include "hydra/frontend/surface_place_extractor.h"
#include "hydra/places/2d_places/place_geometry.h"
#include "hydra/places/2d_places/surface_support.h"

namespace hydra {

struct SurfaceRegionCell {
  SurfaceCellIndex index;
  uint32_t label;
  SurfaceHeightRange height;
  std::vector<Eigen::Vector3f> points;
  bool active;
  std::optional<spark_dsg::NodeId> owner;
};

struct SurfaceRegionPatch {
  std::set<size_t> cells;
  SurfaceSupport support;
  SurfaceHeightRange height;
  spark_dsg::Place2dNodeAttributes attrs;
};

//! Grow connected regions under size/height limits, then split unsupported hulls.
class SurfaceRegionGrowing {
 public:
  SurfaceRegionGrowing(const SurfacePlaceExtractor::Config& config,
                       const std::unordered_map<size_t, SurfaceRegionCell>& cells,
                       const std::set<size_t>& candidates)
      : config_(config), cells_(cells), remaining_(candidates) {
    std::map<SurfaceCellIndex, std::vector<size_t>> columns;
    for (const auto id : candidates) {
      columns[cells.at(id).index].push_back(id);
    }

    for (const auto id : candidates) {
      const auto& cell = cells.at(id);
      auto& adjacent = neighbors_[id];
      for (const auto delta : {SurfaceCellIndex{0, 1}, {0, -1}, {1, 0}, {-1, 0}}) {
        const auto index = cell.index.offset(delta.row, delta.column);
        if (!index || !columns.count(*index)) {
          continue;
        }

        for (const auto other : columns.at(*index)) {
          const auto& candidate = cells.at(other);
          const auto spread = std::max(cell.height.max, candidate.height.max) -
                              std::min(cell.height.min, candidate.height.min);
          if (candidate.label == cell.label &&
              spread <= config.place_max_neighbor_z_diff) {
            adjacent.push_back(other);
          }
        }
      }
    }
  }

  std::vector<SurfaceRegionPatch> extract() {
    while (!remaining_.empty()) {
      partition(grow(*remaining_.begin(), true));
    }

    repairSmallPatches();
    std::erase_if(patches_, [&](const auto& patch) {
      return patch.cells.empty() ||
             *patch.attrs.num_support_points < config_.min_final_place_points;
    });
    return std::move(patches_);
  }

 private:
  const SurfacePlaceExtractor::Config& config_;
  const std::unordered_map<size_t, SurfaceRegionCell>& cells_;
  std::set<size_t> remaining_;
  std::unordered_map<size_t, std::vector<size_t>> neighbors_;
  std::vector<SurfaceRegionPatch> patches_;

  std::set<size_t> grow(size_t seed, bool bounded) {
    const auto& first = cells_.at(seed);
    auto height = first.height;
    Eigen::Vector2d min(first.index.column, first.index.row);
    Eigen::Vector2d max = min;
    std::set<size_t> region;
    std::deque<size_t> frontier{seed};
    while (!frontier.empty()) {
      const auto id = frontier.front();
      frontier.pop_front();
      if (!remaining_.count(id)) {
        continue;
      }

      const auto& cell = cells_.at(id);
      const Eigen::Vector2d position(cell.index.column, cell.index.row);
      const Eigen::Vector2d next_min = min.cwiseMin(position);
      const Eigen::Vector2d next_max = max.cwiseMax(position);
      const auto low = std::min(height.min, cell.height.min);
      const auto high = std::max(height.max, cell.height.max);
      if (bounded && id != seed &&
          (((next_max - next_min).maxCoeff() + 1) * config_.cell_size >
               config_.pure_final_place_size ||
           high - low > config_.place_max_neighbor_z_diff)) {
        continue;
      }

      remaining_.erase(id);
      region.insert(id);
      min = next_min;
      max = next_max;
      height = {low, high};
      const auto& adjacent = neighbors_.at(id);
      frontier.insert(frontier.end(), adjacent.begin(), adjacent.end());
    }

    return region;
  }

  SurfaceRegionPatch fit(const std::set<size_t>& ids) const {
    SurfaceRegionPatch patch;
    patch.cells = ids;
    patch.height = cells_.at(*ids.begin()).height;
    patch.attrs.is_active = false;
    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    size_t count = 0;
    for (const auto id : ids) {
      const auto& cell = cells_.at(id);
      patch.support.emplace(cell.index, cell.height);
      patch.height.min = std::min(patch.height.min, cell.height.min);
      patch.height.max = std::max(patch.height.max, cell.height.max);
      for (const auto& point : cell.points) {
        sum += point.cast<double>();
      }

      count += cell.points.size();
      patch.attrs.is_active = patch.attrs.is_active || cell.active;
    }

    patch.attrs.position = sum / count;
    patch.attrs.semantic_label = cells_.at(*ids.begin()).label;
    patch.attrs.num_support_points = count;
    patch.attrs.max_extent = config_.pure_final_place_size;
    fitSurfaceSupport(patch.support,
                      config_.cell_size,
                      config_.connection_ellipse_scale_factor,
                      patch.attrs);
    return patch;
  }

  bool valid(const SurfaceRegionPatch& patch) const {
    // Match the precision of the fitted rectangle when comparing its size.
    const auto limit = static_cast<float>(config_.pure_final_place_size);
    return patch.height.max - patch.height.min <= config_.place_max_neighbor_z_diff &&
           !patch.attrs.boundary.empty() &&
           surfacePlaceSize(patch.attrs.boundary) <= limit &&
           surfaceSupportCoverage(patch.support) >= config_.min_shape_coverage;
  }

  void partition(const std::set<size_t>& ids) {
    auto patch = fit(ids);
    if (valid(patch)) {
      patches_.push_back(std::move(patch));
      return;
    }

    if (ids.size() == 1) {
      return;
    }

    split(ids, patch.attrs);
  }

  std::set<size_t> neighboringPatches(const SurfaceRegionPatch& patch,
                                      const std::map<size_t, size_t>& owners) const {
    std::set<size_t> result;
    for (const auto id : patch.cells) {
      for (const auto neighbor : neighbors_.at(id)) {
        const auto found = owners.find(neighbor);
        if (found != owners.end()) {
          result.insert(found->second);
        }
      }
    }

    return result;
  }

  void repairSmallPatches() {
    std::map<size_t, size_t> owners;
    for (size_t i = 0; i < patches_.size(); ++i) {
      for (const auto id : patches_[i].cells) {
        owners.emplace(id, i);
      }
    }

    bool changed = true;
    while (changed) {
      changed = false;
      for (size_t i = 0; i < patches_.size(); ++i) {
        auto& patch = patches_[i];
        if (patch.cells.empty() ||
            *patch.attrs.num_support_points >= config_.min_final_place_points) {
          continue;
        }

        for (const auto other : neighboringPatches(patch, owners)) {
          if (other == i) {
            continue;
          }

          auto joined = patch.cells;
          joined.insert(patches_[other].cells.begin(), patches_[other].cells.end());
          auto candidate = fit(joined);
          if (!valid(candidate)) {
            continue;
          }

          patches_[other].cells.clear();
          patch = std::move(candidate);
          for (const auto id : patch.cells) {
            owners[id] = i;
          }

          changed = true;
          break;
        }
      }
    }
  }

  void split(const std::set<size_t>& ids,
             const spark_dsg::Place2dNodeAttributes& attrs) {
    Eigen::Vector2d direction = Eigen::Vector2d::UnitX();
    if (!attrs.boundary.empty()) {
      const auto& expand = attrs.ellipse_matrix_expand;
      direction =
          expand.col(expand.col(0).squaredNorm() > expand.col(1).squaredNorm() ? 0 : 1);
    }

    std::vector<size_t> ordered(ids.begin(), ids.end());
    const auto projection = [&](size_t id) {
      const auto& index = cells_.at(id).index;
      return direction.dot(Eigen::Vector2d(index.column, index.row));
    };
    std::sort(ordered.begin(), ordered.end(), [&](auto lhs, auto rhs) {
      const auto left = projection(lhs);
      const auto right = projection(rhs);
      return left != right ? left < right : lhs < rhs;
    });
    const auto middle = ordered.begin() + ordered.size() / 2;
    partitionConnected({ordered.begin(), middle});
    partitionConnected({middle, ordered.end()});
  }

  void partitionConnected(std::set<size_t> half) {
    // Splitting a concave region can disconnect either half. Keep each resulting
    // component separate, even when its convex hull would otherwise pass.
    auto pending = std::move(remaining_);
    remaining_ = std::move(half);
    std::vector<std::set<size_t>> components;
    while (!remaining_.empty()) {
      components.push_back(grow(*remaining_.begin(), false));
    }

    remaining_ = std::move(pending);
    for (const auto& component : components) {
      partition(component);
    }
  }
};

}  // namespace hydra
