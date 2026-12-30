#pragma once

#include <algorithm>
#include <iterator>
#include <numeric>
#include <optional>
#include <set>
#include <unordered_map>
#include <vector>

#include "hydra/frontend/surface_place_extractor.h"
#include "hydra/places/2d_places/surface_support.h"

namespace hydra {

struct SurfaceRegionCell {
  SurfaceCellIndex index;
  uint32_t label;
  SurfaceHeightRange height;
  std::vector<Eigen::Vector3f> points;
  bool active;
  std::optional<spark_dsg::NodeId> owner;
  //! Full-resolution coordinate sum, independent of cell occupancy.
  Eigen::Vector3d point_sum = Eigen::Vector3d::Zero();
};

struct SurfaceRegionPatch {
  std::set<size_t> cells;
  SurfaceSupport support;
  spark_dsg::Place2dNodeAttributes attrs;
};

//! Grow connected regions under size/height limits, then split unsupported hulls.
class SurfaceRegionGrowing {
  using Config = SurfacePlaceExtractor::Config;
  using CellList = std::vector<size_t>;

  struct WorkingCell {
    size_t id;
    SurfaceCellIndex index;
    SurfaceHeightRange height;
    Eigen::Vector3d point_sum;
    size_t point_count;
    uint32_t label;
    bool active;
    size_t neighbors_begin = 0;
    size_t neighbors_end = 0;
  };

  struct GrowthBounds {
    explicit GrowthBounds(const WorkingCell& seed)
        : min(seed.index.column, seed.index.row), max(min), height(seed.height) {}

    Eigen::Vector2d min;
    Eigen::Vector2d max;
    SurfaceHeightRange height;

    bool include(const WorkingCell& cell, const Config& config) {
      const Eigen::Vector2d position(cell.index.column, cell.index.row);
      const Eigen::Vector2d next_min = min.cwiseMin(position);
      const Eigen::Vector2d next_max = max.cwiseMax(position);
      const auto low = std::min(height.min, cell.height.min);
      const auto high = std::max(height.max, cell.height.max);
      const auto extent = ((next_max - next_min).maxCoeff() + 1) * config.cell_size;
      if (extent > config.pure_final_place_size ||
          high - low > config.place_max_neighbor_z_diff) {
        return false;
      }

      min = next_min;
      max = next_max;
      height = {low, high};
      return true;
    }
  };

  struct Candidate {
    CellList cells;
    std::vector<SurfaceSupportCell> support;
    SurfaceHeightRange height;
    Eigen::Vector3d point_sum = Eigen::Vector3d::Zero();
    size_t point_count = 0;
    uint32_t label;
    bool active = false;
    std::optional<SurfaceSupportGeometry> geometry;
  };

 public:
  SurfaceRegionGrowing(const Config& config,
                       const std::unordered_map<size_t, SurfaceRegionCell>& cells,
                       const std::set<size_t>& candidates)
      : config_(config),
        remaining_(candidates.size(), true),
        component_remaining_(candidates.size(), false),
        queued_(candidates.size(), false) {
    cells_.reserve(candidates.size());
    for (const auto id : candidates) {
      const auto& cell = cells.at(id);
      cells_.push_back({id,
                        cell.index,
                        cell.height,
                        cell.point_sum,
                        cell.points.size(),
                        cell.label,
                        cell.active});
    }

    connectCells();
  }

  std::vector<SurfaceRegionPatch> extract() {
    for (size_t seed = 0; seed < cells_.size(); ++seed) {
      if (remaining_[seed]) {
        partition(grow(seed, remaining_, true));
      }
    }

    repairSmallPatches();
    std::vector<SurfaceRegionPatch> result;
    for (const auto& candidate : patches_) {
      if (candidate.cells.empty() ||
          candidate.point_count < config_.min_final_place_points) {
        continue;
      }

      auto patch = finalize(candidate);
      if (patch) {
        result.push_back(std::move(*patch));
      }
    }

    return result;
  }

 private:
  const Config& config_;
  std::vector<WorkingCell> cells_;
  CellList neighbors_;
  std::vector<bool> remaining_;
  std::vector<bool> component_remaining_;
  std::vector<bool> queued_;
  CellList frontier_;
  std::vector<Candidate> patches_;

  void connectCells() {
    CellList by_column(cells_.size());
    std::iota(by_column.begin(), by_column.end(), size_t{0});
    std::sort(by_column.begin(), by_column.end(), [&](auto lhs, auto rhs) {
      if (cells_[lhs].index != cells_[rhs].index) {
        return cells_[lhs].index < cells_[rhs].index;
      }

      return lhs < rhs;
    });
    const auto before = [&](size_t id, const SurfaceCellIndex& key) {
      return cells_[id].index < key;
    };
    neighbors_.reserve(4 * cells_.size());
    for (auto& cell : cells_) {
      cell.neighbors_begin = neighbors_.size();
      for (const auto delta : {SurfaceCellIndex{0, 1}, {0, -1}, {1, 0}, {-1, 0}}) {
        const auto index = cell.index.offset(delta.row, delta.column);
        if (!index) {
          continue;
        }

        auto next =
            std::lower_bound(by_column.begin(), by_column.end(), *index, before);
        for (; next != by_column.end() && cells_[*next].index == *index; ++next) {
          const auto& other = cells_[*next];
          const auto spread = std::max(cell.height.max, other.height.max) -
                              std::min(cell.height.min, other.height.min);
          if (other.label == cell.label &&
              spread <= config_.place_max_neighbor_z_diff) {
            neighbors_.push_back(*next);
          }
        }
      }

      cell.neighbors_end = neighbors_.size();
    }
  }

  CellList grow(size_t seed, std::vector<bool>& available, bool bounded) {
    GrowthBounds bounds(cells_[seed]);
    CellList region;
    frontier_.clear();
    frontier_.push_back(seed);
    queued_[seed] = true;
    for (size_t cursor = 0; cursor < frontier_.size(); ++cursor) {
      const auto id = frontier_[cursor];
      const auto& cell = cells_[id];
      if (bounded && id != seed && !bounds.include(cell, config_)) {
        continue;
      }

      available[id] = false;
      region.push_back(id);
      // Rejected cells stay available to later seeds, but need no retries here.
      for (size_t i = cell.neighbors_begin; i < cell.neighbors_end; ++i) {
        const auto other = neighbors_[i];
        if (available[other] && !queued_[other]) {
          queued_[other] = true;
          frontier_.push_back(other);
        }
      }
    }

    for (const auto id : frontier_) {
      queued_[id] = false;
    }

    // Preserve the global-ID order used by fitting and deterministic tie breaks.
    std::sort(region.begin(), region.end());
    return region;
  }

  Candidate fit(CellList ids) const {
    Candidate candidate;
    candidate.cells = std::move(ids);
    candidate.height = cells_[candidate.cells.front()].height;
    candidate.label = cells_[candidate.cells.front()].label;
    candidate.support.reserve(candidate.cells.size());
    for (const auto id : candidate.cells) {
      const auto& cell = cells_[id];
      candidate.support.push_back({cell.index, cell.height});
      candidate.height.min = std::min(candidate.height.min, cell.height.min);
      candidate.height.max = std::max(candidate.height.max, cell.height.max);
      candidate.point_sum += cell.point_sum;
      candidate.point_count += cell.point_count;
      candidate.active = candidate.active || cell.active;
    }

    if (candidate.height.max - candidate.height.min >
        config_.place_max_neighbor_z_diff) {
      return candidate;
    }

    std::sort(candidate.support.begin(),
              candidate.support.end(),
              [](const auto& lhs, const auto& rhs) { return lhs.index < rhs.index; });
    candidate.geometry = measureSurfaceSupport(candidate.support, config_.cell_size);
    return candidate;
  }

  bool valid(const Candidate& candidate) const {
    if (!candidate.geometry) {
      return false;
    }

    return candidate.geometry->extent <=
               static_cast<float>(config_.pure_final_place_size) &&
           candidate.geometry->coverage >= config_.min_shape_coverage;
  }

  void partition(CellList ids) {
    auto candidate = fit(std::move(ids));
    if (valid(candidate)) {
      patches_.push_back(std::move(candidate));
      return;
    }

    if (candidate.cells.size() == 1) {
      return;
    }

    split(candidate);
  }

  std::vector<size_t> neighboringPatches(
      const Candidate& patch, const std::vector<std::optional<size_t>>& owners) const {
    std::vector<size_t> result;
    for (const auto id : patch.cells) {
      const auto& cell = cells_[id];
      for (size_t i = cell.neighbors_begin; i < cell.neighbors_end; ++i) {
        const auto owner = owners[neighbors_[i]];
        if (owner) {
          result.push_back(*owner);
        }
      }
    }

    std::sort(result.begin(), result.end());
    result.erase(std::unique(result.begin(), result.end()), result.end());
    return result;
  }

  void repairSmallPatches() {
    std::vector<std::optional<size_t>> owners(cells_.size());
    for (size_t i = 0; i < patches_.size(); ++i) {
      for (const auto id : patches_[i].cells) {
        owners[id] = i;
      }
    }

    bool changed = true;
    while (changed) {
      changed = false;
      for (size_t i = 0; i < patches_.size(); ++i) {
        auto& patch = patches_[i];
        if (patch.cells.empty() ||
            patch.point_count >= config_.min_final_place_points) {
          continue;
        }

        for (const auto other : neighboringPatches(patch, owners)) {
          if (other == i) {
            continue;
          }

          CellList joined;
          joined.reserve(patch.cells.size() + patches_[other].cells.size());
          std::set_union(patch.cells.begin(),
                         patch.cells.end(),
                         patches_[other].cells.begin(),
                         patches_[other].cells.end(),
                         std::back_inserter(joined));
          auto candidate = fit(std::move(joined));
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

  void split(const Candidate& candidate) {
    Eigen::Vector2d direction = Eigen::Vector2d::UnitX();
    if (candidate.geometry) {
      const auto expand = candidate.geometry->footprint.ellipseAxes(
          config_.connection_ellipse_scale_factor);
      direction =
          expand.col(expand.col(0).squaredNorm() > expand.col(1).squaredNorm() ? 0 : 1);
    }

    auto ordered = candidate.cells;
    const auto projection = [&](size_t id) {
      const auto& index = cells_[id].index;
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

  void partitionConnected(CellList half) {
    for (const auto id : half) {
      component_remaining_[id] = true;
    }

    std::sort(half.begin(), half.end());
    std::vector<CellList> components;
    for (const auto seed : half) {
      if (component_remaining_[seed]) {
        components.push_back(grow(seed, component_remaining_, false));
      }
    }

    // Each component has consumed its flags before recursive splitting reuses them.
    for (auto& component : components) {
      partition(std::move(component));
    }
  }

  std::optional<SurfaceRegionPatch> finalize(const Candidate& candidate) const {
    SurfaceRegionPatch patch;
    patch.attrs.position = candidate.point_sum / candidate.point_count;
    patch.attrs.semantic_label = candidate.label;
    patch.attrs.num_support_points = candidate.point_count;
    patch.attrs.max_extent = config_.pure_final_place_size;
    patch.attrs.is_active = candidate.active;
    if (!candidate.geometry->footprint.fillAttributes(
            config_.connection_ellipse_scale_factor, patch.attrs)) {
      return std::nullopt;
    }

    for (const auto id : candidate.cells) {
      patch.cells.insert(patch.cells.end(), cells_[id].id);
    }

    for (const auto& cell : candidate.support) {
      patch.support.emplace_hint(patch.support.end(), cell.index, cell.height);
    }

    return patch;
  }
};

}  // namespace hydra
