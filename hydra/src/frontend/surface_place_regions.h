#pragma once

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
  //! Sum of points; update whenever points change.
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
    explicit GrowthBounds(const WorkingCell& seed);

    Eigen::Vector2d min;
    Eigen::Vector2d max;
    SurfaceHeightRange height;

    bool include(const WorkingCell& cell, const Config& config);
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
                       const std::set<size_t>& candidates);

  std::vector<SurfaceRegionPatch> extract();

 private:
  void connectCells();
  CellList grow(size_t seed, std::vector<bool>& available, bool bounded);
  Candidate fit(CellList ids) const;
  bool valid(const Candidate& candidate) const;
  void partition(CellList ids);
  std::vector<size_t> neighboringPatches(
      const Candidate& patch, const std::vector<std::optional<size_t>>& owners) const;
  void repairSmallPatches();
  void split(const Candidate& candidate);
  void partitionConnected(CellList half);
  std::optional<SurfaceRegionPatch> finalize(const Candidate& candidate) const;

  const Config& config_;
  std::vector<WorkingCell> cells_;
  CellList neighbors_;
  std::vector<bool> remaining_;
  std::vector<bool> component_remaining_;
  std::vector<bool> queued_;
  CellList frontier_;
  std::vector<Candidate> patches_;
};

}  // namespace hydra
