#pragma once

#include <optional>
#include <set>
#include <unordered_map>
#include <vector>

#include "hydra/frontend/surface_place_extractor.h"
#include "hydra/places/2d_places/surface_support.h"

namespace hydra {

//! Grow connected regions under size/height limits, then split unsupported hulls.
class SurfaceRegionGrowing {
 public:
  using Config = SurfacePlaceExtractor::Config;
  using CellMap = std::unordered_map<size_t, SurfaceRegionCell>;
  using Patches = std::vector<SurfaceRegionPatch>;

  //! Config must outlive this object; candidate IDs must exist in cells.
  SurfaceRegionGrowing(const Config& config,
                       const CellMap& cells,
                       const std::set<size_t>& candidates);

  Patches extract();

 private:
  using Flags = std::vector<bool>;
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
    Eigen::Vector3d point_sum = Eigen::Vector3d::Zero();
    size_t point_count = 0;
    uint32_t label;
    bool active = false;
    std::optional<SurfaceSupportGeometry> geometry;
  };

  void connectCells();
  CellList grow(size_t seed, Flags& pending, bool bounded);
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
  Flags remaining_;
  Flags component_remaining_;
  Flags queued_;
  CellList frontier_;
  std::vector<Candidate> patches_;
};

}  // namespace hydra
