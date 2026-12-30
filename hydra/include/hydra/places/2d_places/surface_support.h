#pragma once

#include <Eigen/Core>
#include <compare>
#include <cstdint>
#include <map>
#include <optional>
#include <span>
#include <vector>

#include "hydra/places/2d_places/place_geometry.h"

namespace hydra {

//! Global XY support cell; independent of mesh blocks and place boundaries.
struct SurfaceCellIndex {
  int64_t row;
  int64_t column;

  static SurfaceCellIndex fromPoint(const Eigen::Vector3f& point, double width);
  std::optional<SurfaceCellIndex> offset(int row_delta, int column_delta) const;
  auto operator<=>(const SurfaceCellIndex&) const = default;
};

struct SurfaceHeightRange {
  double min;
  double max;
};

struct SurfaceSupportCell {
  SurfaceCellIndex index;
  SurfaceHeightRange height;
};

using SurfaceSupport = std::map<SurfaceCellIndex, SurfaceHeightRange>;

//! Rasterize observed points without filling the footprint's unsupported interior.
SurfaceSupport rasterizeSurfaceSupport(const std::vector<Eigen::Vector3f>& points,
                                       double cell_size);

struct SurfaceSupportGeometry {
  SurfacePlaceGeometry footprint;
  //! Longest footprint side measured in the boundary frame.
  double extent;
  double coverage;
};

//! Measure sorted, unique cells without constructing ellipse attributes.
std::optional<SurfaceSupportGeometry> measureSurfaceSupport(
    std::span<const SurfaceSupportCell> support, double cell_size);

//! Fit occupied cell footprints while preserving the observed centroid.
bool fitSurfaceSupport(const SurfaceSupport& support,
                       double cell_size,
                       double ellipse_scale,
                       spark_dsg::Place2dNodeAttributes& attrs);

//! Check shared or edge-adjacent support with compatible observed heights.
bool adjacentSurfaceSupport(const SurfaceSupport& lhs,
                            const SurfaceSupport& rhs,
                            double max_height_difference);

}  // namespace hydra
