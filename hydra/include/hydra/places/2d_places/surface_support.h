#pragma once

#include <spark_dsg/node_attributes.h>

#include <Eigen/Core>
#include <compare>
#include <cstdint>
#include <map>
#include <optional>
#include <vector>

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

using SurfaceSupport = std::map<SurfaceCellIndex, SurfaceHeightRange>;

//! Rasterize observed points without filling the footprint's unsupported interior.
SurfaceSupport rasterizeSurfaceSupport(const std::vector<Eigen::Vector3f>& points,
                                       double cell_size);

//! Fit occupied cell footprints while preserving the observed centroid.
bool fitSurfaceSupport(const SurfaceSupport& support,
                       double cell_size,
                       double ellipse_scale,
                       spark_dsg::Place2dNodeAttributes& attrs);

//! Occupied cell area divided by convex hull area; zero for empty support.
double surfaceSupportCoverage(const SurfaceSupport& support);

//! Check connected support whose complete observed Z spread is bounded.
bool connectedSurfaceSupport(const SurfaceSupport& support,
                             double max_height_difference);

//! Check shared or edge-adjacent support with compatible observed heights.
bool adjacentSurfaceSupport(const SurfaceSupport& lhs,
                            const SurfaceSupport& rhs,
                            double max_height_difference);

}  // namespace hydra
