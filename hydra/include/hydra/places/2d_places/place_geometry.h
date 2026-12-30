#pragma once

#include <spark_dsg/edge_attributes.h>
#include <spark_dsg/node_attributes.h>

#include <opencv2/core/types.hpp>
#include <optional>

namespace hydra {

//! Convex hull and rectangle measured in the input point frame.
struct SurfacePlaceGeometry {
  std::vector<Eigen::Vector3d> boundary;
  //! Indices of hull vertices in the original input vector.
  std::vector<size_t> hull_indices;
  cv::RotatedRect rectangle;
  //! Rectangle coordinates are relative to this XY origin.
  Eigen::Vector2d origin;

  Eigen::Matrix2d ellipseAxes(double scale) const;
  //! Preserve the observed centroid and support points; fail without changing attrs.
  bool fillAttributes(double ellipse_scale,
                      spark_dsg::Place2dNodeAttributes& attrs) const;
};

//! Measure a translated footprint without constructing its ellipse attributes.
std::optional<SurfacePlaceGeometry> measureSurfacePlace(
    const std::vector<Eigen::Vector3f>& points,
    const Eigen::Vector2d& frame_origin = Eigen::Vector2d::Zero());

//! Fit the XY footprint; preserve support points and leave attrs unchanged on failure.
bool fitSurfacePlace(const std::vector<Eigen::Vector3f>& points,
                     double ellipse_scale,
                     spark_dsg::Place2dNodeAttributes& attrs,
                     bool compute_centroid = true);

//! Fit a double-precision boundary while preserving the support centroid.
bool fitSurfacePlaceBoundary(const std::vector<Eigen::Vector3d>& boundary,
                             double ellipse_scale,
                             spark_dsg::Place2dNodeAttributes& attrs);

//! Longest XY rectangle side at float precision; zero for an empty boundary.
double surfacePlaceSize(const std::vector<Eigen::Vector3d>& boundary);

//! Check XY footprint contact and the difference in place heights.
bool surfacePlaceBoundariesIntersect(const spark_dsg::Place2dNodeAttributes& lhs,
                                     const spark_dsg::Place2dNodeAttributes& rhs,
                                     double max_height_difference);

bool shouldAddPlaceConnection(const spark_dsg::Place2dNodeAttributes& lhs,
                              const spark_dsg::Place2dNodeAttributes& rhs,
                              double overlap_threshold,
                              double max_height_difference,
                              spark_dsg::EdgeAttributes& edge);

}  // namespace hydra
