#pragma once

#include <spark_dsg/edge_attributes.h>
#include <spark_dsg/node_attributes.h>

namespace hydra {

//! Fit the XY footprint; preserve support points and leave attrs unchanged on failure.
bool fitSurfacePlace(const std::vector<Eigen::Vector3f>& points,
                     double ellipse_scale,
                     spark_dsg::Place2dNodeAttributes& attrs,
                     bool compute_centroid = true);

bool clipSurfacePlace(const Eigen::Vector2d& min,
                      const Eigen::Vector2d& max,
                      double ellipse_scale,
                      spark_dsg::Place2dNodeAttributes& attrs);

//! Longest side of the minimum-area XY rectangle; zero for an empty boundary.
double surfacePlaceSize(const std::vector<Eigen::Vector3d>& boundary);

bool shouldAddPlaceConnection(const spark_dsg::Place2dNodeAttributes& lhs,
                              const spark_dsg::Place2dNodeAttributes& rhs,
                              double overlap_threshold,
                              double max_height_difference,
                              spark_dsg::EdgeAttributes& edge);

}  // namespace hydra
