#include "hydra/places/2d_places/place_geometry.h"

#include <algorithm>
#include <boost/geometry/algorithms/correct.hpp>
#include <boost/geometry/algorithms/intersects.hpp>
#include <boost/geometry/geometries/point_xy.hpp>
#include <boost/geometry/geometries/polygon.hpp>
#include <cmath>
#include <opencv2/imgproc.hpp>

#include "hydra/places/2d_places/ellipsoid_math.h"

namespace hydra {
namespace {

using FootprintPolygon =
    boost::geometry::model::polygon<boost::geometry::model::d2::point_xy<double>>;

FootprintPolygon footprintPolygon(const std::vector<Eigen::Vector3d>& boundary,
                                  const Eigen::Vector3d& origin) {
  FootprintPolygon polygon;
  polygon.outer().reserve(boundary.size() + 1);
  for (const auto& point : boundary) {
    polygon.outer().emplace_back(point.x() - origin.x(), point.y() - origin.y());
  }

  boost::geometry::correct(polygon);
  return polygon;
}

cv::RotatedRect rectangle(const std::vector<Eigen::Vector3d>& boundary) {
  std::vector<cv::Point2f> points;
  points.reserve(boundary.size());
  const auto& origin = boundary.front();
  for (const auto& point : boundary) {
    points.emplace_back(point.x() - origin.x(), point.y() - origin.y());
  }

  return cv::minAreaRect(points);
}

template <typename Point>
std::optional<SurfacePlaceGeometry> measureGeometry(
    const std::vector<Point>& points,
    const Eigen::Vector2d& frame_origin = Eigen::Vector2d::Zero()) {
  if (points.size() < 3) {
    return std::nullopt;
  }

  SurfacePlaceGeometry geometry;
  geometry.origin = Eigen::Vector2d(points.front().x(), points.front().y());
  std::vector<cv::Point2f> projected;
  projected.reserve(points.size());
  for (const auto& point : points) {
    if (!point.allFinite()) {
      return std::nullopt;
    }

    projected.emplace_back(point.x() - geometry.origin.x(),
                           point.y() - geometry.origin.y());
  }

  geometry.rectangle = cv::minAreaRect(projected);
  if (geometry.rectangle.size.width <= 0 || geometry.rectangle.size.height <= 0) {
    return std::nullopt;
  }

  std::vector<int> hull;
  cv::convexHull(projected, hull);
  geometry.boundary.reserve(hull.size());
  geometry.hull_indices.reserve(hull.size());
  for (const auto index : hull) {
    Eigen::Vector3d point = points[index].template cast<double>();
    point.head<2>() += frame_origin;
    geometry.boundary.push_back(point);
    geometry.hull_indices.push_back(index);
  }

  geometry.origin += frame_origin;
  return geometry;
}

template <typename Point>
bool fitSurfaceGeometry(const std::vector<Point>& points,
                        double ellipse_scale,
                        spark_dsg::Place2dNodeAttributes& attrs,
                        bool compute_centroid) {
  const auto geometry = measureGeometry(points);
  if (!geometry) {
    return false;
  }

  spark_dsg::Place2dNodeAttributes fitted;
  fitted.position = attrs.position;
  if (compute_centroid) {
    fitted.position.setZero();
    for (const auto& point : points) {
      fitted.position += point.template cast<double>();
    }

    fitted.position /= points.size();
  }

  if (!geometry->fillAttributes(ellipse_scale, fitted)) {
    return false;
  }

  attrs.position = fitted.position;
  attrs.boundary = std::move(fitted.boundary);
  attrs.ellipse_centroid = fitted.ellipse_centroid;
  attrs.ellipse_matrix_compress = fitted.ellipse_matrix_compress;
  attrs.ellipse_matrix_expand = fitted.ellipse_matrix_expand;
  return true;
}

}  // namespace

Eigen::Matrix2d SurfacePlaceGeometry::ellipseAxes(double ellipse_scale) const {
  cv::Point2f corners[4];
  rectangle.points(corners);
  const auto first = corners[1] - corners[0];
  const auto second = corners[3] - corners[0];
  const auto scale = ellipse_scale / std::sqrt(2.0);
  Eigen::Matrix2d axes;
  axes << scale * first.x, scale * second.x, scale * first.y, scale * second.y;
  return axes;
}

bool SurfacePlaceGeometry::fillAttributes(
    double ellipse_scale, spark_dsg::Place2dNodeAttributes& attrs) const {
  if (!std::isfinite(ellipse_scale) || ellipse_scale <= 0 ||
      !attrs.position.allFinite()) {
    return false;
  }

  const auto expand = ellipseAxes(ellipse_scale);
  const auto determinant = expand.determinant();
  if (!expand.allFinite() || !std::isfinite(determinant) || determinant == 0) {
    return false;
  }

  const Eigen::Matrix2d inverse = expand.inverse();
  const Eigen::Matrix2d compress = inverse.transpose() * inverse;
  const auto compress_determinant = compress.determinant();
  if (!compress.allFinite() || !std::isfinite(compress_determinant) ||
      compress_determinant <= 0) {
    return false;
  }

  attrs.boundary = boundary;
  attrs.ellipse_matrix_expand = expand;
  attrs.ellipse_matrix_compress = compress;
  attrs.ellipse_centroid = Eigen::Vector3d(rectangle.center.x + origin.x(),
                                           rectangle.center.y + origin.y(),
                                           attrs.position.z());
  return true;
}

std::optional<SurfacePlaceGeometry> measureSurfacePlace(
    const std::vector<Eigen::Vector3f>& points, const Eigen::Vector2d& frame_origin) {
  return measureGeometry(points, frame_origin);
}

bool fitSurfacePlace(const std::vector<Eigen::Vector3f>& points,
                     double ellipse_scale,
                     spark_dsg::Place2dNodeAttributes& attrs,
                     bool compute_centroid) {
  return fitSurfaceGeometry(points, ellipse_scale, attrs, compute_centroid);
}

bool fitSurfacePlaceBoundary(const std::vector<Eigen::Vector3d>& boundary,
                             double ellipse_scale,
                             spark_dsg::Place2dNodeAttributes& attrs) {
  return fitSurfaceGeometry(boundary, ellipse_scale, attrs, false);
}

double surfacePlaceSize(const std::vector<Eigen::Vector3d>& boundary) {
  if (boundary.empty()) {
    return 0;
  }

  const auto rect = rectangle(boundary);
  return std::max(rect.size.width, rect.size.height);
}

bool surfacePlaceBoundariesIntersect(const spark_dsg::Place2dNodeAttributes& lhs,
                                     const spark_dsg::Place2dNodeAttributes& rhs,
                                     double max_height_difference) {
  if (lhs.boundary.size() < 3 || rhs.boundary.size() < 3 ||
      std::abs(lhs.position.z() - rhs.position.z()) >= max_height_difference) {
    return false;
  }

  const auto& origin = lhs.boundary.front();
  return boost::geometry::intersects(footprintPolygon(lhs.boundary, origin),
                                     footprintPolygon(rhs.boundary, origin));
}

bool shouldAddPlaceConnection(const spark_dsg::Place2dNodeAttributes& lhs,
                              const spark_dsg::Place2dNodeAttributes& rhs,
                              double overlap_threshold,
                              double max_height_difference,
                              spark_dsg::EdgeAttributes& edge) {
  if (std::abs(lhs.position.z() - rhs.position.z()) >= max_height_difference) {
    return false;
  }

  const Eigen::Vector2d distance =
      (lhs.ellipse_centroid - rhs.ellipse_centroid).head<2>().cwiseAbs();
  const Eigen::Vector2d reach = lhs.ellipse_matrix_expand.rowwise().norm() +
                                rhs.ellipse_matrix_expand.rowwise().norm();
  if (overlap_threshold >= 0 && (distance.array() > reach.array()).any()) {
    return false;
  }

  const auto overlap =
      ellipse::getEllipsoidTransverseOverlapDistance(lhs.ellipse_matrix_compress,
                                                     lhs.ellipse_centroid.head(2),
                                                     rhs.ellipse_matrix_compress,
                                                     rhs.ellipse_centroid.head(2));
  edge.weight = overlap;
  edge.weighted = true;
  return overlap > overlap_threshold;
}

}  // namespace hydra
