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

bool fitEllipse(const cv::RotatedRect& rect,
                double ellipse_scale,
                spark_dsg::Place2dNodeAttributes& attrs) {
  cv::Point2f corners[4];
  rect.points(corners);
  const auto ray1 = corners[1] - corners[0];
  const auto ray2 = corners[3] - corners[0];
  const auto scale = ellipse_scale / std::sqrt(2.0);
  auto& expand = attrs.ellipse_matrix_expand;
  expand << scale * ray1.x, scale * ray2.x, scale * ray1.y, scale * ray2.y;
  const auto determinant = expand.determinant();
  if (!expand.allFinite() || !std::isfinite(determinant) || determinant == 0) {
    return false;
  }

  const Eigen::Matrix2d inverse = expand.inverse();
  attrs.ellipse_matrix_compress = inverse.transpose() * inverse;
  attrs.ellipse_centroid =
      Eigen::Vector3d(rect.center.x, rect.center.y, attrs.position.z());
  const auto compress_determinant = attrs.ellipse_matrix_compress.determinant();
  if (!attrs.position.allFinite() || !attrs.ellipse_matrix_compress.allFinite() ||
      !std::isfinite(compress_determinant) || compress_determinant <= 0) {
    return false;
  }

  return true;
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
bool fitSurfaceGeometry(const std::vector<Point>& points,
                        double ellipse_scale,
                        spark_dsg::Place2dNodeAttributes& attrs,
                        bool compute_centroid) {
  if (points.size() < 3 || !std::isfinite(ellipse_scale) || ellipse_scale <= 0) {
    return false;
  }

  const Eigen::Vector2d origin(points.front().x(), points.front().y());
  Eigen::Vector3d sum = Eigen::Vector3d::Zero();
  std::vector<cv::Point2f> projected;
  projected.reserve(points.size());
  for (const auto& point : points) {
    if (!point.allFinite()) {
      return false;
    }

    projected.emplace_back(point.x() - origin.x(), point.y() - origin.y());
    sum += point.template cast<double>();
  }

  const auto rect = cv::minAreaRect(projected);
  if (rect.size.width <= 0 || rect.size.height <= 0) {
    return false;
  }

  spark_dsg::Place2dNodeAttributes fitted;
  fitted.position = attrs.position;
  std::vector<int> hull;
  cv::convexHull(projected, hull);
  for (const auto index : hull) {
    fitted.boundary.push_back(points[index].template cast<double>());
  }

  if (compute_centroid) {
    fitted.position = sum / points.size();
  }

  if (!fitEllipse(rect, ellipse_scale, fitted)) {
    return false;
  }

  fitted.ellipse_centroid.head<2>() += origin;
  attrs.position = fitted.position;
  attrs.boundary = std::move(fitted.boundary);
  attrs.ellipse_centroid = fitted.ellipse_centroid;
  attrs.ellipse_matrix_compress = fitted.ellipse_matrix_compress;
  attrs.ellipse_matrix_expand = fitted.ellipse_matrix_expand;

  return true;
}

}  // namespace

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
