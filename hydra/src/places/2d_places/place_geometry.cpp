#include "hydra/places/2d_places/place_geometry.h"

#include <algorithm>
#include <cmath>
#include <opencv2/imgproc.hpp>

#include "hydra/places/2d_places/ellipsoid_math.h"

namespace hydra {
namespace {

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
  for (const auto& point : boundary) {
    points.emplace_back(point.x(), point.y());
  }

  return cv::minAreaRect(points);
}

}  // namespace

bool fitSurfacePlace(const std::vector<Eigen::Vector3f>& points,
                     double ellipse_scale,
                     spark_dsg::Place2dNodeAttributes& attrs,
                     bool compute_centroid) {
  if (points.size() < 3 || !std::isfinite(ellipse_scale) || ellipse_scale <= 0) {
    return false;
  }

  Eigen::Vector3d sum = Eigen::Vector3d::Zero();
  std::vector<cv::Point2f> projected;
  projected.reserve(points.size());
  for (const auto& point : points) {
    if (!point.allFinite()) {
      return false;
    }

    projected.emplace_back(point.x(), point.y());
    sum += point.cast<double>();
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
    fitted.boundary.push_back(points[index].cast<double>());
  }

  if (compute_centroid) {
    fitted.position = sum / points.size();
  }

  if (!fitEllipse(rect, ellipse_scale, fitted)) {
    return false;
  }

  attrs.position = fitted.position;
  attrs.boundary = std::move(fitted.boundary);
  attrs.ellipse_centroid = fitted.ellipse_centroid;
  attrs.ellipse_matrix_compress = fitted.ellipse_matrix_compress;
  attrs.ellipse_matrix_expand = fitted.ellipse_matrix_expand;

  return true;
}

bool clipSurfacePlace(const Eigen::Vector2d& min,
                      const Eigen::Vector2d& max,
                      double ellipse_scale,
                      spark_dsg::Place2dNodeAttributes& attrs) {
  auto boundary = attrs.boundary;
  for (int axis = 0; axis < 2; ++axis) {
    for (const bool lower : {true, false}) {
      if (boundary.empty()) {
        return false;
      }

      const auto limit = lower ? min[axis] : max[axis];
      const auto inside = [&](const auto& point) {
        return lower ? point[axis] >= limit : point[axis] <= limit;
      };
      std::vector<Eigen::Vector3d> clipped;
      auto previous = boundary.back();
      for (const auto& current : boundary) {
        if (inside(previous) != inside(current)) {
          const auto fraction =
              (limit - previous[axis]) / (current[axis] - previous[axis]);
          Eigen::Vector3d intersection = previous + fraction * (current - previous);
          intersection[axis] = limit;
          clipped.push_back(intersection);
        }

        if (inside(current)) {
          clipped.push_back(current);
        }

        previous = current;
      }

      boundary = std::move(clipped);
    }
  }

  std::vector<Eigen::Vector3f> points;
  points.reserve(boundary.size());
  for (const auto& point : boundary) {
    points.push_back(point.cast<float>());
  }

  return fitSurfacePlace(points, ellipse_scale, attrs);
}

double surfacePlaceSize(const std::vector<Eigen::Vector3d>& boundary) {
  if (boundary.empty()) {
    return 0;
  }

  const auto rect = rectangle(boundary);
  return std::max(rect.size.width, rect.size.height);
}

bool shouldAddPlaceConnection(const spark_dsg::Place2dNodeAttributes& lhs,
                              const spark_dsg::Place2dNodeAttributes& rhs,
                              double overlap_threshold,
                              double max_height_difference,
                              spark_dsg::EdgeAttributes& edge) {
  const auto overlap =
      ellipse::getEllipsoidTransverseOverlapDistance(lhs.ellipse_matrix_compress,
                                                     lhs.ellipse_centroid.head(2),
                                                     rhs.ellipse_matrix_compress,
                                                     rhs.ellipse_centroid.head(2));
  edge.weight = overlap;
  edge.weighted = true;
  return overlap > overlap_threshold &&
         std::abs(lhs.position.z() - rhs.position.z()) < max_height_difference;
}

}  // namespace hydra
