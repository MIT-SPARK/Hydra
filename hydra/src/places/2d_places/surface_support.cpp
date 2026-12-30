#include "hydra/places/2d_places/surface_support.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <opencv2/imgproc.hpp>
#include <set>
#include <stdexcept>

#include "hydra/places/2d_places/place_geometry.h"

namespace hydra {
namespace {

int64_t coordinate(double position, double width) {
  const auto value = std::floor(position / width);
  const auto lower = static_cast<double>(std::numeric_limits<int64_t>::min());
  if (!std::isfinite(value) || value < lower || value >= -lower) {
    throw std::invalid_argument("Surface support coordinate is out of range");
  }

  return static_cast<int64_t>(value);
}

}  // namespace

SurfaceCellIndex SurfaceCellIndex::fromPoint(const Eigen::Vector3f& point,
                                             double width) {
  if (!point.allFinite() || !std::isfinite(width) || width <= 0) {
    throw std::invalid_argument("Surface support requires finite points and cell size");
  }

  return {coordinate(point.y(), width), coordinate(point.x(), width)};
}

std::optional<SurfaceCellIndex> SurfaceCellIndex::offset(int row_delta,
                                                         int column_delta) const {
  const auto min = std::numeric_limits<int64_t>::min();
  const auto max = std::numeric_limits<int64_t>::max();
  if ((row_delta > 0 && row > max - row_delta) ||
      (row_delta < 0 && row < min - row_delta) ||
      (column_delta > 0 && column > max - column_delta) ||
      (column_delta < 0 && column < min - column_delta)) {
    return std::nullopt;
  }

  return SurfaceCellIndex{row + row_delta, column + column_delta};
}

SurfaceSupport rasterizeSurfaceSupport(const std::vector<Eigen::Vector3f>& points,
                                       double cell_size) {
  SurfaceSupport support;
  for (const auto& point : points) {
    const auto index = SurfaceCellIndex::fromPoint(point, cell_size);
    auto [cell, inserted] =
        support.try_emplace(index, SurfaceHeightRange{point.z(), point.z()});
    if (!inserted) {
      cell->second.min = std::min(cell->second.min, double(point.z()));
      cell->second.max = std::max(cell->second.max, double(point.z()));
    }
  }

  return support;
}

bool fitSurfaceSupport(const SurfaceSupport& support,
                       double cell_size,
                       double ellipse_scale,
                       spark_dsg::Place2dNodeAttributes& attrs) {
  if (support.empty() || !std::isfinite(cell_size) || cell_size <= 0) {
    return false;
  }

  const auto first = support.begin()->first;
  const Eigen::Vector3d origin(first.column * cell_size, first.row * cell_size, 0);
  std::vector<Eigen::Vector3f> corners;
  corners.reserve(4 * support.size());
  for (const auto& [index, height] : support) {
    const auto x = (double(index.column) - double(first.column)) * cell_size;
    const auto y = (double(index.row) - double(first.row)) * cell_size;
    const auto z = (height.min + height.max) / 2;
    corners.emplace_back(x, y, z);
    corners.emplace_back(x + cell_size, y, z);
    corners.emplace_back(x + cell_size, y + cell_size, z);
    corners.emplace_back(x, y + cell_size, z);
  }

  if (!fitSurfacePlace(corners, ellipse_scale, attrs, false)) {
    return false;
  }

  for (auto& point : attrs.boundary) {
    point += origin;
  }

  attrs.ellipse_centroid += origin;
  return true;
}

double surfaceSupportCoverage(const SurfaceSupport& support) {
  if (support.empty()) {
    return 0;
  }

  // Use cell coordinates relative to a nearby origin to retain float precision.
  const auto origin = support.begin()->first;
  std::vector<cv::Point2f> corners;
  corners.reserve(4 * support.size());
  for (const auto& [index, height] : support) {
    const auto x = double(index.column) - double(origin.column);
    const auto y = double(index.row) - double(origin.row);
    corners.emplace_back(x, y);
    corners.emplace_back(x + 1, y);
    corners.emplace_back(x + 1, y + 1);
    corners.emplace_back(x, y + 1);
  }

  std::vector<cv::Point2f> hull;
  cv::convexHull(corners, hull);
  const auto area = cv::contourArea(hull);
  return area > 0 ? std::min(1.0, support.size() / area) : 0;
}

bool connectedSurfaceSupport(const SurfaceSupport& support,
                             double max_height_difference) {
  if (support.empty()) {
    return false;
  }

  auto height = support.begin()->second;
  for (const auto& [index, range] : support) {
    height.min = std::min(height.min, range.min);
    height.max = std::max(height.max, range.max);
  }

  if (height.max - height.min > max_height_difference) {
    return false;
  }

  std::set<SurfaceCellIndex> reached{support.begin()->first};
  std::vector<SurfaceCellIndex> frontier{support.begin()->first};
  while (!frontier.empty()) {
    const auto index = frontier.back();
    frontier.pop_back();
    for (const auto delta : {SurfaceCellIndex{0, 1}, {0, -1}, {1, 0}, {-1, 0}}) {
      const auto neighbor = index.offset(delta.row, delta.column);
      if (neighbor && support.count(*neighbor) && reached.insert(*neighbor).second) {
        frontier.push_back(*neighbor);
      }
    }
  }

  return reached.size() == support.size();
}

bool adjacentSurfaceSupport(const SurfaceSupport& lhs,
                            const SurfaceSupport& rhs,
                            double max_height_difference) {
  if (lhs.size() > rhs.size()) {
    return adjacentSurfaceSupport(rhs, lhs, max_height_difference);
  }

  for (const auto& [index, height] : lhs) {
    for (const auto delta :
         {SurfaceCellIndex{0, 0}, {0, 1}, {0, -1}, {1, 0}, {-1, 0}}) {
      const auto neighbor = index.offset(delta.row, delta.column);
      if (!neighbor) {
        continue;
      }

      const auto found = rhs.find(*neighbor);
      if (found == rhs.end()) {
        continue;
      }

      const auto& other = found->second;
      const auto spread =
          std::max(height.max, other.max) - std::min(height.min, other.min);
      if (spread <= max_height_difference) {
        return true;
      }
    }
  }

  return false;
}

}  // namespace hydra
