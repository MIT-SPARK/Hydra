#include "hydra/places/2d_places/surface_support.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <opencv2/imgproc.hpp>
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

std::optional<SurfaceSupportGeometry> measureSurfaceSupport(
    std::span<const SurfaceSupportCell> support, double cell_size) {
  if (support.empty() || !std::isfinite(cell_size) || cell_size <= 0) {
    return std::nullopt;
  }

  const auto first = support.front().index;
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

  auto geometry = measureSurfacePlace(corners, origin.head<2>());
  if (!geometry) {
    return std::nullopt;
  }

  // Recover grid coordinates through hull indices, preserving integer-cell areas.
  constexpr SurfaceCellIndex offsets[]{{0, 0}, {0, 1}, {1, 1}, {1, 0}};
  std::vector<cv::Point2f> hull;
  hull.reserve(geometry->hull_indices.size());
  for (const auto index : geometry->hull_indices) {
    const auto& cell = support[index / 4].index;
    const auto offset = offsets[index % 4];
    hull.emplace_back(double(cell.column) - double(first.column) + offset.column,
                      double(cell.row) - double(first.row) + offset.row);
  }

  const auto area = cv::contourArea(hull);
  if (area <= 0) {
    return std::nullopt;
  }

  // Boundary-frame sizing preserves decisions at the configured size limit.
  const auto extent = surfacePlaceSize(geometry->boundary);
  return SurfaceSupportGeometry{
      std::move(*geometry), extent, std::min(1.0, support.size() / area)};
}

bool fitSurfaceSupport(const SurfaceSupport& support,
                       double cell_size,
                       double ellipse_scale,
                       spark_dsg::Place2dNodeAttributes& attrs) {
  std::vector<SurfaceSupportCell> cells;
  cells.reserve(support.size());
  for (const auto& [index, height] : support) {
    cells.push_back({index, height});
  }

  const auto geometry = measureSurfaceSupport(cells, cell_size);
  return geometry && geometry->footprint.fillAttributes(ellipse_scale, attrs);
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
