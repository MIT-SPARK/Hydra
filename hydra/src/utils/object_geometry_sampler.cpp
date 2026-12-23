#include "hydra/utils/object_geometry_sampler.h"

#include <config_utilities/config.h>
#include <config_utilities/validation.h>
#include <spatial_hash/hash.h>

#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

namespace hydra {
namespace {

struct VoxelCentroid {
  Eigen::Vector3d sum = Eigen::Vector3d::Zero();
  size_t count = 0;
  size_t first_vertex;
};

spatial_hash::IndexType voxelCoordinate(float position, double resolution) {
  const auto cell = std::floor(static_cast<double>(position) / resolution);
  const auto lower =
      static_cast<double>(std::numeric_limits<spatial_hash::IndexType>::lowest());
  const auto upper =
      static_cast<double>(std::numeric_limits<spatial_hash::IndexType>::max());
  if (!std::isfinite(cell) || cell < lower || cell > upper) {
    throw std::invalid_argument("Object geometry exceeds the voxel index range");
  }

  return static_cast<spatial_hash::IndexType>(cell);
}

void copyVertexFields(const spark_dsg::Mesh& source,
                      size_t from,
                      spark_dsg::Mesh& target,
                      size_t to) {
  if (source.has_colors) {
    target.setColor(to, source.color(from));
  }

  if (source.has_timestamps) {
    target.setTimestamp(to, source.timestamp(from));
  }

  if (source.has_labels) {
    target.setLabel(to, source.label(from));
  }

  if (source.has_first_seen_stamps) {
    target.setFirstSeenTimestamp(to, source.firstSeenTimestamp(from));
  }
}

}  // namespace

void declare_config(ObjectGeometrySampler::Config& config) {
  config::name("ObjectGeometrySampler::Config");
  config::field(config.resolution, "resolution", "m");
  config::check(config.resolution, config::GE, 0.0, "resolution");
  config::checkCondition(std::isfinite(config.resolution), "finite resolution");
}

ObjectGeometrySampler::ObjectGeometrySampler(const Config& config)
    : config_(config::checkValid(config)) {}

void ObjectGeometrySampler::apply(spark_dsg::Mesh& mesh) const {
  if (config_.resolution == 0) {
    return;
  }

  if (mesh.numFaces()) {
    throw std::invalid_argument("Object geometry sampling requires no faces");
  }

  spatial_hash::IndexHashMap<size_t> occupied;
  occupied.reserve(mesh.numVertices());
  std::vector<VoxelCentroid> centroids;
  for (size_t i = 0; i < mesh.numVertices(); ++i) {
    const auto& point = mesh.pos(i);
    const spatial_hash::Index key{voxelCoordinate(point.x(), config_.resolution),
                                  voxelCoordinate(point.y(), config_.resolution),
                                  voxelCoordinate(point.z(), config_.resolution)};
    const auto [iter, inserted] = occupied.emplace(key, centroids.size());
    if (inserted) {
      centroids.push_back({Eigen::Vector3d::Zero(), 0, i});
    }

    auto& centroid = centroids[iter->second];
    centroid.sum += point.cast<double>();
    ++centroid.count;
  }

  spark_dsg::Mesh sampled(mesh.has_colors,
                          mesh.has_timestamps,
                          mesh.has_labels,
                          mesh.has_first_seen_stamps);
  sampled.resizeVertices(centroids.size());
  for (size_t i = 0; i < centroids.size(); ++i) {
    const auto& centroid = centroids[i];
    sampled.setPos(i, (centroid.sum / centroid.count).cast<float>());
    copyVertexFields(mesh, centroid.first_vertex, sampled, i);
  }

  mesh = std::move(sampled);
}

}  // namespace hydra
