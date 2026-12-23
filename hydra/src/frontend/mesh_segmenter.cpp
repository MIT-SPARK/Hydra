/* -----------------------------------------------------------------------------
 * Copyright 2022 Massachusetts Institute of Technology.
 * All Rights Reserved
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 *  1. Redistributions of source code must retain the above copyright notice,
 *     this list of conditions and the following disclaimer.
 *
 *  2. Redistributions in binary form must reproduce the above copyright notice,
 *     this list of conditions and the following disclaimer in the documentation
 *     and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 *
 * Research was sponsored by the United States Air Force Research Laboratory and
 * the United States Air Force Artificial Intelligence Accelerator and was
 * accomplished under Cooperative Agreement Number FA8750-19-2-1000. The views
 * and conclusions contained in this document are those of the authors and should
 * not be interpreted as representing the official policies, either expressed or
 * implied, of the United States Air Force or the U.S. Government. The U.S.
 * Government is authorized to reproduce and distribute reprints for Government
 * purposes notwithstanding any copyright notation herein.
 * -------------------------------------------------------------------------- */
#include "hydra/frontend/mesh_segmenter.h"

#include <config_utilities/config.h>
#include <config_utilities/types/enum.h>
#include <config_utilities/validation.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <deque>
#include <limits>
#include <numeric>

#include "hydra/utils/mesh_utilities.h"
#include "hydra/utils/nearest_neighbor_utilities.h"
#include "hydra/utils/timing_utilities.h"

namespace hydra {
namespace {

struct OptionalVolumeConversion {
  static YAML::Node toIntermediate(const std::optional<double>& value, std::string&) {
    return value ? YAML::Node(*value) : YAML::Node();
  }

  static void fromIntermediate(const YAML::Node& value,
                               std::optional<double>& result,
                               std::string& error) {
    if (value.IsNull()) {
      result.reset();
      return;
    }

    try {
      result = value.as<double>();
    } catch (const YAML::Exception& e) {
      error = e.what();
    }
  }
};

using spark_dsg::BoundingBox;
using spark_dsg::Mesh;
using spark_dsg::NodeId;
using spark_dsg::ObjectNodeAttributes;
using spark_dsg::SceneGraph;
using ComponentId = size_t;

struct BlockComponent {
  uint32_t label;
  std::vector<Eigen::Vector3f> points;
  std::unique_ptr<PointNeighborSearch> search;
  std::set<ComponentId> neighbors;
  std::optional<NodeId> object_id;
};

struct TrackedObject {
  uint32_t label;
  std::set<ComponentId> components;
  std::vector<Eigen::Vector3f> archived_points;
  ObjectNodeAttributes attrs;
  size_t support_points = 0;
  bool published = false;
};

struct ObjectChanges {
  std::set<NodeId> changed;
  std::map<NodeId, ObjectNodeAttributes> finalized;
};

struct ObjectUpdate {
  NodeId id;
  std::unique_ptr<ObjectNodeAttributes> attrs;

  void apply(const std::string& layer, SceneGraph& graph) {
    const auto node = graph.findNode(id);
    if (attrs->is_active || !node) {
      graph.addOrUpdateNode(layer, id, std::move(attrs));
      return;
    }

    auto& target = node->attributes<ObjectNodeAttributes>();
    target.position = attrs->position;
    target.bounding_box = attrs->bounding_box;
    target.mesh = std::move(attrs->mesh);
    target.last_update_time_ns = attrs->last_update_time_ns;
    target.is_active = false;
  }
};

bool connected(const BlockComponent& lhs, const BlockComponent& rhs, double tolerance) {
  if (lhs.label != rhs.label) {
    return false;
  }

  const auto& smaller = lhs.points.size() < rhs.points.size() ? lhs : rhs;
  const auto& larger = lhs.points.size() < rhs.points.size() ? rhs : lhs;
  const auto radius_squared = static_cast<float>(tolerance * tolerance);
  for (const auto& point : smaller.points) {
    float distance;
    size_t index;
    if (larger.search->search(point, distance, index) && distance <= radius_squared) {
      return true;
    }
  }

  return false;
}

struct AxisAlignedBounds {
  explicit AxisAlignedBounds(const BoundingBox& box) {
    for (const auto& corner : box.corners()) {
      min = min.cwiseMin(corner);
      max = max.cwiseMax(corner);
    }
  }

  Eigen::Vector3f min =
      Eigen::Vector3f::Constant(std::numeric_limits<float>::infinity());
  Eigen::Vector3f max = -min;
};

template <typename Score>
struct ObjectMatch {
  Score score;
  size_t detection_index;
  NodeId object_id;

  bool operator<(const ObjectMatch& other) const {
    if (score != other.score) {
      return score < other.score;
    }

    if (detection_index != other.detection_index) {
      return detection_index < other.detection_index;
    }

    return object_id < other.object_id;
  }
};

double overlapScore(const BoundingBox& lhs, const BoundingBox& rhs) {
  const AxisAlignedBounds left(lhs);
  const AxisAlignedBounds right(rhs);
  double score = 1;
  for (int axis = 0; axis < 3; ++axis) {
    if (left.min[axis] > right.max[axis] || right.min[axis] > left.max[axis]) {
      return 0;
    }

    const auto lower = std::max(left.min[axis], right.min[axis]);
    const auto upper = std::min(left.max[axis], right.max[axis]);
    const auto overlap = std::max(0.0f, upper - lower);
    const auto span = std::max(left.max[axis], right.max[axis]) -
                      std::min(left.min[axis], right.min[axis]);
    if (span == 0) {
      // Coincident zero-width intervals do not reduce the overlap score.
      continue;
    }

    score *= static_cast<double>(overlap) / span;
  }

  return score;
}

void appendUnique(const std::vector<Eigen::Vector3f>& points,
                  uint32_t label,
                  MeshVertexSet& seen,
                  Mesh& mesh) {
  for (const auto& point : points) {
    if (seen.insert({point.x(), point.y(), point.z(), label}).second) {
      mesh.points.push_back(point);
    }
  }
}

void storeObjectGeometry(Mesh geometry,
                         ObjectNodeAttributes& attrs,
                         BoundingBox::Type type,
                         const ObjectGeometrySampler& sampler) {
  std::vector<size_t> indices(geometry.numVertices());
  std::iota(indices.begin(), indices.end(), 0);
  updateObjectGeometry(geometry, attrs, &indices, type);
  sampler.apply(geometry);
  for (auto& point : geometry.points) {
    point = attrs.bounding_box.pointToBoxFrame(point);
  }

  attrs.mesh = std::move(geometry);
}

struct SinkOutput {
  Mesh mesh;
  LabelIndices indices;
  MeshSegmenter::LabelClusters clusters;

  void add(const TrackedObject& object) {
    auto& cluster = clusters[object.label].emplace_back();
    cluster.centroid = object.attrs.position;
    for (const auto& point : object.attrs.mesh.points) {
      const auto index = mesh.numVertices();
      mesh.resizeVertices(index + 1);
      mesh.setPos(index, object.attrs.bounding_box.pointToWorldFrame(point));
      mesh.setLabel(index, object.label);
      mesh.setColor(index, spark_dsg::Color(255, 255, 255));
      indices[object.label].push_back(index);
      cluster.indices.push_back(index);
    }
  }
};

}  // namespace

void declare_config(MeshSegmenter::Config& config) {
  using namespace config;
  name("MeshSegmenterConfig");
  base<VerbosityConfig>(config);
  field(config.layer_id, "layer_id");
  field(config.cluster_tolerance, "cluster_tolerance", "m");
  field(config.min_cluster_size, "min_cluster_size");
  check(config.cluster_tolerance, GT, 0.0, "cluster_tolerance");
  check(config.min_cluster_size, GT, 0, "min_cluster_size");
  checkCondition(std::isfinite(config.cluster_tolerance), "finite cluster tolerance");
  enum_field(config.bounding_box_type,
             "bounding_box_type",
             {{BoundingBox::Type::INVALID, "INVALID"},
              {BoundingBox::Type::AABB, "AABB"},
              {BoundingBox::Type::OBB, "OBB"},
              {BoundingBox::Type::RAABB, "RAABB"}});
  field<OptionalVolumeConversion>(config.max_object_volume, "max_object_volume", "m^3");
  checkCondition(
      !config.max_object_volume ||
          (std::isfinite(*config.max_object_volume) && *config.max_object_volume > 0),
      "max_object_volume must be positive and finite when set");
  field(config.geometry_sampling, "geometry_sampling");
  field(config.timer_namespace, "timer_namespace");
  field(config.sinks, "sinks");
}

struct MeshSegmenter::Impl {
  explicit Impl(const Config& config,
                const std::set<uint32_t>& labels,
                const RobotConfig& robot)
      : config(config),
        labels(labels),
        sinks(Sink::instantiate(config.sinks, robot)),
        geometry_sampler(config.geometry_sampling) {}

  const Config& config;
  std::set<uint32_t> labels;
  Sink::List sinks;
  ObjectGeometrySampler geometry_sampler;
  Stats stats;
  ComponentId next_component = 0;
  spark_dsg::NodeSymbol next_node{'O', 0};
  spatial_hash::IndexHashMap<std::vector<ComponentId>> blocks;
  std::map<ComponentId, BlockComponent> components;
  std::map<NodeId, TrackedObject> objects;
  std::set<NodeId> dirty_objects;
  std::set<ComponentId> component_seeds;

  void removeComponent(ComponentId id, bool archive) {
    auto& component = components.at(id);
    if (component.object_id) {
      const auto object_id = *component.object_id;
      dirty_objects.insert(object_id);
      auto& object = objects.at(object_id);
      object.components.erase(id);
      if (archive) {
        object.archived_points.insert(object.archived_points.end(),
                                      component.points.begin(),
                                      component.points.end());
      }
    }

    for (const auto neighbor : component.neighbors) {
      component_seeds.insert(neighbor);
      components.at(neighbor).neighbors.erase(id);
    }

    component_seeds.erase(id);
    components.erase(id);
  }

  void removeBlock(const BlockIndex& index, bool archive) {
    const auto iter = blocks.find(index);
    if (iter == blocks.end()) {
      return;
    }

    for (const auto id : iter->second) {
      removeComponent(id, archive);
    }

    blocks.erase(iter);
  }

  void clusterBlock(const MeshBlock& block) {
    MeshVertexSet seen;
    seen.reserve(block.numVertices());
    const auto selected = selectMeshVertices(block, labels, seen);
    auto& ids = blocks[block.index];
    // Include the threshold in nanoflann's strict squared-radius search.
    const auto squared_tolerance = config.cluster_tolerance * config.cluster_tolerance;
    const auto radius_squared = std::nextafter(static_cast<float>(squared_tolerance),
                                               std::numeric_limits<float>::infinity());
    for (const auto& [label, indices] : selected) {
      std::vector<Eigen::Vector3f> points;
      points.reserve(indices.size());
      for (const auto index : indices) {
        points.push_back(block.pos(index));
      }

      for (const auto& cluster : getConnectedComponents(points, radius_squared)) {
        const auto id = next_component;
        ++next_component;
        auto& component = components[id];
        component.label = label;
        component.points.reserve(cluster.size());
        for (const auto index : cluster) {
          component.points.push_back(points[index]);
        }

        component.search = std::make_unique<PointNeighborSearch>(component.points);
        ids.push_back(id);
        component_seeds.insert(id);
      }
    }
  }

  void connectComponents(const std::vector<ComponentId>& current,
                         const std::vector<ComponentId>& adjacent) {
    for (const auto id : current) {
      auto& component = components.at(id);
      for (const auto other : adjacent) {
        auto& candidate = components.at(other);
        if (connected(component, candidate, config.cluster_tolerance)) {
          component.neighbors.insert(other);
          candidate.neighbors.insert(id);
        }
      }
    }
  }

  void connectBlock(const MeshBlock& block) {
    const auto& ids = blocks.at(block.index);
    // Marching-cubes blocks can extend one voxel beyond their owning block.
    const int radius = 1 + std::ceil(config.cluster_tolerance / block.block_size);
    for (int x = -radius; x <= radius; ++x) {
      for (int y = -radius; y <= radius; ++y) {
        for (int z = -radius; z <= radius; ++z) {
          const BlockIndex index = block.index + BlockIndex(x, y, z);
          const auto neighbor = blocks.find(index);
          if (index == block.index || neighbor == blocks.end()) {
            continue;
          }

          connectComponents(ids, neighbor->second);
        }
      }
    }
  }

  void replaceBlock(const MeshBlock& block) {
    removeBlock(block.index, false);
    clusterBlock(block);
    connectBlock(block);
    ++stats.blocks_reclustered;
  }

  struct Detection {
    uint32_t label;
    std::set<ComponentId> components;
    std::map<NodeId, size_t> support;
    Mesh mesh{false, false, false, false};
    ObjectNodeAttributes attrs;
    std::optional<NodeId> match;
  };

  Detection collectDetection(ComponentId seed, std::set<ComponentId>& visited) {
    Detection detection;
    detection.label = components.at(seed).label;
    MeshVertexSet seen;
    std::deque<ComponentId> queue{seed};
    while (!queue.empty()) {
      const auto id = queue.front();
      queue.pop_front();
      const auto& component = components.at(id);
      detection.components.insert(id);
      appendUnique(component.points, detection.label, seen, detection.mesh);
      if (component.object_id) {
        detection.support[*component.object_id] += component.points.size();
        dirty_objects.insert(*component.object_id);
      }

      for (const auto neighbor : component.neighbors) {
        ++stats.connections_visited;
        if (visited.insert(neighbor).second) {
          queue.push_back(neighbor);
        }
      }
    }

    std::vector<size_t> indices(detection.mesh.numVertices());
    std::iota(indices.begin(), indices.end(), 0);
    updateObjectGeometry(
        detection.mesh, detection.attrs, &indices, config.bounding_box_type);
    return detection;
  }

  std::vector<Detection> buildDetections() {
    for (const auto id : dirty_objects) {
      const auto& remaining = objects.at(id).components;
      component_seeds.insert(remaining.begin(), remaining.end());
    }

    std::set<ComponentId> visited;
    std::vector<Detection> result;
    for (const auto seed : component_seeds) {
      if (components.count(seed) && visited.insert(seed).second) {
        result.push_back(collectDetection(seed, visited));
      }
    }

    component_seeds.clear();
    return result;
  }

  template <typename Score>
  void assignMatches(std::vector<ObjectMatch<Score>>& matches,
                     std::vector<Detection>& candidates,
                     std::set<NodeId>& assigned) const {
    std::sort(matches.rbegin(), matches.rend());
    for (const auto& match : matches) {
      auto& candidate = candidates[match.detection_index];
      if (!candidate.match && assigned.insert(match.object_id).second) {
        candidate.match = match.object_id;
      }
    }
  }

  void matchUnchangedSupport(std::vector<Detection>& candidates,
                             std::set<NodeId>& assigned) const {
    // The child with the most unchanged support wins an old ID globally.
    std::vector<ObjectMatch<size_t>> matches;
    for (size_t i = 0; i < candidates.size(); ++i) {
      for (const auto& [id, support] : candidates[i].support) {
        matches.push_back({support, i, id});
      }
    }

    assignMatches(matches, candidates, assigned);
  }

  void matchSpatialOverlap(std::vector<Detection>& candidates,
                           std::set<NodeId>& assigned) const {
    // Match fully replaced support globally by same-label spatial overlap.
    std::vector<ObjectMatch<double>> matches;
    for (size_t i = 0; i < candidates.size(); ++i) {
      const auto& candidate = candidates[i];
      if (candidate.match) {
        continue;
      }

      for (const auto id : dirty_objects) {
        const auto& old = objects.at(id);
        if (assigned.count(id) || old.label != candidate.label) {
          continue;
        }

        const auto score =
            overlapScore(old.attrs.bounding_box, candidate.attrs.bounding_box);
        if (score > 0) {
          matches.push_back({score, i, id});
        }
      }
    }

    assignMatches(matches, candidates, assigned);
  }

  std::set<NodeId> associateDetections(std::vector<Detection>& candidates) const {
    std::set<NodeId> assigned;
    matchUnchangedSupport(candidates, assigned);
    matchSpatialOverlap(candidates, assigned);
    return assigned;
  }

  auto takeArchivedSupport(const Detection& candidate,
                           NodeId id,
                           const std::set<NodeId>& assigned)
      -> std::vector<Eigen::Vector3f> {
    std::vector<Eigen::Vector3f> archived_points;
    if (candidate.match) {
      archived_points = std::move(objects.at(id).archived_points);
    }

    // Preserve the archived contribution of merged active objects once.
    for (const auto& [old_id, support] : candidate.support) {
      if (old_id == id || assigned.count(old_id)) {
        continue;
      }

      auto& previous = objects.at(old_id).archived_points;
      archived_points.insert(archived_points.end(), previous.begin(), previous.end());
      previous.clear();
    }

    return archived_points;
  }

  TrackedObject makeObject(Detection& candidate,
                           NodeId id,
                           const std::set<NodeId>& assigned,
                           uint64_t stamp) {
    TrackedObject object;
    object.label = candidate.label;
    object.components = std::move(candidate.components);
    object.archived_points = takeArchivedSupport(candidate, id, assigned);
    MeshVertexSet seen;
    seen.reserve(candidate.mesh.numVertices() + object.archived_points.size());
    for (const auto& point : candidate.mesh.points) {
      seen.insert({point.x(), point.y(), point.z(), candidate.label});
    }

    appendUnique(object.archived_points, object.label, seen, candidate.mesh);
    object.support_points = candidate.mesh.numVertices();
    storeObjectGeometry(std::move(candidate.mesh),
                        object.attrs,
                        config.bounding_box_type,
                        geometry_sampler);
    object.attrs.semantic_label = object.label;
    object.attrs.last_update_time_ns = stamp;
    object.attrs.is_active = true;
    for (const auto component : object.components) {
      components.at(component).object_id = id;
    }

    return object;
  }

  void finalize(uint64_t stamp,
                const std::map<NodeId, TrackedObject>& updated,
                ObjectChanges& changes) {
    for (const auto id : dirty_objects) {
      auto& old = objects.at(id);
      const bool fully_archived =
          old.components.empty() && !old.archived_points.empty();
      if (!updated.count(id) && fully_archived && old.published) {
        Mesh geometry(false, false, false, false);
        MeshVertexSet seen;
        appendUnique(old.archived_points, old.label, seen, geometry);
        storeObjectGeometry(
            std::move(geometry), old.attrs, config.bounding_box_type, geometry_sampler);
        old.attrs.is_active = false;
        old.attrs.last_update_time_ns = stamp;
        changes.finalized.emplace(id, std::move(old.attrs));
      }

      if (old.published) {
        changes.changed.insert(id);
      }

      objects.erase(id);
    }
  }

  void publishSinks(uint64_t stamp) const {
    if (sinks.empty()) {
      return;
    }

    SinkOutput output;
    for (const auto& [id, object] : objects) {
      if (!object.published) {
        continue;
      }

      output.add(object);
    }

    Sink::callAll(sinks, stamp, output.mesh, output.indices, output.clusters);
  }

  bool meetsSizeCriteria(const TrackedObject& object) const {
    if (object.support_points < config.min_cluster_size) {
      return false;
    }

    return !config.max_object_volume ||
           object.attrs.bounding_box.volume() <= *config.max_object_volume;
  }

  void updateObjects(uint64_t stamp, ObjectChanges& changes) {
    if (component_seeds.empty() && dirty_objects.empty()) {
      return;
    }

    auto candidates = buildDetections();
    const auto assigned = associateDetections(candidates);
    std::map<NodeId, TrackedObject> updated;
    for (auto& candidate : candidates) {
      const auto id = candidate.match.value_or(next_node);
      if (!candidate.match) {
        ++next_node;
      }

      auto object = makeObject(candidate, id, assigned, stamp);
      object.published = meetsSizeCriteria(object);
      if (object.published) {
        changes.changed.insert(id);
      }

      updated.emplace(id, std::move(object));
    }

    finalize(stamp, updated, changes);
    objects.merge(updated);
    dirty_objects.clear();
  }

  ObjectChanges computeChanges(const ActiveWindowOutput& msg) {
    stats = {};
    const auto& mesh = msg.map().getMeshLayer();
    for (const auto& block : mesh) {
      replaceBlock(block);
    }

    ObjectChanges changes;
    if (mesh.numBlocks() && !msg.archived.empty()) {
      // Associate final mesh observations before retiring their blocks.
      updateObjects(msg.timestamp_ns, changes);
    }

    for (const auto& index : msg.archived) {
      removeBlock(index, true);
    }

    updateObjects(msg.timestamp_ns, changes);
    return changes;
  }

  void applyChanges(ObjectChanges& changes, SharedDsgInfo& dsg) const {
    std::vector<ObjectUpdate> updated;
    std::vector<NodeId> removed;
    for (const auto id : changes.changed) {
      const auto archived = changes.finalized.find(id);
      const auto active = objects.find(id);
      if (archived != changes.finalized.end()) {
        updated.push_back(
            {id, std::make_unique<ObjectNodeAttributes>(std::move(archived->second))});
      } else if (active != objects.end() && active->second.published) {
        updated.push_back(
            {id, std::make_unique<ObjectNodeAttributes>(active->second.attrs)});
      } else {
        removed.push_back(id);
      }
    }

    if (updated.empty() && removed.empty()) {
      return;
    }

    std::lock_guard<std::mutex> lock(dsg.mutex);
    for (const auto id : removed) {
      dsg.graph->removeNode(id);
    }

    for (auto& update : updated) {
      update.apply(config.layer_id, *dsg.graph);
    }
  }
};

MeshSegmenter::MeshSegmenter(const Config& config,
                             const std::set<uint32_t>& labels,
                             const RobotConfig& robot)
    : config(config::checkValid(config)),
      impl_(std::make_unique<Impl>(this->config, labels, robot)) {}

MeshSegmenter::~MeshSegmenter() = default;

void MeshSegmenter::call(const ActiveWindowOutput& msg,
                         SharedDsgInfo& dsg,
                         FrontendOutput&,
                         const VolumetricWindow*) {
  timing::ScopedTimer timer(config.timer_namespace, msg.timestamp_ns);
  auto changes = impl_->computeChanges(msg);
  impl_->applyChanges(changes, dsg);
  impl_->publishSinks(msg.timestamp_ns);
}

void MeshSegmenter::addSink(const Sink::Ptr& sink) {
  if (sink) {
    impl_->sinks.push_back(sink);
  }
}

std::unordered_set<spark_dsg::NodeId> MeshSegmenter::getActiveNodes() const {
  std::unordered_set<spark_dsg::NodeId> result;
  for (const auto& [id, object] : impl_->objects) {
    if (object.published) {
      result.insert(id);
    }
  }

  return result;
}

const MeshSegmenter::Stats& MeshSegmenter::stats() const { return impl_->stats; }

}  // namespace hydra
