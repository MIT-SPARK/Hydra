#include "hydra/backend/updates/update_mesh_objects_functor.h"

#include <config_utilities/config.h>
#include <config_utilities/types/enum.h>
#include <config_utilities/validation.h>
#include <spark_dsg/node_attributes.h>
#include <spark_dsg/scene_graph.h>

#include <numeric>
#include <set>
#include <unordered_set>

#include "hydra/backend/association_strategies.h"
#include "hydra/utils/mesh_utilities.h"

namespace hydra {
namespace {

using spark_dsg::Mesh;
using spark_dsg::ObjectNodeAttributes;
using spark_dsg::SceneGraphNode;

struct VertexPosition {
  float x;
  float y;
  float z;

  bool operator<(const VertexPosition& other) const {
    if (x != other.x) {
      return x < other.x;
    }

    if (y != other.y) {
      return y < other.y;
    }

    return z < other.z;
  }
};

const auto registration =
    config::RegistrationWithConfig<UpdateFunctor,
                                   UpdateMeshObjectsFunctor,
                                   UpdateMeshObjectsFunctor::Config>(
        "UpdateMeshObjectsFunctor");

const ObjectNodeAttributes* getMeshObject(const SceneGraphNode& node) {
  const auto attrs = node.tryAttributes<ObjectNodeAttributes>();
  if (!attrs || !attrs->mesh_connections.empty() || !attrs->mesh.numVertices() ||
      attrs->mesh.numFaces()) {
    return nullptr;
  }

  return attrs;
}

bool canMatchMeshObjects(const SceneGraphNode& lhs, const SceneGraphNode& rhs) {
  const auto from = getMeshObject(lhs);
  const auto to = getMeshObject(rhs);
  if (!from || !to) {
    return false;
  }

  return from->mesh.has_colors == to->mesh.has_colors &&
         from->mesh.has_timestamps == to->mesh.has_timestamps &&
         from->mesh.has_labels == to->mesh.has_labels &&
         from->mesh.has_first_seen_stamps == to->mesh.has_first_seen_stamps;
}

}  // namespace

UpdateMeshObjectsFunctor::Config::Config() {
  log_name = "update_mesh_objects";
  layer = spark_dsg::DsgLayers::OBJECTS;
  merge_proposer.strategy = association::SemanticNearestNode::Config{};
  matcher = CentroidBBoxMatcher::Config{};
}

void declare_config(UpdateMeshObjectsFunctor::Config& config) {
  config::name("UpdateMeshObjectsFunctor::Config");
  config::base<GenericUpdateFunctor::Config>(config);
  config::field(config.geometry_sampling, "geometry_sampling");
  config::enum_field(config.bounding_box_type,
                     "bounding_box_type",
                     {{spark_dsg::BoundingBox::Type::AABB, "AABB"},
                      {spark_dsg::BoundingBox::Type::RAABB, "RAABB"}});
}

UpdateMeshObjectsFunctor::UpdateMeshObjectsFunctor(const Config& config)
    : GenericUpdateFunctor(config::checkValid(config), canMatchMeshObjects),
      bounding_box_type_(config.bounding_box_type),
      geometry_sampler_(config.geometry_sampling) {}

auto UpdateMeshObjectsFunctor::mergeAttributes(const Graph& unmerged,
                                               const MergeIds& nodes) const -> AttrPtr {
  if (!config.enable_merging || nodes.empty()) {
    return nullptr;
  }

  const auto first = getMeshObject(unmerged.getNode(nodes.front()));
  if (!first) {
    return nullptr;
  }

  Mesh geometry(first->mesh.has_colors,
                first->mesh.has_timestamps,
                first->mesh.has_labels,
                first->mesh.has_first_seen_stamps);
  auto result = first->clone();
  auto& attrs = dynamic_cast<ObjectNodeAttributes&>(*result);
  for (const auto id : nodes) {
    const auto source = getMeshObject(unmerged.getNode(id));
    if (!source) {
      return nullptr;
    }

    auto incoming = source->mesh;
    for (auto& point : incoming.points) {
      point = source->bounding_box.pointToWorldFrame(point);
    }

    if (!geometry.append(incoming)) {
      return nullptr;
    }

    attrs.is_active = attrs.is_active || source->is_active;
  }

  std::set<VertexPosition> seen;
  std::unordered_set<size_t> duplicates;
  for (size_t i = 0; i < geometry.numVertices(); ++i) {
    const auto& point = geometry.pos(i);
    if (!seen.insert({point.x(), point.y(), point.z()}).second) {
      duplicates.insert(i);
    }
  }

  geometry.eraseVertices(duplicates);
  std::vector<size_t> indices(geometry.numVertices());
  std::iota(indices.begin(), indices.end(), 0);
  if (!updateObjectGeometry(geometry, attrs, &indices, bounding_box_type_)) {
    return nullptr;
  }

  geometry_sampler_.apply(geometry);
  for (auto& point : geometry.points) {
    point = attrs.bounding_box.pointToBoxFrame(point);
  }

  attrs.mesh = std::move(geometry);
  return result;
}

}  // namespace hydra
