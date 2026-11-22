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
#include "hydra/backend/updates/update_objects_functor.h"

#include <config_utilities/config.h>
#include <config_utilities/validation.h>
#include <spark_dsg/printing.h>

#include <nlohmann/json.hpp>
#include <numeric>

#include "hydra/backend/backend_utilities.h"
#include "hydra/utils/logging.h"
#include "hydra/utils/mesh_utilities.h"
#include "hydra/utils/timing_utilities.h"

using namespace spark_dsg;

namespace hydra {
namespace {

static const auto reg = config::RegistrationWithConfig<UpdateFunctor,
                                                       UpdateObjectsFunctor,
                                                       UpdateObjectsFunctor::Config>(
    "UpdateObjectsFunctor");

}

using kimera_pgmo::MeshOffsetInfo;
using timing::ScopedTimer;

using SemanticLabel = SemanticNodeAttributes::Label;
using MergeId = std::optional<NodeId>;

NodeAttributes::Ptr mergeObjectAttributes(const VerbosityConfig& config,
                                          const SceneGraph& graph,
                                          const std::vector<NodeId>& nodes) {
  if (nodes.empty()) {
    return nullptr;
  }

  const bool without_indices = std::all_of(nodes.begin(), nodes.end(), [&](NodeId id) {
    return graph.getNode(id)
        .attributes<ObjectNodeAttributes>()
        .mesh_connections.empty();
  });
  if (without_indices) {
    auto result = graph.getNode(nodes.front()).attributes().clone();
    auto& attrs = dynamic_cast<ObjectNodeAttributes&>(*result);
    spark_dsg::Mesh geometry(false, false, false, false);
    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    double count = 0;
    for (const auto id : nodes) {
      const auto& source = graph.getNode(id).attributes<ObjectNodeAttributes>();
      const auto weight = source.metadata().value("hydra_object_support", 1.0);
      sum += weight * source.position;
      count += weight;
      const auto corners = source.bounding_box.corners();
      geometry.points.insert(geometry.points.end(), corners.begin(), corners.end());
      attrs.is_active = attrs.is_active || source.is_active;
    }

    std::vector<size_t> indices(geometry.numVertices());
    std::iota(indices.begin(), indices.end(), 0);
    const auto type = attrs.bounding_box.type;
    updateObjectGeometry(geometry, attrs, &indices, type);
    attrs.position = sum / count;
    attrs.metadata.add(nlohmann::json{{"hydra_object_support", count}});
    return result;
  }

  auto iter = nodes.begin();
  auto attrs_ptr = graph.getNode(*iter).attributes().clone();
  auto& new_attrs =
      *HYDRA_CHECK_NOTNULL(dynamic_cast<ObjectNodeAttributes*>(attrs_ptr.get()));
  ++iter;
  while (iter != nodes.end()) {
    const auto& from_attrs = graph.getNode(*iter).attributes<ObjectNodeAttributes>();
    utils::mergeIndices(from_attrs.mesh_connections, new_attrs.mesh_connections);
    ++iter;
  }

  if (new_attrs.mesh_connections.empty()) {
    MLOG(1, "merge is empty: {}", displayNodeSymbolContainer(nodes));
    return attrs_ptr;
  }

  auto mesh = graph.mesh();
  if (!updateObjectGeometry(*mesh, new_attrs)) {
    MLOG(1, "merge geometry invalid: {}", displayNodeSymbolContainer(nodes));
  }

  return attrs_ptr;
}

void declare_config(UpdateObjectsFunctor::Config& config) {
  using namespace config;
  name("UpdateObjectsFunctor::Config");
  base<VerbosityConfig>(config);
  field(config.allow_connection_merging, "allow_connection_merging");
  field(config.deformation_interpolator, "deformation_interpolator");
  field(config.merge_proposer, "merge_proposer");
}

UpdateObjectsFunctor::UpdateObjectsFunctor(const Config& config)
    : config(config::checkValid(config)),
      merge_proposer(config.merge_proposer),
      deformation_interpolator(config.deformation_interpolator) {}

UpdateFunctor::Hooks UpdateObjectsFunctor::hooks() const {
  auto my_hooks = UpdateFunctor::hooks();
  my_hooks.find_merges = [this](const auto& graph, const auto& info) {
    return findMerges(graph, info);
  };

  if (config.allow_connection_merging) {
    my_hooks.merge = [this](const auto& graph, const auto& nodes) {
      merged_nodes_.insert(nodes.begin(), nodes.end());
      return mergeObjectAttributes(config, graph, nodes);
    };

    // merging indices means that we have archived objects with active vertices
    my_hooks.mesh_update = [this](const auto& graph, const auto& offsets) {
      updateMeshIndices(graph, offsets);
    };
  }

  return my_hooks;
}

void UpdateObjectsFunctor::call(const SceneGraph& unmerged,
                                SharedDsgInfo& dsg,
                                const UpdateInfo::ConstPtr& info) const {
  ScopedTimer spin_timer("backend/update_objects", info->timestamp_ns);
  if (!unmerged.hasLayer(DsgLayers::OBJECTS)) {
    MLOG(2, "skipping object update due to missing layer");
    return;
  }

  // we want to use the unmerged graph for most things
  const auto& objects = unmerged.getLayer(DsgLayers::OBJECTS);
  // we want to iterate over the unmerged graph
  active_tracker.clear();  // reset from previous pass
  LayerView view =
      info->full_update ? LayerView(objects) : active_tracker.view(objects);

  deformation_interpolator.interpolate(unmerged, *dsg.graph, info, view);

  // apply updates to every attribute that may have changed since the last call
  size_t num_changed = 0;
  // we want to use the optimized mesh (unmerged doesn't have a mesh)
  const auto mesh = dsg.graph->mesh();
  for (const auto& node : view) {
    ++num_changed;
    auto attrs = node.tryAttributes<ObjectNodeAttributes>();
    if (!attrs) {
      continue;  // not an object
    }

    MLOG(5,
         "processing object {} with attributes:\n{}",
         NodeSymbol(node.id).str(),
         *attrs);
    if (attrs->mesh_connections.empty()) {
      MLOG(2, "found empty object node {}", NodeSymbol(node.id).str());
      continue;
    }

    if (!updateObjectGeometry(*mesh, *attrs)) {
      MLOG(2, "invalid centroid for object {}", NodeSymbol(node.id).str());
    }

    // TODO(nathan) this is sloppy and needs to be cleaned up
    dsg.graph->setNodeAttributes(node.id, attrs->clone());
  }

  MLOG(1, "object update: {} node(s)", num_changed);
}

MergeList UpdateObjectsFunctor::findMerges(const SceneGraph& graph,
                                           const UpdateInfo::ConstPtr& info) const {
  if (!graph.hasLayer(DsgLayers::OBJECTS)) {
    return {};
  }

  const auto& objects = graph.getLayer(DsgLayers::OBJECTS);
  // freeze layer view to avoid messing with tracker
  LayerView view =
      info->full_update ? LayerView(objects) : active_tracker.view(objects, true);

  MergeList proposals;
  merge_proposer.findMerges(
      objects,
      view,
      [](const SceneGraphNode& lhs, const SceneGraphNode& rhs) {
        const auto lhs_attrs = lhs.tryAttributes<ObjectNodeAttributes>();
        const auto rhs_attrs = rhs.tryAttributes<ObjectNodeAttributes>();
        if (!lhs_attrs || !rhs_attrs) {
          return false;
        }

        return lhs_attrs->bounding_box.contains(rhs_attrs->position) ||
               rhs_attrs->bounding_box.contains(lhs_attrs->position);
      },
      proposals);
  return proposals;
}

void UpdateObjectsFunctor::updateMeshIndices(const SceneGraph& graph,
                                             const MeshOffsetInfo& offsets) const {
  const auto objects = graph.findLayer(config.layer);
  if (!objects) {
    return;
  }

  MLOG(2, "remapping indices for {} merged node(s)", merged_nodes_.size());
  auto iter = merged_nodes_.begin();
  while (iter != merged_nodes_.end()) {
    auto node = objects->findNode(*iter);
    if (!node) {
      iter = merged_nodes_.erase(iter);
      continue;
    }

    auto attrs = node->tryAttributes<ObjectNodeAttributes>();
    if (!attrs) {
      iter = merged_nodes_.erase(iter);
      continue;
    }

    kimera_pgmo::MeshOffsetInfo::RemapStats stats;
    offsets.remapVertexIndices(attrs->mesh_connections, &stats);
    if (stats.all_archived) {
      iter = merged_nodes_.erase(iter);
    } else {
      ++iter;
    }
  }

  MLOG(2, "{} merged node(s)", merged_nodes_.size());
}

}  // namespace hydra
