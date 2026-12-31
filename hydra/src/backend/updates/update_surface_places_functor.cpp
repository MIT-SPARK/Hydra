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
#include "hydra/backend/updates/update_surface_places_functor.h"

#include <config_utilities/config.h>
#include <config_utilities/factory.h>
#include <config_utilities/validation.h>
#include <spark_dsg/scene_graph.h>

#include <mutex>
#include <optional>
#include <set>

#include "hydra/places/2d_places/place_geometry.h"

namespace hydra {
namespace {

using PlaceAttrs = spark_dsg::Place2dNodeAttributes;

const auto registration = config::RegistrationWithConfig<UpdateFunctor,
                                                         Update2dPlacesFunctor,
                                                         Update2dPlacesFunctor::Config>(
    "Update2dPlacesFunctor");

using spark_dsg::NodeId;
using spark_dsg::SceneGraph;

}  // namespace

void declare_config(Update2dPlacesFunctor::Config& config) {
  using namespace config;
  name("Update2dPlacesFunctor::Config");
  base<VerbosityConfig>(config);
  field(config.layer, "layer");
  field(config.merge_max_delta_z, "merge_max_delta_z");
  field(config.connection_overlap_threshold, "connection_overlap_threshold");
  field(config.connection_max_delta_z, "connection_max_delta_z");
}

Update2dPlacesFunctor::Update2dPlacesFunctor(const Config& config)
    : config(config::checkValid(config)) {}

void Update2dPlacesFunctor::call(const SceneGraph& unmerged,
                                 SharedDsgInfo& merged,
                                 const InfoPtr& info) const {
  std::lock_guard<std::mutex> lock(merged.mutex);
  merge_candidates_.clear();
  const auto layer = unmerged.findLayer(config.layer);
  const auto output_layer = merged.graph->findLayer(config.layer);
  if (!layer || !output_layer) {
    active_tracker_.reset();
    return;
  }

  active_tracker_.update(*layer, info->new_nodes);
  std::set<NodeId> window_nodes;
  for (const auto& node : active_tracker_.view(*layer, true)) {
    window_nodes.insert(node.id);
  }

  const spark_dsg::LayerView archived(
      *output_layer, [&](const auto& node) { return !node.attributes().is_active; });
  auto& graph = *merged.graph;
  for (const auto id : window_nodes) {
    const auto node = graph.findNode(id);
    const auto from = node ? node->tryAttributes<PlaceAttrs>() : nullptr;
    if (!from) {
      continue;
    }

    for (const auto& target : archived) {
      const auto to = target.tryAttributes<PlaceAttrs>();
      if (id == target.id || !to) {
        continue;
      }

      if (!from->is_active && !window_nodes.count(target.id) &&
          !unmerged.hasEdge(id, target.id) && shouldMerge(*from, *to)) {
        merge_candidates_[id].push_back(target.id);
      }

      spark_dsg::EdgeAttributes edge;
      if (shouldAddPlaceConnection(*from,
                                   *to,
                                   config.connection_overlap_threshold,
                                   config.connection_max_delta_z,
                                   edge)) {
        graph.addOrUpdateEdge(
            id, target.id, std::make_unique<spark_dsg::EdgeAttributes>(edge));
      }
    }
  }
}

void Update2dPlacesFunctor::cleanup(const InfoPtr&, SharedDsgInfo& merged) const {
  std::lock_guard<std::mutex> lock(merged.mutex);
  auto& graph = *merged.graph;
  const auto layer = graph.findLayer(config.layer);
  if (!layer) {
    return;
  }

  std::vector<spark_dsg::EdgeKey> removed;
  for (const auto& edge : layer->edges()) {
    const auto from = graph.getNode(edge.source).tryAttributes<PlaceAttrs>();
    const auto to = graph.getNode(edge.target).tryAttributes<PlaceAttrs>();
    if (!from || !to) {
      continue;
    }

    spark_dsg::EdgeAttributes attrs;
    if (!shouldAddPlaceConnection(*from,
                                  *to,
                                  config.connection_overlap_threshold,
                                  config.connection_max_delta_z,
                                  attrs)) {
      if (surfacePlaceBoundariesIntersect(*from, *to, config.connection_max_delta_z)) {
        continue;
      }

      removed.emplace_back(edge.source, edge.target);
      continue;
    }

    edge.info->weighted = true;
    edge.info->weight = attrs.weight;
  }

  for (const auto& edge : removed) {
    graph.removeEdge(edge.k1, edge.k2);
  }
}

MergeList Update2dPlacesFunctor::findMerges(const SceneGraph& graph,
                                            const InfoPtr&) const {
  MergeList result;
  for (const auto& [id, candidates] : merge_candidates_) {
    const auto source = graph.findNode(id);
    const auto from = source ? source->tryAttributes<PlaceAttrs>() : nullptr;
    if (!from || from->is_active) {
      continue;
    }

    std::optional<NodeId> target;
    double distance = 0;
    for (const auto other : candidates) {
      const auto node = graph.findNode(other);
      const auto to = node ? node->tryAttributes<PlaceAttrs>() : nullptr;
      if (!to || !shouldMerge(*from, *to)) {
        continue;
      }

      const auto candidate_distance = (from->position - to->position).squaredNorm();
      if (!target || candidate_distance < distance) {
        target = other;
        distance = candidate_distance;
      }
    }

    if (target) {
      result.emplace_back(id, *target);
    }
  }

  return result;
}

bool Update2dPlacesFunctor::shouldMerge(const PlaceAttrs& from,
                                        const PlaceAttrs& to) const {
  if (from.is_active || to.is_active || from.semantic_label != to.semantic_label) {
    return false;
  }

  spark_dsg::EdgeAttributes edge;
  return shouldAddPlaceConnection(from, to, 0, config.merge_max_delta_z, edge) &&
         surfacePlaceBoundariesIntersect(from, to, config.merge_max_delta_z);
}

auto Update2dPlacesFunctor::mergeAttributes(const Graph& graph,
                                            const MergeIds& nodes) const -> AttrPtr {
  if (nodes.empty()) {
    return nullptr;
  }

  return graph.getNode(nodes.front()).attributes().clone();
}

}  // namespace hydra
