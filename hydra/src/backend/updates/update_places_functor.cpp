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
#include "hydra/backend/updates/update_places_functor.h"

#include <config_utilities/config.h>
#include <config_utilities/validation.h>
#include <gtsam/geometry/Pose3.h>
#include <kimera_pgmo/deformation_graph.h>
#include <spark_dsg/printing.h>
#include <spark_dsg/scene_graph.h>

#include "hydra/utils/logging.h"
#include "hydra/utils/timing_utilities.h"

namespace hydra {

using namespace spark_dsg;
using timing::ScopedTimer;
using MergeId = std::optional<NodeId>;

void declare_config(UpdatePlacesCorrector::Config& config) {
  config::base<VerbosityConfig>(config);
  config::field(config.layer, "layer");
  config::field(config.use_temp_values, "use_temp_values");
  config::field(config.deformation_interpolator, "deformation_interpolator");
}

UpdatePlacesCorrector::UpdatePlacesCorrector(const Config& config)
    : config(config::checkValid(config)),
      deformation_interpolator(config.deformation_interpolator) {}

void declare_config(UpdatePlacesFunctor::Config& config) {
  config::base<VerbosityConfig>(config);
  using namespace config;
  name("UpdatePlacesFunctor::Config");
  field(config.pos_threshold_m, "pos_threshold_m", "m");
  field(config.distance_tolerance_m, "distance_tolerance_m", "m");
  field(config.merge_proposer, "merge_proposer");
  field(config.layer, "layer");
}

UpdatePlacesFunctor::UpdatePlacesFunctor(const Config& config)
    : config(config::checkValid(config)), merge_proposer(config.merge_proposer) {}

ReconciliationFunctor::Hooks UpdatePlacesFunctor::hooks() const {
  auto my_hooks = ReconciliationFunctor::hooks();
  my_hooks.find_merges = [this](const auto& graph, const auto& info) {
    return findMerges(graph, info);
  };

  return my_hooks;
}

// drops any isolated place nodes that would cause an inderminate system error
void UpdatePlacesFunctor::filterMissing(SceneGraph& graph,
                                        const std::list<NodeId> missing_nodes) const {
  if (missing_nodes.empty()) {
    return;
  }

  MLOG(3, "could not update {}", displayNodeSymbolContainer(missing_nodes));

  for (const auto& node_id : missing_nodes) {
    if (!graph.hasNode(node_id)) {
      continue;
    }

    const auto& node = graph.getNode(node_id);
    if (!node.attributes().is_active && !node.hasSiblings()) {
      MLOG(2, "removing node {}", NodeSymbol(node_id).str());
      graph.removeNode(node_id);
    }
  }
}

NodeUpdates UpdatePlacesCorrector::updateFromValues(
    const LayerView& view, const UpdateInfo::ConstPtr& info) const {
  if (!info->places_values) {
    return {};
  }

  NodeUpdates updated;
  const auto& places_values = *info->places_values;
  for (const auto& node : view) {
    if (!places_values.exists(node.id)) {
      // this happens for the GT version
      MLOG(4, "missing place {} from places factors.", NodeSymbol(node.id).str());
      continue;
    }

    // TODO(nathan) consider updating distance via parents + deformation graph
    auto& attrs = node.attributes();
    attrs.position = places_values.at<gtsam::Pose3>(node.id).translation();
    updated.push_back(node.id);
  }

  return updated;
}

NodeUpdates UpdatePlacesCorrector::call(const SceneGraph& source,
                                        SceneGraph& unmerged,
                                        const UpdateInfo::ConstPtr& info) const {
  ScopedTimer spin_timer("backend/update_places", info->timestamp_ns);

  if (!unmerged.hasLayer(config.layer)) {
    return {};
  }

  const auto& places = unmerged.getLayer(config.layer);
  active_tracker.clear();  // reset from previous pass
  const auto view = active_tracker.view(places, false, info->full_update);

  auto updated = config.use_temp_values
                     ? updateFromValues(view, info)
                     : deformation_interpolator.interpolateNodePositions(
                           source, unmerged, info, view);
  MLOG(2, "Places update: {} nodes", updated.size());
  return updated;
}

void UpdatePlacesFunctor::call(const SceneGraph& unmerged,
                               SharedDsgInfo&,
                               const ReconciliationInfo::ConstPtr& info) const {
  if (unmerged.hasLayer(config.layer)) {
    active_tracker.update(unmerged.getLayer(config.layer), info->new_nodes);
  }
}

MergeList UpdatePlacesFunctor::findMerges(
    const SceneGraph& graph, const ReconciliationInfo::ConstPtr& info) const {
  const auto& places = graph.getLayer(config.layer);
  // freeze layer view to avoid messing with tracker
  const auto view =
      info->full_update ? LayerView(places) : active_tracker.view(places, true);

  MergeList proposals;
  merge_proposer.findMerges(
      places,
      view,
      [this](const SceneGraphNode& lhs, const SceneGraphNode& rhs) {
        const auto lhs_attrs = lhs.tryAttributes<PlaceNodeAttributes>();
        const auto rhs_attrs = rhs.tryAttributes<PlaceNodeAttributes>();
        if (!lhs_attrs || !rhs_attrs) {
          HYDRA_LOG(WARNING,
                    "Invalid place nodes: {}, {}",
                    NodeSymbol(lhs.id).str(),
                    NodeSymbol(rhs.id).str());
          return false;
        }

        if (!lhs_attrs->real_place || !rhs_attrs->real_place) {
          return false;
        }

        const auto distance = (lhs_attrs->position - rhs_attrs->position).norm();
        if (distance > config.pos_threshold_m) {
          return false;
        }

        const auto radii_deviation =
            std::abs(lhs_attrs->distance - rhs_attrs->distance);
        return radii_deviation <= config.distance_tolerance_m;
      },
      proposals);
  return proposals;
}

}  // namespace hydra
