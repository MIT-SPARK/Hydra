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
#include "hydra/backend/updates/generic_update_functor.h"

#include <config_utilities/config.h>
#include <config_utilities/validation.h>
#include <spark_dsg/scene_graph.h>

#include <utility>

#include "hydra/backend/association_strategies.h"
#include "hydra/utils/logging.h"
#include "hydra/utils/timing_utilities.h"

using namespace spark_dsg;

namespace hydra {
namespace {

static const auto corrector_registration =
    config::RegistrationWithConfig<CorrectionFunctor,
                                   DeformationCorrector,
                                   DeformationCorrector::Config>(
        "DeformationCorrector");

static const auto update_registration =
    config::RegistrationWithConfig<UpdateFunctor,
                                   GenericUpdateFunctor,
                                   GenericUpdateFunctor::Config>(
        "GenericUpdateFunctor");

}  // namespace

using timing::ScopedTimer;

void declare_config(DeformationCorrector::Config& config) {
  config::base<VerbosityConfig>(config);
  config::field(config.deformation_interpolator, "deformation_interpolator");
}

DeformationCorrector::DeformationCorrector(const Config& config)
    : config(config::checkValid(config)),
      deformation_interpolator(config.deformation_interpolator) {}

GenericUpdateFunctor::Config::Config()
    : VerbosityConfig("update_layer"),
      merge_proposer(AssocConfig{association::NearestNode::Config{}}),
      matcher(DistanceNodeMatcher::Config{}) {}

void declare_config(GenericUpdateFunctor::Config& config) {
  using namespace config;
  name("GenericUpdateFunctor::Config");
  base<VerbosityConfig>(config);
  field(config.layer, "layer");
  field(config.enable_merging, "enable_merging");
  field(config.merge_proposer, "merge_proposer");
  config.matcher.setOptional();
  field(config.matcher, "node_matcher");
  checkCondition(!config.layer.empty(), "layer must be non-empty!");
}

GenericUpdateFunctor::GenericUpdateFunctor(const Config& config, MatchFilter filter)
    : config(config::checkValid(config)),
      merge_proposer(config.merge_proposer),
      node_matcher(config.matcher.create()),
      match_filter_(std::move(filter)) {}

NodeUpdates DeformationCorrector::call(const SceneGraph& odometric,
                                       SceneGraph& optimized,
                                       spark_dsg::LayerKey layer,
                                       const UpdateInfo::ConstPtr& info) const {
  ScopedTimer spin_timer("backend/update_" + layer.str(), info->timestamp_ns);
  if (!optimized.hasLayer(layer.layer, layer.partition)) {
    return {};
  }

  const auto& nodes = optimized.getLayer(layer.layer, layer.partition);
  active_tracker.clear();  // reset from previous pass
  const auto view = active_tracker.view(nodes, false, info->full_update);
  auto updated = deformation_interpolator.interpolate(odometric, optimized, info, view);

  MLOG(1, "{} update: {} nodes", layer.layer, nodes.numNodes());
  return updated;
}

void GenericUpdateFunctor::call(const SceneGraph& unmerged,
                                SharedDsgInfo&,
                                const InfoPtr& info) const {
  if (unmerged.hasLayer(config.layer)) {
    active_tracker.update(unmerged.getLayer(config.layer), info->new_nodes);
  }
}

MergeList GenericUpdateFunctor::findMerges(const SceneGraph& graph,
                                           const InfoPtr& info) const {
  if (!config.enable_merging || !node_matcher) {
    return {};
  }

  const auto& layer = graph.getLayer(config.layer);
  // freeze layer view to avoid messing with tracker
  const auto view =
      info->full_update ? LayerView(layer) : active_tracker.view(layer, true);

  MergeList proposals;
  merge_proposer.findMerges(
      layer,
      view,
      [this](const SceneGraphNode& lhs, const SceneGraphNode& rhs) {
        if (match_filter_ && !match_filter_(lhs, rhs)) {
          return false;
        }

        return node_matcher->match(lhs.attributes(), rhs.attributes());
      },
      proposals);
  return proposals;
}

}  // namespace hydra
