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
#include "hydra/backend/graph_reconciler.h"

#include <config_utilities/config.h>
#include <config_utilities/validation.h>

#include <nlohmann/json.hpp>

#include "hydra/common/launch_callbacks.h"
#include "hydra/utils/logging.h"

namespace hydra {
namespace {

using spark_dsg::SceneGraph;

void findAndApplyMerges(const VerbosityConfig& config,
                        const UpdateFunctor& functor,
                        const ReconciliationInfo::ConstPtr& info,
                        const SceneGraph& source,
                        SharedDsgInfo& target,
                        MergeTracker& tracker,
                        bool exhaustive) {
  const auto merge_attributes = [&functor](const auto& graph, const auto& nodes) {
    return functor.mergeAttributes(graph, nodes);
  };

  const auto can_merge = [&functor](const auto& graph, const auto& nodes) {
    return functor.canMerge(graph, nodes);
  };

  // TODO(nathan) handle given merges
  auto merges = functor.findMerges(source, info);
  auto applied =
      tracker.applyMerges(source, merges, target, merge_attributes, can_merge);
  MLOG(1, "pass 0: {} merges (applied {})", merges.size(), applied);
  if (!exhaustive) {
    return;
  }

  applied = 0;
  size_t iter = 0;
  do {
    merges = functor.findMerges(*target.graph, info);
    applied = tracker.applyMerges(source, merges, target, merge_attributes, can_merge);
    MLOG(1, "pass {}: {} merges (applied {})", iter, merges.size(), applied);
    ++iter;
  } while (applied > 0);
}

}  // namespace

void declare_config(Reconciler::Config& config) {
  config::base<VerbosityConfig>(config);
  config::name("Reconciler::Config");
  config::field(config.functor_logging, "functor_logging");
  config::field(config.enable_node_merging, "enable_node_merging");
  config::field(config.update_functors, "update_functors");
  config::field(config.exhaustive_functors, "exhaustive_functors");
}

Reconciler::Reconciler(const Config& config)
    : config(config::checkValid(config)),
      exhaustive_names_(config.exhaustive_functors.begin(),
                        config.exhaustive_functors.end()) {
  std::set<std::string> seen;
  for (const auto& [name, functor] : config.update_functors) {
    if (!seen.insert(name).second) {
      HYDRA_LOG(WARNING, "Ignoring duplicate update functor '{}'", name);
      continue;
    }

    functors_.emplace_back(name, functor.create());
    merge_tracker_.initializeTracker(name);
  }
}

void Reconciler::reset() { merge_tracker_.clear(); }

void Reconciler::handleMeshUpdate(const Graph& output,
                                  const kimera_pgmo::MeshOffsetInfo& offsets) const {
  std::list<std::function<void()>> callbacks;
  for (const auto& [name, functor] : functors_) {
    if (functor) {
      callbacks.emplace_back([&output, &offsets, ptr = functor.get()] {
        ptr->handleMeshUpdate(output, offsets);
      });
    }
  }

  launchCallbacks(callbacks);
}

void Reconciler::update(const Graph& corrected,
                        SharedDsgInfo& output,
                        ReconciliationInfo::ConstPtr info) {
  spark_dsg::GraphMergeConfig merge_config;
  merge_config.previous_merges = &output.merges;
  merge_config.update_archived_attributes = info->full_update;
  output.graph->mergeGraph(corrected, merge_config);
  if (!info->full_update) {
    for (const auto id : info->updated_nodes) {
      if (output.graph->hasNode(id)) {
        output.graph->setNodeAttributes(id, corrected.getNode(id).attributes().clone());
      }
    }
  }

  auto update = std::make_shared<ReconciliationInfo>(*info);
  update->new_nodes = output.graph->getNewNodes(false);
  info = update;
  for (const auto& [name, functor] : functors_) {
    if (!functor) {
      continue;
    }

    functor->call(corrected, output, info);
    if (config.enable_node_merging) {
      auto& tracker = merge_tracker_.getMergeGroup(name);
      tracker.validateMerges(
          corrected, output, [&functor](const auto& graph, const auto& nodes) {
            return functor->canMerge(graph, nodes);
          });
      findAndApplyMerges(config.functor_logging.with_name(name),
                         *functor,
                         info,
                         corrected,
                         output,
                         tracker,
                         exhaustive_names_.count(name));
      tracker.updateAllMergeAttributes(
          corrected, *output.graph, [&functor](const auto& graph, const auto& nodes) {
            return functor->mergeAttributes(graph, nodes);
          });
    }

    functor->cleanup(info, output);
  }

  output.graph->getNewNodes(true);
}

auto Reconciler::reconcile(const Graph& graph) const -> Graph::Ptr {
  SharedDsgInfo output(SharedDsgInfo::Config{});
  output.graph = graph.clone();
  const auto merges =
      graph.metadata.get().value("node_merges", nlohmann::json::object());
  for (const auto& [original, parent] : merges.items()) {
    output.merges.emplace(std::stoull(original), parent.get<spark_dsg::NodeId>());
  }

  auto info = std::make_shared<ReconciliationInfo>();
  info->full_update = true;
  Reconciler engine(config);
  engine.update(graph, output, info);
  output.updateMergesMetadata();
  return output.graph;
}

}  // namespace hydra
