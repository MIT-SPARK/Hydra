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
#include "hydra/backend/dsg_updater.h"

#include <config_utilities/config.h>
#include <config_utilities/types/enum.h>
#include <config_utilities/validation.h>
#include <spark_dsg/node_attributes.h>
#include <spark_dsg/scene_graph.h>

#include "hydra/utils/logging.h"
#include "hydra/utils/pgmo_mesh_traits.h"  // IWYU pragma: keep
#include "hydra/utils/timing_utilities.h"

using namespace spark_dsg;

namespace hydra {
using hydra::timing::ScopedTimer;

DsgUpdater::Config::Config() : Reconciler::Config("dsg_updater") {}

void declare_config(DsgUpdater::Config& config) {
  using namespace config;
  name("DsgUpdaterConfig");
  base<Reconciler::Config>(config);
  field(config.correctors, "correctors");
  field(config.reset_dsg_on_loop_closure, "reset_dsg_on_loop_closure");
  enum_field(
      config.save_graph_mode,
      "save_graph_mode",
      {"NONE", "JSON", "BINARY", "JSON_WITH_MESH", "BINARY_WITH_MESH", "JSON_BOTH"});
  enum_field(config.save_mesh_mode, "save_mesh_mode", {"NONE", "ASCII", "BINARY"});
}

DsgUpdater::DsgUpdater(const Config& config,
                       SceneGraph::Ptr source,
                       SharedDsgInfo::Ptr target)
    : config(config::checkValid(config)),
      reconciler_(config),
      source_graph_(source),
      working_graph_(source->empty_like()),
      target_dsg_(target) {
  for (const auto& [name, corrector] : config.correctors) {
    if (corrector) {
      correctors_.push_back(corrector.create());
    }
  }
}

void DsgUpdater::save(const DataDirectory& output, const std::string& label) const {
  std::lock_guard<std::mutex> graph_lock(target_dsg_->mutex);
  target_dsg_->updateMergesMetadata();
  saveSceneGraph(*target_dsg_->graph,
                 output.path(label),
                 config.save_graph_mode,
                 config.save_mesh_mode);
}

void DsgUpdater::reset(uint64_t timestamp_ns) {
  ScopedTimer timer("dsg_updater/reset_dsg", timestamp_ns, true, 1, false);
  constexpr bool reset_mesh = false;
  std::lock_guard<std::mutex> graph_lock(target_dsg_->mutex);
  target_dsg_->graph->clear(reset_mesh);
  working_graph_->clear();
  working_graph_->mergeGraph(*source_graph_);
  working_graph_->setMesh(target_dsg_->graph->mesh());
  target_dsg_->graph->mergeGraph(*working_graph_);
  target_dsg_->merges.clear();
  reconciler_.reset();
  needs_full_update_ = true;
}

void DsgUpdater::handleMeshUpdate(uint64_t timestamp_ns,
                                  const kimera_pgmo::MeshOffsetInfo& offsets) {
  ScopedTimer spin_timer("dsg_updater/update_layers", timestamp_ns);
  reconciler_.handleMeshUpdate(*target_dsg_->graph, offsets);
}

void DsgUpdater::markNewNodes() {
  // Include nodes received after leaving the active window in one update.
  for (const auto& layer : source_graph_->layers()) {
    for (const auto& node : layer.nodes()) {
      auto& attrs = node.attributes();
      if (source_graph_->checkNode(node.id) == NodeStatus::NEW && !attrs.is_active) {
        attrs.is_active = true;
        active_nodes_to_restore_.push_back(node.id);
      }
    }
  }
}

ReconciliationInfo::ConstPtr DsgUpdater::correctGraph(uint64_t timestamp_ns,
                                                      UpdateInfo::ConstPtr info) {
  ScopedTimer spin_timer("dsg_updater/update_layers", timestamp_ns);
  if (needs_full_update_) {
    auto full_info = std::make_shared<UpdateInfo>(*info);
    full_info->full_update = true;
    info = full_info;
  }

  markNewNodes();
  working_graph_->mergeGraph(*source_graph_);
  working_graph_->setMesh(target_dsg_->graph->mesh());
  NodeUpdates updated;
  for (const auto& corrector : correctors_) {
    auto nodes = corrector->call(*source_graph_, *working_graph_, info);
    updated.insert(updated.end(), nodes.begin(), nodes.end());
  }

  clearNewNodes();
  needs_full_update_ = false;
  return std::make_shared<ReconciliationInfo>(ReconciliationInfo{
      timestamp_ns, info->full_update, info->robot_id, std::move(updated)});
}

void DsgUpdater::reconcileGraph(ReconciliationInfo::ConstPtr info) {
  reconciler_.update(*working_graph_, *target_dsg_, info);
}

void DsgUpdater::callUpdateFunctions(uint64_t timestamp_ns, UpdateInfo::ConstPtr info) {
  reconcileGraph(correctGraph(timestamp_ns, info));
}

void DsgUpdater::clearNewNodes() {
  // We reset active flags for all new nodes that were inactive after one update
  for (auto node_id : active_nodes_to_restore_) {
    auto node = source_graph_->findNode(node_id);
    if (node) {
      node->attributes().is_active = false;
    }

    node = working_graph_->findNode(node_id);
    if (node) {
      node->attributes().is_active = false;
    }
  }

  active_nodes_to_restore_.clear();

  // clear new node status
  source_graph_->getNewNodes(true);
}

void DsgUpdater::finalize(UpdateInfo::ConstPtr info) {
  auto final_info = std::make_shared<UpdateInfo>(*info);
  final_info->full_update = true;
  const auto reconciliation = correctGraph(info->timestamp_ns, final_info);
  for (const auto& layer : source_graph_->all_layers()) {
    for (const auto& node : layer.nodes()) {
      node.attributes().is_active = false;
    }
  }

  for (const auto& layer : working_graph_->all_layers()) {
    for (const auto& node : layer.nodes()) {
      node.attributes().is_active = false;
    }
  }

  for (const auto& layer : target_dsg_->graph->all_layers()) {
    for (const auto& node : layer.nodes()) {
      node.attributes().is_active = false;
    }
  }

  reconcileGraph(reconciliation);
}

}  // namespace hydra
