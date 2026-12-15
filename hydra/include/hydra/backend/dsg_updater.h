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
#pragma once
#include <config_utilities/virtual_config.h>
#include <kimera_pgmo/kimera_pgmo_interface.h>
#include <spark_dsg/scene_graph.h>

#include <map>
#include <memory>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "hydra/backend/graph_reconciler.h"
#include "hydra/common/output_sink.h"
#include "hydra/common/shared_dsg_info.h"
#include "hydra/utils/data_directory.h"
#include "hydra/utils/scene_graph_io.h"
#include "hydra/utils/verbosity_config.h"

namespace hydra {

class DsgUpdater {
 public:
  using Ptr = std::shared_ptr<DsgUpdater>;
  using Sink = OutputSink<uint64_t,
                          const spark_dsg::SceneGraph&,
                          const kimera_pgmo::DeformationGraph&>;
  using NodeToRobotMap = std::unordered_map<spark_dsg::NodeId, size_t>;

  struct Config : public Reconciler::Config {
    using CorrectorConfig = config::VirtualConfig<CorrectionFunctor, true>;

    Config();
    //! Per-layer overrides for deformation-based attribute correction.
    std::map<std::string, CorrectorConfig> correctors;
    //! If true, reset the private DSG with the unmerged graph on every loop closure
    bool reset_dsg_on_loop_closure = false;
    //! Scene graph export format
    GraphSaveMode save_graph_mode = GraphSaveMode::JSON_BOTH;
    //! Separate PLY mesh export format
    MeshSaveMode save_mesh_mode = MeshSaveMode::ASCII;
  } const config;

  DsgUpdater(const Config& config,
             spark_dsg::SceneGraph::Ptr odometric,
             SharedDsgInfo::Ptr merged);

  virtual ~DsgUpdater() = default;

  DsgUpdater(const DsgUpdater& other) = delete;

  DsgUpdater& operator=(const DsgUpdater& other) = delete;

  void save(const DataDirectory& output, const std::string& label) const;

  void reset(uint64_t timestamp_ns);

  void handleMeshUpdate(uint64_t timestamp_ns,
                        const kimera_pgmo::MeshOffsetInfo& offsets);

  //! Correct geometry without changing the reconciled output.
  ReconciliationInfo::ConstPtr correctGraph(uint64_t timestamp_ns,
                                            UpdateInfo::ConstPtr info);
  //! Process the latest corrected graph without accessing optimization state.
  void reconcileGraph(ReconciliationInfo::ConstPtr info);
  //! Latest corrected geometry, independent of reconciliation state.
  const spark_dsg::SceneGraph& correctedGraph() const { return *optimized_graph_; }

  void callUpdateFunctions(uint64_t timestamp_ns, UpdateInfo::ConstPtr info);

  void finalize(UpdateInfo::ConstPtr info);

 private:
  const CorrectionFunctor* getCorrector(spark_dsg::LayerKey layer);
  void markNewNodes();
  void clearNewNodes();

  Reconciler reconciler_;
  std::map<spark_dsg::LayerKey, CorrectionFunctor::Ptr> correctors_;

  bool needs_full_update_ = true;
  std::vector<spark_dsg::NodeId> active_nodes_to_restore_;
  //! Odometric node geometry supplied by the frontend.
  spark_dsg::SceneGraph::Ptr odometric_graph_;
  //! Optimized attributes for every unmerged source node.
  std::unique_ptr<spark_dsg::SceneGraph> optimized_graph_;
  SharedDsgInfo::Ptr merged_dsg_;
};

void declare_config(DsgUpdater::Config& conf);

}  // namespace hydra
