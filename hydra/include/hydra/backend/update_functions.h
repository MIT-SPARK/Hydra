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
#include <kimera_pgmo/mesh_offset_info.h>
#include <spark_dsg/spark_dsg_fwd.h>

#include <cstdint>
#include <map>
#include <memory>
#include <unordered_map>
#include <vector>

#include "hydra/backend/merge_types.h"
#include "hydra/common/shared_dsg_info.h"

namespace gtsam {
class Values;
}  // namespace gtsam

namespace kimera_pgmo {
class DeformationGraph;
}  // namespace kimera_pgmo

namespace hydra {

struct UpdateInfo {
  using Ptr = std::shared_ptr<UpdateInfo>;
  using ConstPtr = std::shared_ptr<const UpdateInfo>;
  using LayerMerges = std::map<spark_dsg::LayerId, MergeList>;

  //! Timestamp of update
  uint64_t timestamp_ns = 0;
  //! Optimization result for factors outside of deformation graph
  const gtsam::Values* places_values = nullptr;
  //! Main optimization result
  const gtsam::Values* pgmo_values = nullptr;
  //! Whether or not to consider all attributes
  bool full_update = false;
  //! External merges (e.g., from GNC)
  LayerMerges given_merges = {};
  // TODO(nathan) flip to const when we have mutable state
  //! Optimized deformation graph
  kimera_pgmo::DeformationGraph* deformation_graph = nullptr;
  //! Mapping between nodes and robots
  const std::unordered_map<spark_dsg::NodeId, size_t>* node_to_robot_id = nullptr;
  //! Archival information for mesh
  kimera_pgmo::MeshOffsetInfo mesh_offsets = {};
  //! Robot constructing the graph when no per-node robot mapping is provided
  size_t robot_id = 0;
};

using NodeUpdates = std::vector<spark_dsg::NodeId>;

struct ReconciliationInfo {
  using ConstPtr = std::shared_ptr<const ReconciliationInfo>;

  //! Timestamp of update
  uint64_t timestamp_ns = 0;
  //! Whether or not the scene graph correction was applied over the full graph
  bool full_update = false;
  //! Robot involved in the update
  size_t robot_id = 0;
  //! Node IDs that were corrected
  NodeUpdates updated_nodes;
  //! New node IDs that were not present before the last update
  std::vector<spark_dsg::NodeId> new_nodes = {};
};

//! Module that applies a correction to a node for drift
struct CorrectionFunctor {
  using Ptr = std::unique_ptr<CorrectionFunctor>;
  using Graph = spark_dsg::SceneGraph;

  virtual ~CorrectionFunctor() = default;

  //! Correct individual geometry from odometry using the current estimates.
  virtual NodeUpdates call(const Graph& odometric,
                           Graph& optimized,
                           spark_dsg::LayerKey layer,
                           const UpdateInfo::ConstPtr& info) const = 0;
};

//! Module that computes final backend graph from optimized frontend graph
struct UpdateFunctor {
  using Ptr = std::unique_ptr<UpdateFunctor>;
  using Graph = spark_dsg::SceneGraph;
  using MergeIds = std::vector<spark_dsg::NodeId>;
  using AttrPtr = std::unique_ptr<spark_dsg::NodeAttributes>;
  using InfoPtr = ReconciliationInfo::ConstPtr;

  virtual ~UpdateFunctor() = default;

  //! Update the output using corrected individual nodes.
  virtual void call(const Graph& unmerged,
                    SharedDsgInfo& dsg,
                    const InfoPtr& info) const;

  //! Propose candidate merges between nodes
  virtual MergeList findMerges(const Graph& graph, const InfoPtr& info) const;

  //! Combine multiple node attributes into a single node attribute for a set of merges
  virtual AttrPtr mergeAttributes(const Graph& unmerged, const MergeIds& nodes) const;

  //! Check the complete group before applying or retaining a merge.
  virtual bool canMerge(const Graph& /* unmerged */, const MergeIds& /* nodes */) const;

  //! Perform any remaining processing after everything else has been updated
  virtual void cleanup(const InfoPtr& info, SharedDsgInfo& merged) const;

  //! Process any changed mesh connections
  virtual void handleMeshUpdate(const Graph& graph,
                                const kimera_pgmo::MeshOffsetInfo& offsets) const;
};

}  // namespace hydra
