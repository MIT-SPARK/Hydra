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

#include "hydra/backend/association_strategies.h"
#include "hydra/backend/update_functions.h"
#include "hydra/utils/active_window_tracker.h"
#include "hydra/utils/verbosity_config.h"

namespace hydra {

struct Update2dPlacesCorrector : public CorrectionFunctor {
  struct Config : VerbosityConfig {
    std::string layer = spark_dsg::DsgLayers::MESH_PLACES;
    double connection_ellipse_scale_factor = 1.0;
  } const config;

  explicit Update2dPlacesCorrector(const Config& config);
  NodeUpdates call(const spark_dsg::SceneGraph& /* source */,
                   spark_dsg::SceneGraph& corrected,
                   const UpdateInfo::ConstPtr& info) const override;

  mutable ActiveWindowTracker active_tracker;

 private:
  inline static const auto registration_ =
      config::RegistrationWithConfig<CorrectionFunctor,
                                     Update2dPlacesCorrector,
                                     Config>("Update2dPlacesCorrector");
};

void declare_config(Update2dPlacesCorrector::Config& config);

struct Update2dPlacesFunctor : public ReconciliationFunctor {
  struct Config : VerbosityConfig {
    using AssociationConfig = config::VirtualConfig<AssociationStrategy>;
    using SemanticAssociation = association::SemanticNearestNode::Config;

    Config() : VerbosityConfig("update_places_2d") {}

    //! Layer to update
    std::string layer = spark_dsg::DsgLayers::MESH_PLACES;
    //! If two places differ by at least this much in z, they won't be merged
    double merge_max_delta_z = 0.5;
    //! Amount of overlap between places necessary to add edge
    double connection_overlap_threshold = 0;
    //! Maximum difference in z between neighboring places
    double connection_max_delta_z = 0.5;
    //! How much to inflate place ellipsoid relative to bounding box
    double connection_ellipse_scale_factor = 1.0;
    //! Association strategy for finding matches to active nodes
    MergeProposer::Config merge_proposer = {AssociationConfig{SemanticAssociation{}}};
  } const config;

  explicit Update2dPlacesFunctor(const Config& config);

  void call(const spark_dsg::SceneGraph& unmerged,
            SharedDsgInfo& /* dsg */,
            const ReconciliationInfo::ConstPtr& info) const override;

  AttrPtr mergeAttributes(const Graph& graph,
                          const std::vector<spark_dsg::NodeId>& nodes) const override;

  MergeList findMerges(const spark_dsg::SceneGraph& graph,
                       const ReconciliationInfo::ConstPtr& info) const override;

  bool shouldMerge(const spark_dsg::Place2dNodeAttributes& from_attrs,
                   const spark_dsg::Place2dNodeAttributes& to_attrs) const;

  void cleanup(const ReconciliationInfo::ConstPtr& /* info */,
               SharedDsgInfo& dsg) const override;

  void handleMeshUpdate(const spark_dsg::SceneGraph& graph,
                        const kimera_pgmo::MeshOffsetInfo& offsets) const override;

  mutable ActiveWindowTracker active_tracker;
  const MergeProposer merge_proposer;
  mutable std::set<spark_dsg::NodeId> cleanup_nodes;
};

void declare_config(Update2dPlacesFunctor::Config& conf);

}  // namespace hydra
