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
#include <config_utilities/factory.h>

#include "hydra/backend/association_strategies.h"
#include "hydra/backend/deformation_interpolator.h"
#include "hydra/backend/update_functions.h"
#include "hydra/utils/active_window_tracker.h"
#include "hydra/utils/verbosity_config.h"

namespace hydra {

struct UpdatePlacesCorrector : public CorrectionFunctor {
  struct Config : VerbosityConfig {
    std::string layer = spark_dsg::DsgLayers::PLACES;
    bool use_temp_values = false;
    DeformationInterpolator::Config deformation_interpolator;
  } const config;

  explicit UpdatePlacesCorrector(const Config& config);
  NodeUpdates call(const spark_dsg::SceneGraph& source,
                   spark_dsg::SceneGraph& corrected,
                   const UpdateInfo::ConstPtr& info) const override;
  NodeUpdates updateFromValues(const spark_dsg::LayerView& view,
                               const UpdateInfo::ConstPtr& info) const;
  mutable ActiveWindowTracker active_tracker;
  const DeformationInterpolator deformation_interpolator;

 private:
  inline static const auto registration_ =
      config::RegistrationWithConfig<CorrectionFunctor, UpdatePlacesCorrector, Config>(
          "UpdatePlacesCorrector");
};

void declare_config(UpdatePlacesCorrector::Config& config);

struct UpdatePlacesFunctor : public ReconciliationFunctor {
  struct Config : VerbosityConfig {
    Config() : VerbosityConfig("update_places") {}

    //! Max distance between node centroids for a merge to be considered
    double pos_threshold_m = 0.4;
    //! Max deviation between place radii for a merge to be considered
    double distance_tolerance_m = 0.4;
    //! Association strategy for finding matches to active nodes
    MergeProposer::Config merge_proposer = {
        config::VirtualConfig<AssociationStrategy>{association::NearestNode::Config{}}};
    //! Layer to update
    std::string layer = spark_dsg::DsgLayers::PLACES;
  } const config;

  explicit UpdatePlacesFunctor(const Config& config);
  Hooks hooks() const override;
  void call(const spark_dsg::SceneGraph& unmerged,
            SharedDsgInfo& /* dsg */,
            const ReconciliationInfo::ConstPtr& info) const override;

  MergeList findMerges(const spark_dsg::SceneGraph& graph,
                       const ReconciliationInfo::ConstPtr& info) const;

  std::optional<spark_dsg::NodeId> proposeMerge(
      const spark_dsg::SceneGraphLayer& layer,
      const spark_dsg::SceneGraphNode& node) const;

  void filterMissing(spark_dsg::SceneGraph& graph,
                     const std::list<spark_dsg::NodeId> missing_nodes) const;

  mutable ActiveWindowTracker active_tracker;
  const MergeProposer merge_proposer;

 private:
  inline static const auto registration_ =
      config::RegistrationWithConfig<ReconciliationFunctor,
                                     UpdatePlacesFunctor,
                                     Config>("UpdatePlacesFunctor");
};

void declare_config(UpdatePlacesFunctor::Config& config);

}  // namespace hydra
