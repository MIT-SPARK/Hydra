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

#include "hydra/backend/deformation_interpolator.h"
#include "hydra/backend/merge_proposer.h"
#include "hydra/backend/update_functions.h"
#include "hydra/common/node_matchers.h"
#include "hydra/utils/active_window_tracker.h"
#include "hydra/utils/verbosity_config.h"

namespace hydra {

struct DeformationCorrector : public CorrectionFunctor {
  struct Config : VerbosityConfig {
    DeformationInterpolator::Config deformation_interpolator;
  } const config;

  explicit DeformationCorrector(const Config& config);
  NodeUpdates call(const spark_dsg::SceneGraph& odometric,
                   spark_dsg::SceneGraph& optimized,
                   spark_dsg::LayerKey layer,
                   const UpdateInfo::ConstPtr& info) const override;

  mutable ActiveWindowTracker active_tracker;
  const DeformationInterpolator deformation_interpolator;
};

void declare_config(DeformationCorrector::Config& config);

struct GenericUpdateFunctor : public UpdateFunctor {
  using MatchFilter = MergeProposer::MergeCheck;

  struct Config : VerbosityConfig {
    using AssocConfig = config::VirtualConfig<AssociationStrategy>;

    Config();

    //! Layer to update
    std::string layer;
    //! Enable merging for this update functor
    bool enable_merging = true;
    //! Association strategy for finding matches to active nodes (defaults to nearest)
    MergeProposer::Config merge_proposer;
    //! Validator of association between two nodes (defaults to distance)
    config::VirtualConfig<NodeMatcher> matcher;
  } const config;

  //! Apply an optional pair filter before the configured node matcher.
  explicit GenericUpdateFunctor(const Config& config, MatchFilter filter = {});

  void call(const spark_dsg::SceneGraph& unmerged,
            SharedDsgInfo& merged,
            const InfoPtr& info) const override;

  MergeList findMerges(const spark_dsg::SceneGraph& graph,
                       const InfoPtr& info) const override;

  mutable ActiveWindowTracker active_tracker;
  const MergeProposer merge_proposer;
  const std::unique_ptr<NodeMatcher> node_matcher;

 private:
  const MatchFilter match_filter_;
};

void declare_config(GenericUpdateFunctor::Config& config);

}  // namespace hydra
