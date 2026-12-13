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
#include "hydra/backend/updates/update_agents_functor.h"

#include <config_utilities/config.h>
#include <config_utilities/factory.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/Values.h>
#include <spark_dsg/node_attributes.h>
#include <spark_dsg/printing.h>
#include <spark_dsg/scene_graph.h>

#include <iomanip>

#include "hydra/utils/logging.h"
#include "hydra/utils/printing.h"
#include "hydra/utils/timing_utilities.h"

using namespace spark_dsg;

namespace hydra {
namespace {

static const auto registration_ =
    config::RegistrationWithConfig<CorrectionFunctor,
                                   UpdateAgentsCorrector,
                                   UpdateAgentsCorrector::Config>(
        "UpdateAgentsCorrector");

inline std::string toString(const Eigen::Quaterniond& q, const Eigen::Vector3d& p) {
  const auto fmt = getDefaultFormat(3);
  std::stringstream ss;
  ss << std::setprecision(3) << "q: {w=" << q.w() << ", x=" << q.x() << ", y=" << q.y()
     << ", z=" << q.z() << "}, t: " << p.format(fmt);
  return ss.str();
}

}  // namespace

using timing::ScopedTimer;

void declare_config(UpdateAgentsCorrector::Config& config) {
  config::base<VerbosityConfig>(config);
  config::name("UpdateAgentsCorrector::Config");
}

UpdateAgentsCorrector::UpdateAgentsCorrector(const Config& config) : config(config) {}

NodeUpdates UpdateAgentsCorrector::call(const SceneGraph&,
                                        SceneGraph& graph,
                                        const UpdateInfo::ConstPtr& info) const {
  if (!info->pgmo_values || info->pgmo_values->size() == 0) {
    return {};
  }

  ScopedTimer timer("backend/agent_update", info->timestamp_ns, true, 1, false);
  const auto desired_layer = graph.getLayerKey(DsgLayers::AGENTS)->layer;
  NodeUpdates updated;
  for (const auto& layer : graph.layer_partition(desired_layer)) {
    std::set<NodeId> missing_nodes;
    for (const auto& node : layer.nodes()) {
      auto& attrs = node.attributes<AgentNodeAttributes>();
      if (!info->pgmo_values->exists(attrs.external_key)) {
        missing_nodes.insert(node.id);
        continue;
      }

      const auto p_prev = attrs.position;
      const auto q_prev = attrs.world_R_body;
      const gtsam::Pose3 prev_pose(gtsam::Rot3(q_prev), p_prev);
      auto pose = info->pgmo_values->at<gtsam::Pose3>(attrs.external_key);
      attrs.position = pose.translation();
      attrs.world_R_body = Eigen::Quaterniond(pose.rotation().matrix());
      updated.push_back(node.id);

      const auto diff = prev_pose.between(pose);
      const auto q_diff = Eigen::Quaterniond(diff.rotation().matrix());
      const auto p_diff = diff.translation();
      MLOG(4,
           "Updating agent {} pose from {}:\n - original: {}\n - new:      {}\n - "
           "diff:     {}",
           NodeSymbol(node.id).str(),
           NodeSymbol(attrs.external_key).str(),
           toString(q_prev, p_prev),
           toString(attrs.world_R_body, attrs.position),
           toString(q_diff, p_diff));
    }

    if (!missing_nodes.empty()) {
      HYDRA_LOG(WARNING,
                "Layer {}({}): could not update {}",
                DsgLayers::AGENTS,
                layer.id.partition,
                displayNodeSymbolContainer(missing_nodes));
    }
  }

  return updated;
}

}  // namespace hydra
