#pragma once

#include <gtsam/nonlinear/Values.h>
#include <kimera_pgmo/deformation_graph.h>

#include <optional>

#include "hydra_multi/common/types.h"

namespace hydra_multi {

bool updateToGlobalFrame(const kimera_pgmo::DeformationGraph& dgraph,
                         const gtsam::Values& global_values,
                         const RobotId robot_id,
                         const gtsam::Pose3& local_T_pose,
                         gtsam::Pose3& global_T_pose);

size_t findClosestStampIdx(const Timestamps& stamps, const Timestamp query_stamp);

std::optional<Timestamp> getTimeNs(const spark_dsg::SceneGraph& graph,
                                   gtsam::Symbol key);

}  // namespace hydra_multi
