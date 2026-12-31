#include "hydra_multi/backend/utils.h"

#include <gtsam/inference/Symbol.h>
#include <hydra/utils/logging.h>
#include <kimera_pgmo/utils/common_functions.h>
#include <spark_dsg/node_attributes.h>
#include <spark_dsg/node_symbol.h>
#include <spark_dsg/scene_graph.h>

namespace hydra_multi {

using spark_dsg::AgentNodeAttributes;
using spark_dsg::NodeSymbol;
using spark_dsg::SceneGraph;

bool updateToGlobalFrame(const kimera_pgmo::DeformationGraph& dgraph,
                         const gtsam::Values& global_values,
                         const RobotId robot_id,
                         const gtsam::Pose3& local_T_pose,
                         gtsam::Pose3& global_T_pose) {
  const char robot_prefix = kimera_pgmo::getRobotPrefix(robot_id);
  if (robot_prefix == '\0') {
    HYDRA_LOG(WARNING,
              "Robot ID ({}) not assigned valid prefix in updateToGlobalFrame.",
              robot_id);
  }

  const gtsam::Symbol first_node(robot_prefix, 0);
  if (!global_values.exists(first_node)) {
    global_T_pose = local_T_pose;
    return false;
  }

  gtsam::Pose3 global_T_robot = global_values.at<gtsam::Pose3>(first_node);
  gtsam::Pose3 local_T_robot = dgraph.getInitialPose(robot_prefix, 0);
  global_T_pose = global_T_robot.compose(local_T_robot.between(local_T_pose));
  return true;
}

size_t findClosestStampIdx(const Timestamps& stamps, const Timestamp query_stamp) {
  auto it = std::lower_bound(stamps.begin(), stamps.end(), query_stamp);
  if (it == stamps.end()) {
    return stamps.size() - 1;
  }

  if (query_stamp - *(it - 1) < *it - query_stamp) {
    it--;
  }

  return it - stamps.begin();
}

std::optional<Timestamp> getTimeNs(const SceneGraph& graph, gtsam::Symbol key) {
  NodeSymbol node(key.chr(), key.index());
  if (!graph.hasNode(node)) {
    HYDRA_LOG(ERROR, "Missing node << {}when getting time.", node);
    return std::nullopt;
  }

  return graph.getNode(node).attributes<AgentNodeAttributes>().timestamp.count();
}

}  // namespace hydra_multi
