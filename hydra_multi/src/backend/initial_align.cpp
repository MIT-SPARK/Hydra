#include "hydra_multi/backend/initial_align.h"

#include <config_utilities/config.h>
#include <config_utilities/printing.h>
#include <config_utilities/validation.h>
#include <gtsam/inference/Symbol.h>
#include <hydra/utils/logging.h>
#include <kimera_pgmo/utils/common_functions.h>

namespace hydra_multi {

void declare_config(InitialAlignModule::Config& conf) {
  config::base<hydra::VerbosityConfig>(conf);
  using namespace config;
  name("InitialAlignModule::Config");
  field(conf.dgraph_consistency_tol, "dgraph_consistency_tol");
  field(conf.reference_robot_id, "reference_robot_id");

  check(conf.dgraph_consistency_tol, GE, 0.0f, "dgraph_consistency_tol");
}

gtsam::Pose3 InitialAlignModule::Info::getPrevRobotPose(size_t robot_id) const {
  // TODO(nathan) think about warning if this isn't set?
  auto iter = prev_W_T_robot.find(robot_id);
  return iter == prev_W_T_robot.end() ? gtsam::Pose3() : iter->second;
}

RobotId InitialAlignModule::getFrame(RobotId robot_id) const {
  auto iter = robot_frames_.find(robot_id);
  return iter == robot_frames_.end() ? robot_id : iter->second;
}

void InitialAlignModule::update(InitialAlignModule::Info::Ptr info) {
  robot_frames_ = info->robot_frames;
  if (!checkAlignConsistent(info)) {
    HYDRA_LOG(WARNING,
              "Initial alignment inconsistent with deformation graph. Resetting...");
    W_T_robot_.clear();
  }
}

gtsam::Values InitialAlignModule::computeInitialGuess(
    InitialAlignModule::Info::Ptr info, const gtsam::Values& input_values) {
  gtsam::Values aligned;
  for (const auto& key : input_values.keys()) {
    gtsam::Symbol node(key);
    RobotId robot_id;
    if (kimera_pgmo::isRobotKey(key)) {  // Agent node
      robot_id = getFrame(kimera_pgmo::idFromRobotKey(key));
    } else if (kimera_pgmo::isVertexKey(key)) {  // Deformation graph vertex
      robot_id = getFrame(kimera_pgmo::idFromVertexKey(key));
    } else {
      HYDRA_LOG(ERROR, "Unrecognized prefix in loopClosureInitialization.");
      continue;
    }

    if (!W_T_robot_.count(robot_id)) {
      HYDRA_LOG_EVERY_N(
          ERROR, 50, "Missing Robot ID ({}) when computing initial guess.", robot_id);
      continue;
    }

    gtsam::Pose3 Wrobot_T_pose;
    if (kimera_pgmo::isRobotKey(key)) {
      Wrobot_T_pose = info->getPrevRobotPose(robot_id).between(
          info->dgraph->getInitialPose(node.chr(), node.index()));
    } else {
      Wrobot_T_pose = info->getPrevRobotPose(robot_id).between(gtsam::Pose3(
          gtsam::Rot3(),
          info->dgraph->getInitialPositionVertex(node.chr(), node.index())));
    }
    gtsam::Pose3 Wglobal_T_Wrobot = W_T_robot_.at(robot_id);
    gtsam::Pose3 Wglobal_T_pose = Wglobal_T_Wrobot.compose(Wrobot_T_pose);
    aligned.insert(key, Wglobal_T_pose);
  }

  return aligned;
}

bool InitialAlignModule::checkAlignConsistent(InitialAlignModule::Info::Ptr info) {
  const auto optimized_values = info->dgraph->getValues();
  for (const auto& [robot_id, transform] : W_T_robot_) {
    HYDRA_CHECK(kimera_pgmo::isValidId(robot_id));

    const char robot_prefix = kimera_pgmo::getRobotPrefix(robot_id);
    const gtsam::Pose3 Wrobot_T_pose = info->getPrevRobotPose(robot_id).between(
        info->dgraph->getInitialPose(robot_prefix, 0));
    const gtsam::Pose3 Wglobal_T_pose =
        optimized_values->at<gtsam::Pose3>(gtsam::Symbol(robot_prefix, 0));
    const gtsam::Pose3 Wglobal_T_Wrobot =
        Wglobal_T_pose.compose(Wrobot_T_pose.inverse());
    if (!transform.equals(Wglobal_T_Wrobot, config.dgraph_consistency_tol)) {
      HYDRA_LOG(
          ERROR,
          "Robot {} has initial alignment: {} which is inconsistent with actual: {}",
          robot_id,
          transform,
          Wglobal_T_Wrobot);
      return false;
    }
  }
  return true;
}

}  // namespace hydra_multi
