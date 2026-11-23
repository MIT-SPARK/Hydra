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
#include "hydra_ros/frontend/ros_frontend_publisher.h"

#include <config_utilities/config.h>
#include <config_utilities/parsing/context.h>
#include <config_utilities/printing.h>
#include <config_utilities/validation.h>
#include <hydra/common/robot_config.h>
#include <hydra/utils/logging.h>
#include <kimera_pgmo/mesh_delta.h>
#include <kimera_pgmo_ros/conversion/mesh_delta.h>

#include <algorithm>

namespace hydra {

using namespace spark_dsg;
using pose_graph_tools::PoseGraphTypeAdapter;
using BaseInterface = rclcpp::node_interfaces::NodeBaseInterface;
using rclcpp::CallbackGroupType;

namespace {

inline RosFrontendPublisher::Config get_config(const RobotConfig& robot) {
  const auto odom_frame = robot.frames.odom;
  auto config = config::fromContext<RosFrontendPublisher::Config>("frontend");
  config.dsg_sender = config.dsg_sender.with_name("frontend").with_frame(odom_frame);
  config.dsg_sender.serialize_dsg_mesh = false;
  config.dsg_sender.publish_mesh = false;
  return config;
}

}  // namespace

void declare_config(RosFrontendPublisher::Config& config) {
  using namespace config;
  name("RosFrontendPublisher::Config");
  field(config.dsg_sender, "");
  field(config.mesh_delta_queue_size, "mesh_delta_queue_size");
}

RosFrontendPublisher::RosFrontendPublisher(ianvs::NodeHandle nh,
                                           const RobotConfig& robot)
    : config(config::checkValid(get_config(robot))),
      robot_(robot),
      dsg_sender_(new DsgSender(config.dsg_sender, nh)) {
  auto group = nh.as<BaseInterface>()->create_callback_group(
      CallbackGroupType::MutuallyExclusive);
  mesh_delta_server_ = nh.create_service<MeshDeltaSrv>(
      "mesh_delta_query",
      [this](MeshDeltaRequest request, MeshDeltaResponse response) {
        processMeshDeltaQuery(request, response);
      },
      rclcpp::ServicesQoS(),
      group);

  const auto qos = rclcpp::QoS(100).transient_local();
  mesh_graph_pub_ =
      nh.create_publisher<PoseGraphTypeAdapter>("mesh_graph_incremental", qos);
  mesh_update_pub_ = nh.create_publisher<MeshDeltaMsg>("full_mesh_update", qos);
}

void RosFrontendPublisher::call(uint64_t timestamp_ns,
                                const SceneGraph& graph,
                                const FrontendOutput& output) const {
  // TODO(nathan) make sure pgmo stamps the deformation graph
  if (output.deformation_graph && mesh_graph_pub_->get_subscription_count()) {
    mesh_graph_pub_->publish(*output.deformation_graph);
  }

  if (output.mesh_update) {
    auto delta_msg = std::make_shared<MeshDeltaMsg>();
    kimera_pgmo::conversions::to_ros(*output.mesh_update, *delta_msg);
    delta_msg->header.frame_id = robot_.frames.odom;
    mesh_update_pub_->publish(*delta_msg);

    std::lock_guard<std::mutex> lock(delta_mutex_);
    const auto sequence = output.mesh_update->info.sequence_number;
    const bool inserted = stored_delta_.insert_or_assign(sequence, delta_msg).second;
    if (config.mesh_delta_queue_size) {
      if (!inserted) {
        delta_order_.erase(
            std::remove(delta_order_.begin(), delta_order_.end(), sequence),
            delta_order_.end());
      }

      delta_order_.push_back(sequence);
      if (delta_order_.size() > config.mesh_delta_queue_size) {
        stored_delta_.erase(delta_order_.front());
        delta_order_.pop_front();
      }
    }
  }

  dsg_sender_->sendGraph(graph, rclcpp::Time(timestamp_ns));
}

std::string RosFrontendPublisher::printInfo() const { return config::toString(config); }

void RosFrontendPublisher::processMeshDeltaQuery(const MeshDeltaRequest req,
                                                 MeshDeltaResponse resp) {
  HYDRA_LOG(INFO, "Received request for {} deltas...", req->sequence_numbers.size());
  std::lock_guard<std::mutex> lock(delta_mutex_);
  for (const auto& seq : req->sequence_numbers) {
    const auto found = stored_delta_.find(seq);
    if (found == stored_delta_.end()) {
      HYDRA_LOG(ERROR, "Mesh delta sequence {} not found", seq);
      continue;
    }

    resp->deltas.push_back(*found->second);
  }

  HYDRA_LOG(INFO, "Responding with {} deltas...", resp->deltas.size());
}

}  // namespace hydra
