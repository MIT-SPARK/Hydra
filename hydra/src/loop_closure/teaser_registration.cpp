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
#include "teaser_registration.h"

#include <config_utilities/config.h>
#include <config_utilities/types/enum.h>
#include <spark_dsg/node_symbol.h>
#include <spark_dsg/scene_graph.h>

#include <fstream>
#include <iomanip>

#include "hydra/utils/timing_utilities.h"

namespace teaser {

using InlierSelectionMode = RobustRegistrationSolver::INLIER_SELECTION_MODE;

void declare_config(RobustRegistrationSolver::Params& conf) {
  using namespace config;
  name("RobustRegistrationSolver::Params");
  field(conf.estimate_scaling, "estimate_scaling");
  field(conf.cbar2, "cbar2");
  field(conf.rotation_gnc_factor, "rotation_gnc_factor");
  field(conf.rotation_max_iterations, "rotation_max_iterations");
  field(conf.kcore_heuristic_threshold, "kcore_heuristic_threshold");
  enum_field(conf.inlier_selection_mode,
             "inlier_selection_mode",
             {{InlierSelectionMode::PMC_EXACT, "PMC_EXACT"},
              {InlierSelectionMode::PMC_HEU, "PMC_HEU"},
              {InlierSelectionMode::KCORE_HEU, "KCORE_HEU"},
              {InlierSelectionMode::NONE, "NONE"}});
  field(conf.max_clique_time_limit, "max_clique_time_limit");
}

}  // namespace teaser

namespace hydra::lcd {

namespace {

using hydra::timing::ScopedTimer;
using spark_dsg::AgentNodeAttributes;
using spark_dsg::displayNodeSymbolContainer;
using spark_dsg::DsgLayers;
using spark_dsg::NodeId;
using spark_dsg::NodeSymbol;
using spark_dsg::SceneGraph;

struct AgentNodePose {
  bool valid = false;
  gtsam::Pose3 world_T_body;
  NodeId id;
};

AgentNodePose getAgentPose(const SceneGraph& graph, NodeId root_id) {
  if (!graph.hasNode(root_id)) {
    return {};
  }

  const auto& root_node = graph.getNode(root_id);
  for (const auto& root_child : root_node.children()) {
    const auto& child = graph.getNode(root_child);
    if (!child.layer.partition) {
      continue;  // skip non-agent nodes
    }

    const auto& attrs = child.attributes<AgentNodeAttributes>();
    return {true,
            gtsam::Pose3(gtsam::Rot3(attrs.world_R_body), attrs.position),
            root_child};
  }

  return {};
}

AgentNodePose getQueryPose(const SceneGraph& graph, NodeId query_agent_id) {
  const auto& attrs = graph.getNode(query_agent_id).attributes<AgentNodeAttributes>();
  return {true,
          gtsam::Pose3(gtsam::Rot3(attrs.world_R_body), attrs.position),
          query_agent_id};
}

std::string getPoseRepr(const gtsam::Pose3& pose,
                        int translation_precision = 4,
                        int rotation_precision = 4) {
  const Eigen::IOFormat format(
      translation_precision, Eigen::DontAlignCols, ", ", ", ", "", "", "[", "]");
  std::stringstream ss;
  ss << std::setprecision(rotation_precision) << std::fixed
     << "<R=" << pose.rotation().toQuaternion()
     << ", t=" << pose.translation().format(format) << ">";
  return ss.str();
}

RegistrationSolution getFullSolutionFromLayer(const SceneGraph& graph,
                                              const LayerRegistrationSolution& solution,
                                              NodeId query_agent_id,
                                              NodeId match_root) {
  if (!solution.valid || solution.inliers.empty()) {
    return {};
  }

  auto from_pose_info = getQueryPose(graph, query_agent_id);
  auto to_pose_info = getAgentPose(graph, match_root);

  if (!from_pose_info.valid || !to_pose_info.valid) {
    return {};
  }

  gtsam::Pose3 to_T_from = to_pose_info.world_T_body.inverse() * solution.dest_T_src *
                           from_pose_info.world_T_body;

  VLOG(3) << "[DSG_LCD] Solution of " << NodeSymbol(query_agent_id).str() << " -> "
          << NodeSymbol(to_pose_info.id).str() << ":";
  VLOG(3) << "  - world_T_from: " << getPoseRepr(from_pose_info.world_T_body);
  VLOG(3) << "  - world_T_to:   " << getPoseRepr(to_pose_info.world_T_body);
  VLOG(3) << "  - dest_T_src:   " << getPoseRepr(solution.dest_T_src);
  VLOG(3) << "  - to_T_from:    " << getPoseRepr(to_T_from);

  return {true,
          from_pose_info.id,
          to_pose_info.id,
          to_T_from.translation(),
          to_T_from.rotation().toQuaternion(),
          -1};
}

void logRegistrationProblem(const std::string& path_prefix,
                            const SceneGraph& dsg,
                            const LayerRegistrationSolution& solution,
                            const DsgRegistrationInput& match,
                            NodeId query_agent_id) {
  static size_t registration_index = 0;
  std::stringstream ss;
  ss << path_prefix << registration_index << ".json";
  ++registration_index;

  std::ofstream outfile(ss.str());
  outfile << "query_id: " << query_agent_id << std::endl;
  outfile << "query_set: " << displayNodeSymbolContainer(match.query_nodes)
          << std::endl;
  outfile << "match_set: " << displayNodeSymbolContainer(match.match_nodes)
          << std::endl;

  auto match_pose_info = getAgentPose(dsg, match.match_root);
  outfile << "match_id: " << match_pose_info.id << std::endl;
  outfile << "world_q_match: " << match_pose_info.world_T_body.rotation().toQuaternion()
          << std::endl;
  outfile << "world_t_match: " << match_pose_info.world_T_body.translation()
          << std::endl;
  outfile << "match_valid: " << match_pose_info.valid << std::endl;

  outfile << "solution_valid: " << solution.valid << std::endl;
  outfile << "dest_q_src: " << solution.dest_T_src.rotation().toQuaternion()
          << std::endl;
  outfile << "dest_t_src: " << solution.dest_T_src.translation() << std::endl;

  // TODO(nathan) output position data
}

}  // namespace

void declare_config(TeaserRegistrationConfig& conf) {
  using namespace config;
  name("TeaserRegistrationConfig");
  field(conf.solver, "solver");
  field(conf.min_correspondences, "min_correspondences");
  field(conf.min_inliers, "min_inliers");
  field(conf.max_same_nodes, "max_same_nodes");
  field(conf.log_registration_problem, "log_registration_problem");
  field(conf.registration_output_path, "registration_output_path");
  field(conf.recreate_subgraph, "recreate_subgraph");
  if (conf.recreate_subgraph) {
    field(conf.subgraph_extraction, "subgraph_extraction");
  }
}

config::VirtualConfig<DsgRegistrationSolver, true> defaultTeaserRegistration() {
  ensureTeaserSolverRegistered();
  return config::VirtualConfig<DsgRegistrationSolver, true>(TeaserRegistrationConfig{});
}

void applyLegacyTeaserSettings(
    config::VirtualConfig<DsgRegistrationSolver, true>& config,
    const YAML::Node& settings,
    const YAML::Node& overrides) {
  const auto current = config.getUnderlying<TeaserRegistrationConfig>();
  if (!current) {
    return;
  }

  YAML::Node fallback(YAML::NodeType::Map);
  for (const auto& entry : settings) {
    if (entry.first.IsScalar() &&
        (!overrides.IsMap() || !overrides[entry.first.Scalar()])) {
      fallback[entry.first.Scalar()] = entry.second;
    }
  }

  auto registration = *current;
  config::internal::Visitor::setValues(
      registration.solver, fallback, true, "", "", false);
  config.set(registration);
}

DsgTeaserSolver::DsgTeaserSolver(const TeaserRegistrationConfig& config,
                                 std::string layer)
    : layer_id(std::move(layer)),
      config(config),
      timer_prefix("lcd/" + layer_id + "_registration"),
      log_prefix(config.registration_output_path + "/" + layer_id + "_registration_"),
      solver(config.solver) {}

RegistrationSolution DsgTeaserSolver::solve(const SceneGraph& dsg,
                                            const DsgRegistrationInput& match,
                                            NodeId query_agent_id) const {
  // TODO(nathan) helper function in dsg
  const uint64_t timestamp =
      dsg.getNode(query_agent_id).attributes<AgentNodeAttributes>().timestamp.count();
  ScopedTimer timer(timer_prefix, timestamp, true, 2, false);

  LayerRegistrationProblem<std::set<NodeId>> problem;
  if (config.recreate_subgraph) {
    const bool is_places = layer_id == DsgLayers::PLACES;
    problem.src_nodes =
        getSubgraphNodes(config.subgraph_extraction, dsg, match.query_root, is_places);
    problem.dest_nodes =
        getSubgraphNodes(config.subgraph_extraction, dsg, match.match_root, is_places);
  } else {
    problem.src_nodes = match.query_nodes;
    problem.dest_nodes = match.match_nodes;
  }

  if (problem.src_nodes.size() <= 3 || problem.dest_nodes.size() <= 3) {
    if (problem.src_nodes.empty()) {
      LOG(ERROR) << "Invalid query: " << NodeSymbol(match.query_root).str();
    } else {
      LOG(ERROR) << "Invalid match: " << NodeSymbol(match.match_root).str();
    }

    return {};
  }

  size_t num_same = 0;
  for (const auto& qnode : problem.src_nodes) {
    if (problem.dest_nodes.count(qnode)) {
      ++num_same;
    }
  }

  if (num_same >= config.max_same_nodes) {
    VLOG(2) << "Rejecting registration: " << num_same << " / " << config.max_same_nodes
            << " shared nodes";
    return {};
  }

  const auto& layer = dsg.getLayer(layer_id);
  LayerRegistrationSolution solution;
  if (config.use_pairwise_registration) {
    solution = registerDsgLayerPairwise(config, solver, problem, layer);
  } else {
    solution = registerDsgLayerSemantic(config, solver, problem, layer);
  }

  if (config.log_registration_problem) {
    logRegistrationProblem(log_prefix, dsg, solution, match, query_agent_id);
  }

  return getFullSolutionFromLayer(dsg, solution, query_agent_id, match.match_root);
}

}  // namespace hydra::lcd
