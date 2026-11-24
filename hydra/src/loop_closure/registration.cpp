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
#include "hydra/loop_closure/registration.h"

#include <config_utilities/virtual_config.h>

#include "hydra_build_config.h"
#if HYDRA_USE_TEASER
#include "teaser_registration.h"
#endif

namespace hydra::lcd {
#if HYDRA_USE_TEASER
namespace {

const auto& teaserSolverRegistration() {
  static const config::RegistrationWithConfig<DsgRegistrationSolver,
                                              DsgTeaserSolver,
                                              TeaserRegistrationConfig,
                                              std::string>
      registration("teaser");
  return registration;
}

// Keep TEASER discoverable through the direct factory APIs after startup.
const auto& startup_registration = teaserSolverRegistration();

}  // namespace

void ensureTeaserSolverRegistered() { teaserSolverRegistration(); }
#endif

DsgRegistrationSolver::~DsgRegistrationSolver() = default;

template <bool Optional>
void declare_config(config::VirtualConfig<DsgRegistrationSolver, Optional>& config) {
#if HYDRA_USE_TEASER
  ensureTeaserSolverRegistered();
#endif
  config::declare_config<DsgRegistrationSolver, Optional>(config);
}

template void declare_config(config::VirtualConfig<DsgRegistrationSolver, false>&);
template void declare_config(config::VirtualConfig<DsgRegistrationSolver, true>&);

LayerRegistrationSolution registerDsgLayer(
    const LayerRegistrationConfig& config,
    teaser::RobustRegistrationSolver& solver,
    const LayerRegistrationProblem& problem,
    const spark_dsg::SceneGraphLayer& src,
    const CorrespondenceFunc& correspondence_func) {
  std::vector<std::pair<spark_dsg::NodeId, spark_dsg::NodeId>> correspondences;
  correspondences.reserve(problem.src_nodes.size() * problem.dest_nodes.size());

  if (problem.src_mutex) {
    problem.src_mutex->lock();
  }

  if (problem.dest_mutex) {
    problem.dest_mutex->lock();
  }

  const auto& dest = problem.dest_layer ? *problem.dest_layer : src;

  const auto src_pruned = pruneSet(src, problem.src_nodes);
  if (!src_pruned.empty()) {
    MLOG(2,
         "Found invalid source nodes in registration: {}",
         spark_dsg::displayNodeSymbolContainer(src_pruned));
  }

  const auto dest_pruned = pruneSet(dest, problem.dest_nodes);
  if (!dest_pruned.empty()) {
    MLOG(2,
         "Found invalid destination nodes in registration: {}",
         spark_dsg::displayNodeSymbolContainer(dest_pruned));
  }

  for (const auto& src_id : problem.src_nodes) {
    auto src_node_opt = src.findNode(src_id);
    HYDRA_CHECK(src_node_opt);
    const auto& src_node = *src_node_opt;

    for (const auto& dest_id : problem.dest_nodes) {
      auto dest_node_opt = dest.findNode(dest_id);
      HYDRA_CHECK(dest_node_opt);
      const auto& dest_node = *dest_node_opt;

      if (correspondence_func(src_node, dest_node)) {
        correspondences.emplace_back(src_id, dest_id);
      }
    }
  }

  if (problem.src_mutex) {
    problem.src_mutex->unlock();
  }

  if (problem.dest_mutex) {
    problem.dest_mutex->unlock();
  }

  Eigen::Matrix<double, 3, Eigen::Dynamic> src_points(3, correspondences.size());
  Eigen::Matrix<double, 3, Eigen::Dynamic> dest_points(3, correspondences.size());
  for (size_t i = 0; i < correspondences.size(); ++i) {
    const auto correspondence = correspondences[i];
    src_points.col(i) = src.getNode(correspondence.first).attributes().position;
    dest_points.col(i) = dest.getNode(correspondence.second).attributes().position;
  }

  if (correspondences.size() < config.min_correspondences) {
    MLOG(2,
         "not enough correspondences for registration at layer {}: {} / {}",
         src.id,
         correspondences.size(),
         config.min_correspondences);
    return {};
  }

  MLOG(5, "=======================================================");
  MLOG(5, "Source: \n{}", src_points);
  MLOG(5, "Dest: \n{}", dest_points);

  MLOG(1,
       "Registering layer {} with {} correspondences out of {} source and {} "
       "destination nodes",
       src.id,
       correspondences.size(),
       problem.src_nodes.size(),
       problem.dest_nodes.size());

  auto params = solver.getParams();
  solver.reset(params);

  teaser::RegistrationSolution result = solver.solve(src_points, dest_points);
  if (!result.valid) {
    return {};
  }

  std::vector<std::pair<spark_dsg::NodeId, spark_dsg::NodeId>> valid_correspondences;
  valid_correspondences.reserve(
      std::min(problem.src_nodes.size(), problem.dest_nodes.size()));

  auto inliers = solver.getInlierMaxClique();
  if (inliers.size() < config.min_inliers) {
    MLOG(2,
         "Not enough inliers for registration at layer {}: {} / {}",
         src.id,
         inliers.size(),
         config.min_inliers);
    return {};
  }

  for (const auto& index : inliers) {
    HYDRA_CHECK_LT(static_cast<size_t>(index), correspondences.size());
    valid_correspondences.push_back(correspondences.at(index));
  }

  return {true,
          gtsam::Pose3(gtsam::Rot3(result.rotation), result.translation),
          valid_correspondences};
}

LayerRegistrationSolution registerDsgLayerPairwise(
    const LayerRegistrationConfig& config,
    teaser::RobustRegistrationSolver& solver,
    const LayerRegistrationProblem& problem,
    const spark_dsg::SceneGraphLayer& src) {
  return registerDsgLayer(
      config, solver, problem, src, [](const auto&, const auto&) { return true; });
}

LayerRegistrationSolution registerDsgLayerSemantic(
    const LayerRegistrationConfig& config,
    teaser::RobustRegistrationSolver& solver,
    const LayerRegistrationProblem& problem,
    const spark_dsg::SceneGraphLayer& src) {
  return registerDsgLayer(
      config,
      solver,
      problem,
      src,
      [](const spark_dsg::SceneGraphNode& src_node,
         const spark_dsg::SceneGraphNode& dest_node) {
        return src_node.attributes<spark_dsg::SemanticNodeAttributes>()
                   .semantic_label ==
               dest_node.attributes<spark_dsg::SemanticNodeAttributes>().semantic_label;
      });
}

}  // namespace hydra::lcd
