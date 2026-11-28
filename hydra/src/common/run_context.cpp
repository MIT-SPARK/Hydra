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
#include "hydra/common/run_context.h"

#include <config_utilities/config.h>
#include <config_utilities/types/path.h>
#include <config_utilities/validation.h>

#include "hydra/common/run_settings.h"
#include "hydra/utils/logging.h"

namespace hydra {

void declare_config(ArtifactConfig& config) {
  using namespace config;
  name("ArtifactConfig");
  field(config.frontend_graph, "frontend_graph");
  field(config.frontend_mesh, "frontend_mesh");
  field(config.graph_with_mesh, "graph_with_mesh");
  field(config.binary_graph, "binary_graph");
  field(config.separate_mesh, "separate_mesh");
  field(config.binary_mesh, "binary_mesh");
  field(config.deformation_graph, "deformation_graph");
  field(config.raw_timing, "raw_timing");
}

void declare_config(RunContext::Config& config) {
  using namespace config;
  name("RunContext::Config");
  field(config.robot, "robot", false);
  field(config.settings, "settings", false);
  field<Path>(config.log_path, "log_path");
  field(config.log_to_file, "log_to_file");
  field(config.output, "output");
  field(config.artifacts, "artifacts");
  field(config.log_max_bytes, "log_max_bytes");
  field(config.log_max_files, "log_max_files");
  field(config.labelspace, "labelspace");
  field(config.semantic_layers, "semantic_layers");
  field(config.graph, "graph");
  checkCondition(!config.log_to_file || !config.log_path.empty(),
                 "log_to_file requires a nonempty log_path");
}

RunContext::RunContext(const Config& config)
    : config(config::checkValid(config)), logs(config.log_path, config.output) {
  activate();
  labelspace_ = config.labelspace.create();
}

void RunContext::activate() const {
  RunSettings::init(config.settings);
  const auto directory = config.log_to_file
                             ? std::optional<std::string>{logs.path().string()}
                             : std::nullopt;
  logging::setRunLogDirectory(directory, config.log_max_bytes, config.log_max_files);
}

RobotPrefixConfig RunContext::robot_prefix() const { return config.robot.prefix(); }

const Labelspace& RunContext::labelspace() const { return *labelspace_; }

}  // namespace hydra
