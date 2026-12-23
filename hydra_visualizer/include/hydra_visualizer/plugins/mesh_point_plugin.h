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

#include <memory>

#include "hydra_visualizer/plugins/layer_plugin.h"

namespace config {
template <typename ConfigT>
struct DynamicConfig;
}  // namespace config

namespace hydra {

/**
 * @brief Draw owned surface samples or mesh vertices referenced by objects
 *
 * Surface samples use node colors and do not require a graph mesh.
 */
class MeshPointPlugin : public LayerPlugin {
 public:
  struct Config {
    //! Draw size for mesh points
    double point_size = 0.02;
    //! Use spheres for mesh points instead of cubes
    bool use_spheres = false;
    //! Use the node color instead of the mesh color
    bool use_node_color = true;
    //! Alpha for mesh points
    double alpha = 1.0;
  };

  MeshPointPlugin(const Config& config, const std::string& ns);
  ~MeshPointPlugin() override;
  MeshPointPlugin(MeshPointPlugin&&);
  MeshPointPlugin& operator=(MeshPointPlugin&&);

  void draw(const std_msgs::msg::Header& header,
            const visualizer::DrawingContext& context,
            const spark_dsg::SceneGraphLayer& layer,
            const spark_dsg::Mesh* mesh,
            visualization_msgs::msg::MarkerArray& msg,
            MarkerTracker& tracker) override;

  YAML::Node dumpConfig() const override;

 private:
  std::string ns_;
  std::unique_ptr<config::DynamicConfig<Config>> config_;
};

void declare_config(MeshPointPlugin::Config& config);

}  // namespace hydra
