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
#include <spark_dsg/node_symbol.h>

#include <cstddef>
#include <memory>
#include <set>
#include <vector>

#include "hydra/common/output_sink.h"
#include "hydra/common/robot_config.h"
#include "hydra/frontend/graph_builder_functor.h"
#include "hydra/utils/verbosity_config.h"

namespace hydra {

class SurfacePlaceExtractor : public GraphBuilderFunctor {
 public:
  using Sink = OutputSink<uint64_t, const spark_dsg::SceneGraph&>;

  struct Config : VerbosityConfig {
    Config();
    std::string layer = spark_dsg::DsgLayers::MESH_PLACES;
    char prefix = 'Q';
    double pure_final_place_size = 3;
    //! Support cell width in meters, independent of mesh block boundaries.
    double cell_size = 0.1;
    //! Minimum occupied-cell fraction of a completed region's convex hull.
    double min_shape_coverage = 0.75;
    size_t min_final_place_points = 10;
    double place_overlap_threshold = 0.1;
    double place_max_neighbor_z_diff = 0.5;
    double connection_ellipse_scale_factor = 1;
    std::vector<Sink::Factory> sinks;
  } const config;

  SurfacePlaceExtractor(const Config& config,
                        const std::set<uint32_t>& labels,
                        const RobotConfig& robot = {});
  ~SurfacePlaceExtractor() override;

  void call(const ActiveWindowOutput& msg,
            SharedDsgInfo& dsg,
            FrontendOutput& output,
            const VolumetricWindow* window) override;

  //! Publish graph sinks after concurrent frontend updates finish.
  void callPostUpdate(SharedDsgInfo& dsg, FrontendOutput& output) override;

 protected:
  Sink::List sinks_;

  size_t regionsRebuilt() const;
  size_t cachedPlaces() const;
  size_t activeColumns() const;
  size_t retainedVertices() const;
  bool stateEmpty() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

void declare_config(SurfacePlaceExtractor::Config& config);

}  // namespace hydra
