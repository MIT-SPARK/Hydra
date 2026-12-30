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
#include "hydra/frontend/surface_place_extractor.h"

#include <config_utilities/config.h>
#include <config_utilities/factory.h>
#include <config_utilities/types/conversions.h>
#include <config_utilities/validation.h>

#include <cmath>
#include <limits>

#include "surface_place_extractor_impl.h"

namespace hydra {
namespace {

const auto registration = config::RegistrationWithConfig<SurfacePlaceExtractor,
                                                         SurfacePlaceExtractor,
                                                         SurfacePlaceExtractor::Config,
                                                         std::set<uint32_t>,
                                                         RobotConfig>("place_2d");

}  // namespace

void declare_config(SurfacePlaceExtractor::Config& config) {
  using namespace config;
  name("SurfacePlaceExtractor::Config");
  base<VerbosityConfig>(config);
  field(config.layer, "layer");
  field<CharConversion>(config.prefix, "prefix");
  field(config.pure_final_place_size, "pure_final_place_size", "m");
  field(config.cell_size, "cell_size", "m");
  field(config.min_shape_coverage, "min_shape_coverage");
  field(config.min_final_place_points, "min_final_place_points");
  field(config.place_overlap_threshold, "place_overlap_threshold");
  field(config.place_max_neighbor_z_diff, "place_max_neighbor_z_diff", "m");
  field(config.connection_ellipse_scale_factor, "connection_ellipse_scale_factor");
  field(config.sinks, "sinks");
  check(config.pure_final_place_size, GT, 0.0, "pure_final_place_size");
  check(config.place_max_neighbor_z_diff, GT, 0.0, "place_max_neighbor_z_diff");
  check(config.connection_ellipse_scale_factor,
        GT,
        0.0,
        "connection_ellipse_scale_factor");
  check(config.cell_size, GT, 0.0, "cell_size");
  check(config.cell_size, LE, config.pure_final_place_size, "cell_size");
  check(config.min_shape_coverage, GT, 0.0, "min_shape_coverage");
  check(config.min_shape_coverage, LE, 1.0, "min_shape_coverage");
  checkCondition(std::isfinite(config.cell_size), "finite cell size");
  check(config.min_final_place_points, GE, 3, "min_final_place_points");
  checkCondition(std::isfinite(config.pure_final_place_size), "finite place size");
  checkCondition(std::isfinite(config.place_max_neighbor_z_diff),
                 "finite height threshold");
  checkCondition(std::isfinite(config.connection_ellipse_scale_factor),
                 "finite ellipse scale");
  const auto radius =
      1 + std::ceil(std::sqrt(2.0) * (1 + config.connection_ellipse_scale_factor));
  checkCondition(radius < std::numeric_limits<int>::max(),
                 "connection search radius fits an integer");
}

SurfacePlaceExtractor::Config::Config() : VerbosityConfig("surface_places") {}

SurfacePlaceExtractor::SurfacePlaceExtractor(const Config& config,
                                             const std::set<uint32_t>& labels,
                                             const RobotConfig& robot)
    : config(config::checkValid(config)),
      impl_(std::make_unique<Impl>(this->config, labels, robot)) {}

SurfacePlaceExtractor::~SurfacePlaceExtractor() = default;

void SurfacePlaceExtractor::call(const ActiveWindowOutput& msg,
                                 SharedDsgInfo& dsg,
                                 FrontendOutput&,
                                 const VolumetricWindow*) {
  auto changes = impl_->computeChanges(msg);
  impl_->applyChanges(changes, dsg);
}

void SurfacePlaceExtractor::callPostUpdate(SharedDsgInfo& dsg, FrontendOutput& output) {
  Sink::callAll(impl_->sinks, output.timestamp_ns, *dsg.graph);
}

}  // namespace hydra
