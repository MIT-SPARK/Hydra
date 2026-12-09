// The contents of this file are originally from Panoptic-Mapping,
// under the following license:
//
// BSD 3-Clause License
// Copyright (c) 2021, ETHZ ASL
// All rights reserved.
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
// 1. Redistributions of source code must retain the above copyright notice, this
// list of conditions and the following disclaimer.
//
// 2. Redistributions in binary form must reproduce the above copyright notice,
// this list of conditions and the following disclaimer in the documentation
// and/or other materials provided with the distribution.
//
// 3. Neither the name of the copyright holder nor the names of its
// contributors may be used to endorse or promote products derived from
// this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
// DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
// FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
// DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
// SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
// CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
// OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
// OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
//
// See https://github.com/ethz-asl/panoptic_mapping for original code and paper
//
// Modifications (including work done by Lukas Schmid for Khronos) fall under the same
// license as Hydra and are subject to the following copyright and disclaimer:
//
// Copyright 2022 Massachusetts Institute of Technology.
// All Rights Reserved
//
// Research was sponsored by the United States Air Force Research Laboratory and
// the United States Air Force Artificial Intelligence Accelerator and was
// accomplished under Cooperative Agreement Number FA8750-19-2-1000. The views
// and conclusions contained in this document are those of the authors and should
// not be interpreted as representing the official policies, either expressed or
// implied, of the United States Air Force or the U.S. Government. The U.S.
// Government is authorized to reproduce and distribute reprints for Government
// purposes notwithstanding any copyright notation herein.
#include "hydra/input/camera.h"

#include <config_utilities/config.h>
#include <config_utilities/factory.h>
#include <config_utilities/parsing/yaml.h>

#include <algorithm>
#include <opencv2/core/utility.hpp>
#include <utility>
#include <vector>

#include "hydra/common/run_settings.h"
#include "hydra/utils/logging.h"

namespace hydra {
namespace {

static const auto registration =
    config::RegistrationWithConfig<Sensor, Camera, Camera::Config, std::string>(
        "camera");

}  // namespace

void declare_config(Camera::Config& config) {
  using namespace config;
  name("Camera");
  base<Sensor::Config>(config);
  field(config.width, "width", "px");
  field(config.height, "height", "px");
  field(config.cx, "cx", "px");
  field(config.cy, "cy", "px");
  field(config.fx, "fx", "px");
  field(config.fy, "fy", "px");

  check(config.width, GT, 0, "width");
  check(config.height, GT, 0, "height");
  checkCondition(std::isfinite(config.cx), "cx must be finite");
  checkCondition(std::isfinite(config.cy), "cy must be finite");
  check(config.fx, GT, 0, "fx");
  check(config.fy, GT, 0, "fy");
  checkCondition(std::isfinite(config.fx), "fx must be finite");
  checkCondition(std::isfinite(config.fy), "fy must be finite");
}

Eigen::Matrix3d Camera::Config::intrinsics() const {
  Eigen::Matrix3d matrix;
  matrix << fx, 0, cx, 0, fy, cy, 0, 0, 1;
  return matrix;
}

Camera::Camera(const Config& config, const std::string& name)
    : Sensor(config, name), config_(config::checkValid(config)) {
  // Pre-compute the view frustum (top, right, bottom, left, plane normals).
  const auto scale_factor = config_.fx / config_.fy;
  Eigen::Vector3f p1(-config_.cx, -config_.cy * scale_factor, config_.fx);
  Eigen::Vector3f p2(
      config_.width - config_.cx, -config_.cy * scale_factor, config_.fx);
  view_frustum_.row(0) = p1.cross(p2).normalized();

  p1 = Eigen::Vector3f(config_.width - config_.cx,
                       (config_.height - config_.cy) * scale_factor,
                       config_.fx);
  view_frustum_.row(1) = p2.cross(p1).normalized();

  p2 = Eigen::Vector3f(
      -config_.cx, (config_.height - config_.cy) * scale_factor, config_.fx);
  view_frustum_.row(2) = p1.cross(p2).normalized();

  p1 = Eigen::Vector3f(-config_.cx, -config_.cy * scale_factor, config_.fx);
  view_frustum_.row(3) = p2.cross(p1).normalized();
}

float Camera::getPointDepth(const Eigen::Vector3f& p) const { return p.z(); }

float Camera::computeRayDensity(float voxel_size, float depth) const {
  return config_.fx * config_.fy * std::pow(voxel_size / depth, 2.f);
}

bool Camera::finalizeRepresentations(InputData& input, bool force_world_frame) const {
  if (!input.vertex_map.empty()) {
    input.range_image = computeRangeImageFromPoints(
        input.vertex_map, &input.min_range, &input.max_range);
    return true;
  }

  if (input.depth_image.size() != cv::Size(config_.width, config_.height)) {
    return false;
  }

  const auto world_T_camera = input.getSensorPose().cast<float>();
  cv::Mat vertices(input.depth_image.size(), InputData::VertexMatType);
  cv::Mat ranges(input.depth_image.size(), InputData::RangeMatType);
  const auto fx_inv = 1.f / config_.fx;
  const auto fy_inv = 1.f / config_.fy;
  const auto trace_points = VerbosityConfig{}.enabled(4);
  const auto num_threads = RunSettings::instance().default_num_threads;
  std::vector<float> minima(input.depth_image.rows, std::numeric_limits<float>::max());
  std::vector<float> maxima(input.depth_image.rows,
                            std::numeric_limits<float>::lowest());
  const auto fill_rows = [&](const cv::Range& rows) {
    for (int row = rows.start; row < rows.end; ++row) {
      const auto depths = input.depth_image.ptr<float>(row);
      auto vertex_row = vertices.ptr<InputData::VertexType>(row);
      auto range_row = ranges.ptr<InputData::RangeType>(row);
      for (int col = 0; col < input.depth_image.cols; ++col) {
        const auto depth = depths[col];
        const Eigen::Vector3f local(
            depth * (static_cast<float>(col) - config_.cx) * fx_inv,
            depth * (static_cast<float>(row) - config_.cy) * fy_inv,
            depth);
        const auto point = force_world_frame ? (world_T_camera * local).eval() : local;
        vertex_row[col] = {point.x(), point.y(), point.z()};
        const auto range =
            depth == std::numeric_limits<float>::infinity() ? depth : local.norm();
        range_row[col] = range;
        minima[row] = std::min(minima[row], range);
        maxima[row] = std::max(maxima[row], range);
        if (trace_points) {
          HYDRA_VLOG(4,
                     "({}, {}), d={}, fx={}, fy={}, cx={}, cy={} -> {}",
                     col,
                     row,
                     depth,
                     fx_inv,
                     fy_inv,
                     config_.cx,
                     config_.cy,
                     point.transpose());
        }
      }
    }
  };
  const cv::Range rows(0, input.depth_image.rows);
  if (!trace_points && input.depth_image.total() >= 16384) {
    cv::parallel_for_(rows, fill_rows, num_threads);
  } else {
    fill_rows(rows);
  }

  input.vertex_map = std::move(vertices);
  input.range_image = std::move(ranges);
  if (force_world_frame) {
    input.points_in_world_frame = true;
  }

  input.min_range = *std::min_element(minima.begin(), minima.end());
  input.max_range = *std::max_element(maxima.begin(), maxima.end());
  return true;
}

bool Camera::projectPointToImagePlane(const Eigen::Vector3f& p_C,
                                      float& u,
                                      float& v) const {
  if (p_C.z() <= 0.f) {
    return false;
  }

  // all points are considered valid as long as the are contained in the image plane
  // with bounds [0, w] x [0, h]
  u = p_C.x() * config_.fx / p_C.z() + config_.cx;
  if (u > config_.width || u < 0) {
    return false;
  }

  v = p_C.y() * config_.fy / p_C.z() + config_.cy;
  if (v > config_.height || v < 0) {
    return false;
  }

  return true;
}

bool Camera::projectPointToImagePlane(const Eigen::Vector3f& p_C,
                                      int& u,
                                      int& v) const {
  float u_float = -1.0f;
  float v_float = -1.0f;
  if (!projectPointToImagePlane(p_C, u_float, v_float)) {
    return false;
  }

  u = std::floor(u_float);
  v = std::floor(v_float);
  if (u >= config_.width || u < 0 || v >= config_.height || v < 0) {
    return false;
  }

  return true;
}

bool Camera::pointIsInViewFrustum(const Eigen::Vector3f& point_C,
                                  float inflation_distance) const {
  if (point_C.z() < -inflation_distance) {
    return false;
  }

  if (point_C.norm() > config_.max_range + inflation_distance) {
    return false;
  }

  for (int i = 0; i < view_frustum_.rows(); ++i) {
    if (point_C.dot(view_frustum_.row(i)) < -inflation_distance) {
      return false;
    }
  }

  return true;
}

Eigen::Vector3f Camera::unprojectPixel(float u, float v, float z) const {
  return Eigen::Vector3f(
      z * (u - config_.cx) / config_.fx, z * (v - config_.cy) / config_.fy, z);
}

cv::Mat Camera::computeVertexMap(const cv::Mat& depth_image,
                                 const Eigen::Isometry3f* T_W_C) const {
  // Compute the 3D pointcloud from a depth image.
  cv::Mat vertices(depth_image.size(), InputData::VertexMatType);
  const float fx_inv = 1.f / config_.fx;
  const float fy_inv = 1.f / config_.fy;
  const auto trace_points = VerbosityConfig{}.enabled(4);
  for (int v = 0; v < depth_image.rows; v++) {
    for (int u = 0; u < depth_image.cols; u++) {
      const float depth = depth_image.at<float>(v, u);
      const Eigen::Vector3f p_C(depth * (static_cast<float>(u) - config_.cx) * fx_inv,
                                depth * (static_cast<float>(v) - config_.cy) * fy_inv,
                                depth);
      const auto p_W = T_W_C ? ((*T_W_C) * p_C).eval() : p_C;
      if (trace_points) {
        HYDRA_VLOG(4,
                   "({}, {}), d={}, fx={}, fy={}, cx={}, cy={} -> {}",
                   u,
                   v,
                   depth,
                   fx_inv,
                   fy_inv,
                   config_.cx,
                   config_.cy,
                   p_W.transpose());
      }

      auto& vertex = vertices.at<InputData::VertexType>(v, u);
      vertex[0] = p_W.x();
      vertex[1] = p_W.y();
      vertex[2] = p_W.z();
    }
  }

  return vertices;
}

cv::Mat Camera::computeRangeImage(const cv::Mat& depth_image,
                                  float* min_range,
                                  float* max_range) const {
  // Compute the range (=radial distance) from the pointcloud.
  cv::Mat range_image(depth_image.size(), InputData::RangeMatType);
  const float fx_inv = 1.0f / config_.fx;
  const float fy_inv = 1.0f / config_.fy;
  if (min_range) {
    *min_range = std::numeric_limits<float>::max();
  }

  if (max_range) {
    *max_range = std::numeric_limits<float>::lowest();
  }

  for (int v = 0; v < depth_image.rows; v++) {
    for (int u = 0; u < depth_image.cols; u++) {
      const float depth = depth_image.at<float>(v, u);
      const Eigen::Vector3f p_C(depth * (static_cast<float>(u) - config_.cx) * fx_inv,
                                depth * (static_cast<float>(v) - config_.cy) * fy_inv,
                                depth);
      // keep +inf depth (no return) as +inf range: on the principal row / column the
      // norm would be NaN (0 * inf)
      const float range =
          depth == std::numeric_limits<float>::infinity() ? depth : p_C.norm();
      range_image.at<InputData::RangeType>(v, u) = range;
      if (min_range) {
        *min_range = std::min(*min_range, range);
      }

      if (max_range) {
        *max_range = std::max(*max_range, range);
      }
    }
  }

  return range_image;
}

cv::Mat Camera::computeRangeImageFromPoints(const cv::Mat& points,
                                            float* min_range,
                                            float* max_range) {
  // Compute the range (=radial distance) from the pointcloud.
  cv::Mat range_image(points.size(), InputData::RangeMatType);
  if (min_range) {
    *min_range = std::numeric_limits<float>::max();
  }

  if (max_range) {
    *max_range = std::numeric_limits<float>::lowest();
  }

  for (int v = 0; v < points.rows; v++) {
    for (int u = 0; u < points.cols; u++) {
      const auto& point = points.at<InputData::VertexType>(v, u);
      const float x = point[0];
      const float y = point[1];
      const float z = point[2];
      const auto range = std::sqrt(x * x + y * y + z * z);
      range_image.at<InputData::RangeType>(v, u) = range;
      if (min_range) {
        *min_range = std::min(*min_range, range);
      }

      if (max_range) {
        *max_range = std::max(*max_range, range);
      }
    }
  }

  return range_image;
}

YAML::Node Camera::dump() const {
  return config::toYaml(config::VirtualConfig<Sensor>(config_));
}

}  // namespace hydra
