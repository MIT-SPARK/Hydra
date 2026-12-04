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
#include "hydra/input/image_adapters.h"

#include <config_utilities/config.h>
#include <config_utilities/factory.h>
#include <config_utilities/types/eigen_matrix.h>
#include <config_utilities/validation.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <opencv2/calib3d.hpp>
#include <opencv2/core/eigen.hpp>
#include <opencv2/imgproc.hpp>
#include <optional>
#include <stdexcept>

#include "hydra/input/camera.h"

namespace hydra {
namespace {

const auto depth_registration =
    config::RegistrationWithConfig<InputAdapter,
                                   DepthImageRectifier,
                                   DepthImageRectifier::Config>("DepthImageRectifier");
const auto image_registration =
    config::RegistrationWithConfig<InputAdapter,
                                   ImageUndistorter,
                                   ImageUndistorter::Config>("ImageUndistorter");

void checkCalibration(const Eigen::Matrix3d& intrinsics,
                      const std::vector<double>& distortion) {
  config::checkCondition(intrinsics.allFinite() && intrinsics(0, 0) > 0 &&
                             intrinsics(1, 1) > 0 && intrinsics(0, 1) == 0 &&
                             intrinsics(1, 0) == 0 &&
                             intrinsics.row(2).isApprox(Eigen::RowVector3d(0, 0, 1)),
                         "intrinsics must be a finite pinhole calibration");
  const auto count = distortion.size();
  config::checkCondition(count == 0 || count == 4 || count == 5 || count == 8 ||
                             count == 12 || count == 14,
                         "distortion must have 0, 4, 5, 8, 12, or 14 coefficients");
  config::checkCondition(std::all_of(distortion.begin(),
                                     distortion.end(),
                                     [](double value) { return std::isfinite(value); }),
                         "distortion coefficients must be finite");
}

cv::Matx33d cameraMatrix(const Camera::Config& config) {
  return {config.fx, 0, config.cx, 0, config.fy, config.cy, 0, 0, 1};
}

const Camera& outputCamera(const InputData& data) {
  const auto camera = dynamic_cast<const Camera*>(&data.getSensor());
  if (!camera) {
    throw std::invalid_argument("Image adapters require a camera output sensor");
  }

  return *camera;
}

void requireUnfinalized(const InputData& data) {
  if (!data.vertex_map.empty() || !data.range_image.empty()) {
    throw std::invalid_argument("Image adapters must run before input finalization");
  }
}

void requireColorAlignment(const InputData& data) {
  std::optional<cv::Size> size;
  for (const auto image : {&data.color_image,
                           &data.color_mask,
                           &data.label_image,
                           &data.instance_image,
                           &data.traversability_image}) {
    if (image->empty()) {
      continue;
    }

    if (size && *size != image->size()) {
      throw std::invalid_argument(
          "Undistorted image fields must share the source color calibration");
    }

    size = image->size();
  }
}

cv::Mat remapImage(const cv::Mat& image,
                   const cv::Mat& x,
                   const cv::Mat& y,
                   int interpolation) {
  if (image.empty()) {
    return {};
  }

  cv::Mat result;
  cv::remap(image, result, x, y, interpolation, cv::BORDER_CONSTANT, cv::Scalar(0));
  return result;
}

}  // namespace

void declare_config(DepthImageRectifier::Config& config) {
  using namespace config;
  name("DepthImageRectifier");
  field(config.intrinsics, "intrinsics");
  field(config.distortion, "distortion");
  field(config.target_T_source, "target_T_source");
  checkCalibration(config.intrinsics, config.distortion);
  const auto rotation = config.target_T_source.topLeftCorner<3, 3>();
  checkCondition(
      config.target_T_source.allFinite() &&
          (rotation.transpose() * rotation)
              .isApprox(Eigen::Matrix3d::Identity(), 1.0e-5) &&
          std::abs(rotation.determinant() - 1.0) < 1.0e-5 &&
          config.target_T_source.row(3).isApprox(Eigen::RowVector4d(0, 0, 0, 1)),
      "target_T_source must be a finite rigid transform");
}

void declare_config(ImageUndistorter::Config& config) {
  using namespace config;
  name("ImageUndistorter");
  field(config.intrinsics, "intrinsics");
  field(config.distortion, "distortion");
  checkCalibration(config.intrinsics, config.distortion);
}

DepthImageRectifier::DepthImageRectifier(const Config& config)
    : config(config::checkValid(config)) {}

void DepthImageRectifier::update(InputData& data) const {
  requireUnfinalized(data);
  if (data.depth_image.type() != CV_32FC1 && data.depth_image.type() != CV_16UC1) {
    throw std::invalid_argument(
        "Depth rectification requires float meters or uint16 millimeters");
  }

  std::vector<cv::Point2d> pixels;
  pixels.reserve(data.depth_image.total());
  for (int row = 0; row < data.depth_image.rows; ++row) {
    for (int col = 0; col < data.depth_image.cols; ++col) {
      pixels.emplace_back(col, row);
    }
  }

  cv::Mat intrinsic;
  cv::eigen2cv(config.intrinsics, intrinsic);
  std::vector<cv::Point2d> rays;
  cv::undistortPoints(pixels, rays, intrinsic, config.distortion);
  cv::Mat points(data.depth_image.size(),
                 CV_32FC3,
                 cv::Scalar::all(std::numeric_limits<float>::quiet_NaN()));
  for (int row = 0; row < data.depth_image.rows; ++row) {
    for (int col = 0; col < data.depth_image.cols; ++col) {
      const auto depth = data.depth_image.type() == CV_32FC1
                             ? data.depth_image.at<float>(row, col)
                             : data.depth_image.at<uint16_t>(row, col) * 1.0e-3;
      if (!std::isfinite(depth) || depth <= 0) {
        continue;
      }

      const auto& ray = rays[row * data.depth_image.cols + col];
      points.at<cv::Vec3f>(row, col) = cv::Vec3f(ray.x * depth, ray.y * depth, depth);
    }
  }

  data.depth_image =
      outputCamera(data).projectPoints(points, {}, config.target_T_source).first;
}

ImageUndistorter::ImageUndistorter(const Config& config)
    : config(config::checkValid(config)) {}

void ImageUndistorter::update(InputData& data) const {
  requireUnfinalized(data);
  requireColorAlignment(data);
  const auto& target = outputCamera(data).getConfig();
  cv::Mat intrinsic;
  cv::eigen2cv(config.intrinsics, intrinsic);
  cv::Mat x, y;
  cv::initUndistortRectifyMap(intrinsic,
                              config.distortion,
                              cv::Mat(),
                              cameraMatrix(target),
                              cv::Size(target.width, target.height),
                              CV_32FC1,
                              x,
                              y);
  const auto color = remapImage(data.color_image, x, y, cv::INTER_LINEAR);
  const auto mask = remapImage(data.color_mask, x, y, cv::INTER_NEAREST);
  const auto labels = remapImage(data.label_image, x, y, cv::INTER_NEAREST);
  const auto instances = remapImage(data.instance_image, x, y, cv::INTER_NEAREST);
  const auto traversability =
      remapImage(data.traversability_image, x, y, cv::INTER_NEAREST);
  data.color_image = color;
  data.color_mask = mask;
  data.label_image = labels;
  data.instance_image = instances;
  data.traversability_image = traversability;
}

}  // namespace hydra
