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
#include "hydra/input/input_data.h"

#include <config_utilities/config.h>
#include <config_utilities/types/eigen_matrix.h>
#include <config_utilities/types/enum.h>
#include <config_utilities/validation.h>

#include <opencv2/core/utility.hpp>
#include <opencv2/imgproc.hpp>
#include <stdexcept>
#include <utility>

#include "hydra/common/labelspace.h"
#include "hydra/common/run_settings.h"
#include "hydra/input/camera.h"
#include "hydra/input/input_data_io.h"
#include "hydra/utils/logging.h"

namespace hydra {
namespace {

// Amortize parallel dispatch over enough pixels; this cutoff is a heuristic.
constexpr size_t kMinParallelImagePixels = 128 * 128;

inline std::string showTypeInfo(const cv::Mat& mat) {
  std::stringstream ss;
  ss << "{depth: " << mat.depth() << ", channels: " << mat.channels() << "}";
  return ss.str();
}

const Camera& depthCamera(const InputData& data) {
  const auto camera = dynamic_cast<const Camera*>(&data.getSensor());
  if (!camera) {
    throw std::invalid_argument("Expected a camera depth sensor");
  }

  const auto& config = camera->getConfig();
  if (data.depth_image.size() != cv::Size(config.width, config.height)) {
    throw std::invalid_argument("Expected depth matching camera dimensions");
  }

  return *camera;
}

bool supportedDepthType(const cv::Mat& depth) {
  return depth.type() == CV_32FC1 || depth.type() == CV_16UC1;
}

bool checkImageSizes(const InputData& data) {
  if (data.depth_image.empty()) {
    return true;
  }

  const std::pair<const char*, const cv::Mat*> images[] = {
      {"color", &data.color_image},
      {"labels", &data.label_image},
      {"instances", &data.instance_image},
      {"traversability", &data.traversability_image},
      {"color mask", &data.color_mask}};
  for (const auto& [name, image] : images) {
    if (!image->empty() && image->size() != data.depth_image.size()) {
      HYDRA_LOG(ERROR, "{} dimensions do not match depth after input adapters", name);
      return false;
    }
  }

  return true;
}

bool convertDepth(InputData& data) {
  if (data.depth_image.empty()) {
    return true;
  }

  if (data.depth_image.channels() != 1) {
    HYDRA_LOG(ERROR, "depth image must be single-channel");
    return false;
  }

  if (data.depth_image.type() == CV_32FC1) {
    return true;  // nothing else to do
  }

  if (data.depth_image.type() != CV_16UC1) {
    HYDRA_LOG(ERROR,
              "only CV_32FC1 or CV_16UC1 formats supported, not {}",
              showTypeInfo(data.depth_image));
    return false;
  }

  cv::Mat depth_converted;
  data.depth_image.convertTo(depth_converted, CV_32FC1, 1.0e-3);
  data.depth_image = depth_converted;
  return true;
}

bool convertColor(InputData& data) {
  if (data.color_image.empty()) {
    return true;
  }

  if (data.color_image.type() != InputData::ColorMatType) {
    HYDRA_LOG(ERROR, "only 3-channel rgb images supported");
    return false;
  }

  return true;
}

void convertToLabelType(cv::Mat& image) {
  // Enforcing requirement for int32_t at this point
  if (!image.empty() && image.type() != InputData::LabelMatType) {
    cv::Mat new_image(image.size(), InputData::LabelMatType);
    image.convertTo(new_image, InputData::LabelMatType);
    image = new_image;
  }
}

bool convertLabels(InputData& data) {
  if (data.label_image.empty()) {
    return false;
  }

  convertToLabelType(data.label_image);

  return true;
}

void transformVertexMap(cv::Mat& vertices, const Eigen::Isometry3f& transform) {
  const auto func = [&](const cv::Range& rows) {
    for (int r = rows.start; r < rows.end; ++r) {
      for (int c = 0; c < vertices.cols; ++c) {
        auto& point = vertices.at<InputData::VertexType>(r, c);
        Eigen::Vector3f point_eigen(point[0], point[1], point[2]);
        point_eigen = transform * point_eigen;
        point[0] = point_eigen.x();
        point[1] = point_eigen.y();
        point[2] = point_eigen.z();
      }
    }
  };

  const cv::Range rows(0, vertices.rows);
  if (vertices.total() >= kMinParallelImagePixels) {
    cv::parallel_for_(rows, func, RunSettings::instance().default_num_threads);
  } else {
    func(rows);
  }
}

bool convertInstances(InputData& data) {
  if (data.instance_image.empty() ||
      data.instance_image.type() == InputData::InstanceMatType) {
    return true;
  }

  if (data.instance_image.channels() != 1 || data.instance_image.depth() > CV_32S) {
    HYDRA_LOG(ERROR, "Instance images must contain single-channel integers");
    return false;
  }

  double min_id;
  double max_id;
  cv::minMaxLoc(data.instance_image, &min_id, &max_id);
  if (min_id < std::numeric_limits<InputData::InstanceType>::min() ||
      max_id > std::numeric_limits<InputData::InstanceType>::max()) {
    HYDRA_LOG(ERROR, "Instance IDs must be in [-32768, 32767]");
    return false;
  }

  cv::Mat instances;
  data.instance_image.convertTo(instances, InputData::InstanceMatType);
  data.instance_image = instances;
  return true;
}

void convertVertexMap(InputData& data, bool in_world_frame) {
  if (data.points_in_world_frame == in_world_frame) {
    return;
  }

  Eigen::Isometry3f transform = data.getSensorPose().cast<float>();  // world_T_sensor
  if (!in_world_frame) {
    transform = transform.inverse();  // Instead get sensor_T_world
  }

  transformVertexMap(data.vertex_map, transform);
  data.points_in_world_frame = in_world_frame;
}

}  // namespace

void declare_config(InputData::SaveOptions& config) {
  using namespace config;
  name("InputData::SaveOptions");
  enum_field(config.float_compression, "float_compression", {"none", "rle", "zip"});
  field(config.png_compression, "png_compression");
  field(config.archive_compression, "archive_compression");
  checkInRange(config.png_compression, 0, 9, "png_compression");
  checkInRange(config.archive_compression, -1, 9, "archive_compression");
}

InputData::InputData(Sensor::ConstPtr sensor) : sensor_(std::move(sensor)) {}

InputData::Ptr InputData::clone() const {
  auto copy = std::make_shared<InputData>(*this);
  copy->color_image = color_image.clone();
  copy->color_mask = color_mask.clone();
  copy->depth_image = depth_image.clone();
  copy->range_image = range_image.clone();
  copy->label_image = label_image.clone();
  copy->instance_image = instance_image.clone();
  copy->vertex_map = vertex_map.clone();
  copy->traversability_image = traversability_image.clone();
  return copy;
}

const Sensor& InputData::getSensor() const {
  if (!sensor_) {
    throw std::runtime_error("InputData has no sensor");
  }
  return *sensor_;
}

Eigen::Isometry3d InputData::getSensorPose() const {
  return world_T_body * sensor_->body_T_sensor();
}

bool InputData::inRange(float range_m) const {
  return range_m >= sensor_->min_range() && range_m <= sensor_->max_range() &&
         range_m <= max_range;
}

bool InputData::hasValidMeasurements(const Labelspace* labels) const {
  if (depth_image.empty()) {
    return false;
  }

  const auto& camera = depthCamera(*this);
  if (!checkImageSizes(*this) || !supportedDepthType(depth_image)) {
    throw std::invalid_argument("Expected aligned images and float or uint16 depth");
  }

  if (labels) {
    if (label_image.empty() || label_image.type() != LabelMatType) {
      throw std::invalid_argument("Expected int32 semantic labels");
    }

    double lower, upper;
    cv::minMaxLoc(label_image, &lower, &upper);
    if (lower < 0 || upper >= labels->total_labels) {
      throw std::invalid_argument("Semantic label exceeds configured taxonomy");
    }
  }

  for (int row = 0; row < depth_image.rows; ++row) {
    for (int col = 0; col < depth_image.cols; ++col) {
      const auto depth = depth_image.type() == CV_32FC1
                             ? depth_image.at<float>(row, col)
                             : depth_image.at<uint16_t>(row, col) * 1.0e-3;
      if (!std::isfinite(depth) || depth <= 0) {
        continue;
      }

      const auto range = camera.unprojectPixel(col, row, depth).norm();
      if (!std::isfinite(range) || !inRange(range)) {
        continue;
      }

      if (labels) {
        const auto label = label_image.at<int>(row, col);
        if (labels->invalid_labels.count(label) ||
            camera.config.invalid_labels.count(label)) {
          continue;
        }
      }

      return true;
    }
  }

  return false;
}

bool InputData::finalize(bool vertices_in_world_frame, bool normalize_labels) {
  if (!checkImageSizes(*this)) {
    return false;
  }

  if (!convertDepth(*this)) {
    HYDRA_LOG(ERROR, "Unable to normalize depth");
    return false;
  }

  if (!convertColor(*this)) {
    HYDRA_LOG(ERROR, "Unable to normalize color");
    return false;
  }

  if (normalize_labels && !convertLabels(*this)) {
    HYDRA_LOG(ERROR, "Unable to normalize labels");
    return false;
  }

  if (!convertInstances(*this)) {
    return false;
  }

  // Traversability ids are not in the semantic label space, so they are not remapped.
  convertToLabelType(traversability_image);

  if (!vertex_map.empty() && vertex_map.type() != InputData::VertexMatType) {
    HYDRA_LOG(ERROR, "pointcloud must be CV_32FC3, not {}", showTypeInfo(vertex_map));
    return false;
  }

  if (!sensor_->finalizeRepresentations(*this)) {
    HYDRA_LOG(ERROR, "Unable to compute inputs for integration");
    return false;
  }

  convertVertexMap(*this, vertices_in_world_frame);
  return true;
}

void InputData::save(const std::filesystem::path& filepath) const {
  save(filepath, SaveOptions{});
}

void InputData::save(const std::filesystem::path& filepath,
                     const SaveOptions& options) const {
  const io::ArchiveOptions archive{options.archive_compression};
  io::writeArchive(
      filepath,
      [this, &options](const auto& write) {
        input::writeInputData(*this, write, options);
      },
      archive);
}

InputData::Ptr InputData::load(const std::filesystem::path& filepath) {
  InputData::Ptr input;
  io::readArchive(filepath,
                  [&input](const auto& read) { input = input::readInputData(read); });
  return input;
}

}  // namespace hydra
