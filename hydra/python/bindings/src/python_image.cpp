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
#include "hydra/bindings/python_image.h"

#include <config_utilities/validation.h>
#include <pybind11/eigen.h>
#include <pybind11/stl.h>

#include <limits>
#include <stdexcept>

#include "hydra/bindings/color_parser.h"
#include "hydra/bindings/depth_parser.h"
#include "hydra/bindings/label_parser.h"
#include "hydra/bindings/python_sensor_input.h"
#include "hydra/common/labelspace.h"
#include "hydra/input/image_adapters.h"
#include "hydra/input/input_data.h"
#include "hydra/input/label_remapper.h"
#include "hydra/utils/logging.h"

namespace py = pybind11;

namespace hydra::python {

std::string getShapeStr(const std::vector<ssize_t>& shape) {
  std::stringstream ss;
  ss << "[";
  auto iter = shape.begin();
  while (iter != shape.end()) {
    ss << *iter;
    ++iter;
    if (iter != shape.end()) {
      ss << ", ";
    }
  }
  ss << "]";
  return ss.str();
}

PythonImage::PythonImage() : valid_(false), rows_(0), cols_(0), channels_(0) {}

PythonImage::PythonImage(const pybind11::buffer& img)
    : img_(img.request()), valid_(false), rows_(0), cols_(0), channels_(0) {
  std::vector<ssize_t> shape;
  std::vector<ssize_t> indices;
  for (ssize_t i = 0; i < img_.ndim; ++i) {
    const auto curr_shape = img_.shape.at(i);
    if (curr_shape == 1) {
      continue;
    }

    shape.push_back(curr_shape);
    indices.push_back(i);
  }

  if (shape.size() != 2 && shape.size() != 3) {
    HYDRA_LOG(ERROR, "invalid (squeezed) image shape: {}", getShapeStr(shape));
    return;
  }

  rows_ = shape[0];
  row_stride_ = img_.strides.at(indices[0]);
  cols_ = shape[1];
  col_stride_ = img_.strides.at(indices[1]);
  channels_ = shape.size() == 3 ? shape[2] : 1;
  channel_stride_ = shape.size() == 3 ? img_.strides.at(indices[2]) : 0;
  valid_ = true;
}

template <typename Parser>
cv::Mat getImage(const PythonImage& img) {
  if (!img) {
    return {};
  }

  const auto parser = Parser::create(img);
  if (!parser) {
    HYDRA_LOG(ERROR, "could not create parser for image");
    return {};
  }

  cv::Mat mat(img.rows(), img.cols(), Parser::MatType);
  for (size_t r = 0; r < img.rows(); ++r) {
    for (size_t c = 0; c < img.cols(); ++c) {
      mat.at<typename Parser::Element>(r, c) = parser->read(img, r, c);
    }
  }

  return mat;
}

cv::Mat getLabelImage(const PythonImage& img) { return getImage<LabelParser>(img); }

cv::Mat getInstanceImage(const PythonImage& img) {
  if (!img) {
    return {};
  }

  const auto parser = LabelParser::create(img);
  if (!parser) {
    throw std::invalid_argument(
        "Instance images must be single-channel integer buffers");
  }

  cv::Mat instances(img.rows(), img.cols(), InputData::InstanceMatType);
  for (size_t row = 0; row < img.rows(); ++row) {
    for (size_t col = 0; col < img.cols(); ++col) {
      const auto id = parser->read(img, row, col);
      if (id < std::numeric_limits<InputData::InstanceType>::min() ||
          id > std::numeric_limits<InputData::InstanceType>::max()) {
        throw std::invalid_argument("Instance IDs must be in [-32768, 32767]");
      }

      instances.at<InputData::InstanceType>(row, col) =
          static_cast<InputData::InstanceType>(id);
    }
  }

  return instances;
}

cv::Mat getDepthImage(const PythonImage& img) { return getImage<DepthParser>(img); }

cv::Mat getColorImage(const PythonImage& img) { return getImage<ColorParser>(img); }

namespace python_image {
namespace {

template <typename Adapter>
auto makeAdapter(const typename Adapter::Config& config) {
  if (!config::isValid(config)) {
    throw std::invalid_argument("Invalid input adapter configuration");
  }

  return std::make_unique<Adapter>(config);
}

}  // namespace

// Keep OpenCV storage alive while Python holds a buffer view.
struct CvImageWrapper {
  explicit CvImageWrapper(const cv::Mat& img) : mat(img) {}

  cv::Mat mat;
};

std::vector<ssize_t> getSizeVector(const cv::Mat& img) {
  const auto size = img.size;
  std::vector<ssize_t> sizes;
  for (int i = 0; i < size.dims(); ++i) {
    sizes.push_back(size[i]);
  }

  if (img.channels() != 1) {
    sizes.push_back(img.channels());
  }

  return sizes;
}

std::vector<ssize_t> getStrideVector(const cv::Mat& img) {
  const auto steps = img.step;
  std::vector<ssize_t> strides;
  for (int i = 0; i < img.dims; ++i) {
    strides.push_back(steps[i]);
  }

  if (img.channels() != 1) {
    strides.push_back(img.elemSize1());
  }
  return strides;
}

size_t getDims(const cv::Mat& img) {
  return img.channels() != 1 ? img.dims + 1 : img.dims;
}

void addBindings(py::module_& m) {
  // GCOVR_EXCL_START
  py::class_<CvImageWrapper>(m, "_HydraImage", py::buffer_protocol())
      .def_buffer([](const CvImageWrapper& img) -> py::buffer_info {
        std::string format;
        switch (img.mat.depth()) {
          case CV_8U:
            format = py::format_descriptor<uint8_t>::format();
            break;
          case CV_8S:
            format = py::format_descriptor<int8_t>::format();
            break;
          case CV_16U:
            format = py::format_descriptor<uint16_t>::format();
            break;
          case CV_16S:
            format = py::format_descriptor<int16_t>::format();
            break;
          case CV_32S:
            format = py::format_descriptor<int32_t>::format();
            break;
          case CV_32F:
            format = py::format_descriptor<float>::format();
            break;
          case CV_64F:
            format = py::format_descriptor<double>::format();
            break;
          default:
            throw std::runtime_error("unknown CV depth");
        }
        return py::buffer_info(img.mat.data,
                               img.mat.elemSize1(),
                               format,
                               getDims(img.mat),
                               getSizeVector(img.mat),
                               getStrideVector(img.mat));
      });
  // GCOVR_EXCL_STOP

  using namespace pybind11::literals;
  m.def(
      "has_valid_measurements",
      [](const Sensor::Ptr& sensor,
         const py::buffer& depth,
         const py::object& labels,
         const Labelspace* labelspace) {
        InputData data(sensor);
        data.depth_image = getDepthImage(depth);
        if (!labels.is_none()) {
          data.label_image = getLabelImage(labels.cast<py::buffer>());
        }

        return data.hasValidMeasurements(labelspace);
      },
      "sensor"_a,
      "depth"_a,
      "labels"_a = py::none(),
      "labelspace"_a = nullptr);
  py::class_<InputAdapter>(m, "InputAdapter")
      .def(
          "apply",
          [](const InputAdapter& adapter,
             const Sensor::Ptr& sensor,
             const py::object& color,
             const py::object& depth,
             const py::object& labels) {
            InputData data(sensor);
            if (!color.is_none()) {
              data.color_image = getColorImage(color.cast<py::buffer>());
            }

            if (!depth.is_none()) {
              data.depth_image = getDepthImage(depth.cast<py::buffer>());
            }

            if (!labels.is_none()) {
              data.label_image = getLabelImage(labels.cast<py::buffer>());
            }

            adapter.update(data);
            py::dict result;
            if (!data.color_image.empty()) {
              result["color"] = CvImageWrapper(data.color_image);
            }

            if (!data.depth_image.empty()) {
              result["depth"] = CvImageWrapper(data.depth_image);
            }

            if (!data.label_image.empty()) {
              result["labels"] = CvImageWrapper(data.label_image);
            }

            return result;
          },
          "sensor"_a,
          "color"_a = py::none(),
          "depth"_a = py::none(),
          "labels"_a = py::none());
  py::class_<DepthImageRectifier::Config>(m, "DepthImageRectifierConfig")
      .def(py::init<>())
      .def_readwrite("intrinsics", &DepthImageRectifier::Config::intrinsics)
      .def_readwrite("distortion", &DepthImageRectifier::Config::distortion)
      .def_property(
          "color_T_depth",
          [](const DepthImageRectifier::Config& config) {
            return config.color_T_depth.matrix().eval();
          },
          [](DepthImageRectifier::Config& config, const Eigen::Matrix4d& matrix) {
            config.color_T_depth = poseFromMatrix(matrix);
          });
  py::class_<DepthImageRectifier, InputAdapter>(m, "DepthImageRectifier")
      .def(py::init(&makeAdapter<DepthImageRectifier>));
  py::class_<ImageUndistorter::Config>(m, "ImageUndistorterConfig")
      .def(py::init<>())
      .def_readwrite("intrinsics", &ImageUndistorter::Config::intrinsics)
      .def_readwrite("distortion", &ImageUndistorter::Config::distortion)
      .def_readwrite("remap_depth", &ImageUndistorter::Config::remap_depth);
  py::class_<ImageUndistorter, InputAdapter>(m, "ImageUndistorter")
      .def(py::init(&makeAdapter<ImageUndistorter>));
  py::class_<LabelRemapper::Config>(m, "LabelRemapperConfig")
      .def(py::init<>())
      .def_readwrite("mapping", &LabelRemapper::Config::mapping)
      .def_readwrite("default_label", &LabelRemapper::Config::default_label);
  py::class_<LabelRemapper, InputAdapter>(m, "LabelRemapper")
      .def(py::init(&makeAdapter<LabelRemapper>));

  m.def("_get_color_image", [](const py::buffer& img) -> std::optional<CvImageWrapper> {
    const auto mat = getColorImage(img);
    if (mat.empty()) {
      return std::nullopt;
    }

    return CvImageWrapper(mat);
  });

  m.def("_get_label_image", [](const py::buffer& img) -> std::optional<CvImageWrapper> {
    const auto mat = getLabelImage(img);
    if (mat.empty()) {
      return std::nullopt;
    }

    return CvImageWrapper(mat);
  });

  m.def("_get_depth_image", [](const py::buffer& img) -> std::optional<CvImageWrapper> {
    const auto mat = getDepthImage(img);
    if (mat.empty()) {
      return std::nullopt;
    }

    return CvImageWrapper(mat);
  });
}
}  // namespace python_image

}  // namespace hydra::python
