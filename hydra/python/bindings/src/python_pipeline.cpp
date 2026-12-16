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
#include "hydra/bindings/python_pipeline.h"

#include <config_utilities/config.h>
#include <config_utilities/parsing/context.h>
#include <config_utilities/printing.h>
#include <config_utilities/validation.h>
#include <hydra/active_window/reconstruction_module.h>
#include <hydra/backend/backend_module.h>
#include <hydra/backend/dsg_updater.h>
#include <hydra/backend/zmq_interfaces.h>
#include <hydra/common/hydra_pipeline.h>
#include <hydra/common/run_context.h>
#include <hydra/frontend/graph_builder.h>
#include <hydra/input/camera.h>
#include <hydra/loop_closure/loop_closure_module.h>
#include <kimera_pgmo/utils/mesh_io.h>
#include <pybind11/eigen.h>
#include <pybind11/stl.h>
#include <pybind11/stl/filesystem.h>
#include <pybind11/stl_bind.h>

#include <filesystem>

#include "hydra/bindings/logging_utilities.h"
#include "hydra/bindings/python_sensor_input.h"
#include "hydra/bindings/python_sensors.h"
#include "hydra/input/input_adapter.h"
#include "hydra/input/input_filter.h"
#include "hydra/utils/logging.h"
#include "hydra/utils/timing_utilities.h"

using namespace spark_dsg;

namespace hydra::python {

class PythonPipeline : public HydraPipeline {
 public:
  struct Config : HydraPipeline::Config {
    template <typename T>
    using VirtualConfig = config::VirtualConfig<T>;
    std::vector<config::VirtualConfig<InputFilter, true>> filters;
    std::vector<config::VirtualConfig<InputAdapter, true>> adapters;
  } const config;

  PythonPipeline(const Config& config,
                 const Sensor::Ptr& sensor,
                 RunContext::ConstPtr context,
                 size_t max_queue_size,
                 bool show_config);

  virtual ~PythonPipeline() = default;

  void init() override;

  void start() override;

  void stop(bool force = false) override;

  bool step(const std::shared_ptr<SensorInputPacket>& packet,
            const Eigen::Isometry3d& world_T_body);

  const Sensor::ConstPtr sensor;

 protected:
  bool stepImpl(const InputData::Ptr& input);

  bool running_;
  bool stopped_ = false;
  const size_t max_queue_size_;
  SensorInputPacket::Ptr last_input_;
  std::vector<std::unique_ptr<InputFilter>> filters_;
  std::vector<std::unique_ptr<InputAdapter>> adapters_;
};

void declare_config(PythonPipeline::Config& config) {
  using namespace config;
  name("PythonPipeline::Config");
  base<HydraPipeline::Config>(config);
  field(config.filters, "filters");
  field(config.adapters, "adapters");
}

PythonPipeline::PythonPipeline(const Config& _config,
                               const Sensor::Ptr& sensor,
                               RunContext::ConstPtr context,
                               size_t max_queue_size,
                               bool show_config)
    : HydraPipeline(_config, context),
      config(_config),
      sensor(sensor),
      running_(false),
      max_queue_size_(max_queue_size) {
  if (!sensor) {
    throw std::runtime_error("Invalid sensor!");
  }

  init();

  if (show_config) {
    MLOG(0, "Using sensor '{}':\n{}", sensor->name, sensor->dump());
    showModules();
  }
}

void PythonPipeline::init() {
  HydraPipeline::init();
  active_window_->queue()->set_max_size(max_queue_size_);
  for (const auto& filter : config.filters) {
    filters_.push_back(filter.create());
  }

  for (const auto& adapter : config.adapters) {
    adapters_.push_back(adapter.create());
  }
}

void PythonPipeline::start() {
  stopped_ = false;
  running_ = true;
  HydraPipeline::start();
}

void PythonPipeline::stop(bool force) {
  if (stopped_) {
    return;
  }

  if (!running_ && !force) {
    // An active window may emit final output when it stops.
    active_window_->stop(false);
    while (frontend_->spinOnce()) {
      if (backend_) {
        backend_->step(false);
      }
    }
  }

  HydraPipeline::stop(force);
  running_ = false;
  stopped_ = true;
}

bool PythonPipeline::step(const std::shared_ptr<SensorInputPacket>& packet,
                          const Eigen::Isometry3d& odom_T_body) {
  auto input = std::make_shared<InputData>(sensor);
  input->timestamp_ns = packet->timestamp_ns;
  input->world_T_body = odom_T_body;
  if (!packet->fillInputData(*input)) {
    return false;
  }

  for (const auto& adapter : adapters_) {
    if (adapter) {
      adapter->update(*input);
    }
  }

  for (const auto& filter : filters_) {
    if (!filter) {
      continue;
    }

    if (!filter->valid(*packet, last_input_.get())) {
      HYDRA_LOG(ERROR, "Skipping input!");
      return false;
    }
  }

  last_input_ = packet;

  if (running_) {
    return active_window_->queue()->push(input, true);
  }

  return stepImpl(input);
}

bool PythonPipeline::stepImpl(const InputData::Ptr& input) {
  if (!active_window_->step(input)) {
    return false;
  }

  if (!frontend_->spinOnce()) {
    MLOG_NAMED(ERROR, "Frontend failed to return output");
    return false;
  }

  if (backend_) {
    backend_->step(false);
  }

  return true;
}

namespace python_pipeline {

using namespace pybind11::literals;
namespace py = pybind11;

void addBindings(pybind11::module_& m) {
  m.def("load_mesh_ply", [](const std::string& path) {
    auto mesh = std::make_shared<spark_dsg::Mesh>();
    kimera_pgmo::ReadMesh(path, *mesh, *mesh);
    return mesh;
  });
  namespace fs = std::filesystem;
  m.def(
      "run_graph_updates",
      [](const fs::path& graph_path,
         const fs::path& mesh_path,
         const fs::path& output,
         RunContext::ConstPtr context) {
        context->activate();
        timing::ElapsedTimeRecorder::reset();
        const auto settings = config::fromContext<DsgUpdater::Config>("backend");
        auto source = spark_dsg::SceneGraph::load(graph_path);
        auto mesh = std::make_shared<spark_dsg::Mesh>();
        kimera_pgmo::ReadMesh(mesh_path, *mesh, *mesh);
        source->setMesh(mesh);
        for (const auto& layer : source->all_layers()) {
          for (const auto& node : layer.nodes()) {
            node.attributes().is_active = false;
          }
        }

        auto target = std::make_shared<SharedDsgInfo>(context->config.graph);
        target->graph = source->clone();
        DsgUpdater updater(settings, source, target);
        auto info = std::make_shared<UpdateInfo>();
        info->full_update = true;
        info->robot_id = context->config.robot.robot_id;
        updater.callUpdateFunctions(0, info);
        const DataDirectory directory(output);
        updater.save(directory, "backend");
        const auto& timer = timing::ElapsedTimeRecorder::instance();
        timer.logTimers(directory.path("timing"));
        timer.logStats(directory.path() / "timing_stats.csv");
      },
      "graph"_a,
      "mesh"_a,
      "output"_a,
      "context"_a,
      py::call_guard<py::gil_scoped_release>());

  py::class_<PythonPipeline>(m, "HydraPipeline")
      .def(py::init([](const Sensor::Ptr& sensor,
                       RunContext::ConstPtr context,
                       size_t max_queue_size,
                       bool show_config) {
             const auto config = config::fromContext<PythonPipeline::Config>();
             return std::make_unique<PythonPipeline>(
                 config, sensor, context, max_queue_size, show_config);
           }),
           "sensor"_a,
           "context"_a,
           "max_queue_size"_a = 5,
           "show_config"_a = true)
      .def("start", &PythonPipeline::start, py::call_guard<py::gil_scoped_release>())
      .def("stop",
           &PythonPipeline::stop,
           "force"_a = false,
           py::call_guard<py::gil_scoped_release>())
      .def(
          "step",
          [](PythonPipeline& pipeline,
             uint64_t stamp,
             const Eigen::Matrix4d& pose,
             const py::buffer& rgb,
             const py::buffer& depth,
             const py::buffer& labels,
             const std::optional<py::buffer>& instances,
             const FeatureVector& feature) {
            const auto world_T_body = poseFromMatrix(pose);
            const auto packet =
                std::make_shared<PythonImageInput>(stamp, rgb, depth, labels);
            if (instances) {
              packet->instances = getInstanceImage(PythonImage(*instances));
              if (packet->instances.empty()) {
                throw std::invalid_argument("Invalid instance image");
              }
            }

            packet->input_feature = feature;
            py::gil_scoped_release release;
            return pipeline.step(packet, world_T_body);
          },
          "timestamp_ns"_a,
          "world_T_body"_a,
          "rgb"_a,
          "depth"_a,
          "labels"_a,
          py::kw_only(),
          "instances"_a = std::nullopt,
          "feature"_a = FeatureVector())
      .def(
          "save",
          [](const PythonPipeline& pipeline, const std::optional<fs::path>& output) {
            if (output) {
              const DataDirectory directory(*output);
              pipeline.save(&directory);
            } else {
              pipeline.save();
            }
          },
          "output"_a = std::nullopt)
      .def(
          "step",
          [](PythonPipeline& pipeline,
             size_t stamp,
             const Eigen::Vector4d& rot,
             const Eigen::Vector3d& pos,
             const py::buffer& rgb,
             const py::buffer& depth,
             const FeatureVector& feature) {
            const Eigen::Quaterniond q(rot[0], rot[1], rot[2], rot[3]);
            const Eigen::Isometry3d pose = Eigen::Translation<double, 3>(pos) * q;
            auto packet = std::make_shared<PythonImageInput>(stamp, rgb, depth);
            packet->input_feature = feature;

            py::gil_scoped_release release;
            return pipeline.step(packet, pose);
          },
          "timestamp_ns"_a,
          "odom_R_body"_a,
          "odom_t_body"_a,
          "rgb"_a,
          "depth"_a,
          "feature"_a = FeatureVector())
      .def(
          "step",
          [](PythonPipeline& pipeline,
             size_t stamp,
             const Eigen::Vector4d& rot,
             const Eigen::Vector3d& pos,
             const py::buffer& rgb,
             const py::buffer& depth,
             const py::buffer& labels,
             const FeatureVector& feature) {
            const Eigen::Quaterniond q(rot[0], rot[1], rot[2], rot[3]);
            const Eigen::Isometry3d pose = Eigen::Translation<double, 3>(pos) * q;
            auto packet = std::make_shared<PythonImageInput>(stamp, rgb, depth, labels);
            packet->input_feature = feature;

            py::gil_scoped_release release;
            return pipeline.step(packet, pose);
          },
          "timestamp_ns"_a,
          "odom_R_body"_a,
          "odom_t_body"_a,
          "rgb"_a,
          "depth"_a,
          "labels"_a,
          "feature"_a = FeatureVector());
}

}  // namespace python_pipeline
}  // namespace hydra::python
