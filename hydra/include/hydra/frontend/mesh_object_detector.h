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

#include <map>
#include <set>
#include <vector>

#include "hydra/common/output_sink.h"
#include "hydra/common/robot_config.h"
#include "hydra/frontend/graph_builder_functor.h"
#include "hydra/utils/object_geometry_sampler.h"

namespace hydra {

using LabelIndices = std::map<uint32_t, std::vector<size_t>>;

struct TrackedObject {
  uint32_t label;
  std::set<size_t> components;
  std::vector<Eigen::Vector3f> archived_points;
  spark_dsg::ObjectNodeAttributes attrs;
  size_t support_points = 0;
  bool published = false;
};

class MeshObjectDetector : public GraphBuilderFunctor {
 public:
  struct Cluster {
    Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
    std::vector<size_t> indices;
  };

  using LabelClusters = std::map<uint32_t, std::vector<Cluster>>;
  using Sink = OutputSink<uint64_t,
                          const spark_dsg::Mesh&,
                          const LabelIndices&,
                          const LabelClusters&>;

  struct Config : VerbosityConfig {
    Config() : VerbosityConfig("mesh_object_detector") {}

    //! Layer to populate the scene graph
    std::string layer_id = spark_dsg::DsgLayers::OBJECTS;
    //! Cluster radius to use
    double cluster_tolerance = 0.25;
    //! Minimum number of points for a cluster to be valid
    size_t min_cluster_size = 40;
    //! Type of bounding box to extract
    spark_dsg::BoundingBox::Type bounding_box_type = spark_dsg::BoundingBox::Type::AABB;
    //! Maximum bounding box volume (disabled by 0)
    double max_object_volume = 0.0;
    //! Subsampling to apply to object pointclouds
    ObjectGeometrySampler::Config geometry_sampling;
    //! Visualization sinks
    std::vector<Sink::Factory> sinks;
  } const config;

  struct Stats {
    size_t blocks_reclustered = 0;
    size_t connections_visited = 0;
  };

  explicit MeshObjectDetector(const Config& config,
                              const std::set<uint32_t>& labels,
                              const RobotConfig& robot = {});

  ~MeshObjectDetector() override;

  void call(const ActiveWindowOutput& msg,
            SharedDsgInfo& dsg,
            FrontendOutput& output,
            const VolumetricWindow* window) override;

  const Stats& stats() const;

 protected:
  Sink::List sinks_;
  std::map<spark_dsg::NodeId, TrackedObject> objects_;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

void declare_config(MeshObjectDetector::Config& config);

}  // namespace hydra
