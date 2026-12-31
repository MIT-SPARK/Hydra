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
#include <map>
#include <optional>
#include <set>
#include <unordered_map>
#include <vector>

#include "hydra/common/output_sink.h"
#include "hydra/common/robot_config.h"
#include "hydra/frontend/graph_builder_functor.h"
#include "hydra/places/2d_places/surface_support.h"
#include "hydra/utils/verbosity_config.h"

namespace hydra {

//! Observed samples in one labeled height band of a support column.
struct SurfaceRegionCell {
  SurfaceCellIndex index;
  uint32_t label;
  SurfaceHeightRange height;
  std::vector<Eigen::Vector3f> points;
  bool active;
  std::optional<spark_dsg::NodeId> owner;
  //! Sum of points; update whenever points change.
  Eigen::Vector3d point_sum = Eigen::Vector3d::Zero();
};

//! Connected support and fitted geometry for one surface place.
struct SurfaceRegionPatch {
  std::set<size_t> cells;
  SurfaceSupport support;
  spark_dsg::Place2dNodeAttributes attrs;
};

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
  SurfacePlaceExtractor(const SurfacePlaceExtractor&) = delete;
  SurfacePlaceExtractor& operator=(const SurfacePlaceExtractor&) = delete;

  void call(const ActiveWindowOutput& msg,
            SharedDsgInfo& dsg,
            FrontendOutput& output,
            const VolumetricWindow* window) override;

  //! Publish graph sinks after concurrent frontend updates finish.
  void callPostUpdate(SharedDsgInfo& dsg, FrontendOutput& output) override;

 protected:
  using NodeId = spark_dsg::NodeId;
  using NodeIds = std::set<NodeId>;
  using Attributes = spark_dsg::Place2dNodeAttributes;
  using PlaceEdge = spark_dsg::EdgeKey;
  using CellIds = std::set<size_t>;
  using Region = SurfaceRegionPatch;
  using Regions = std::map<NodeId, Region>;
  using Patches = std::vector<Region>;
  using PatchMatches = std::map<size_t, NodeId>;

  struct Sample {
    Eigen::Vector3f point;
    uint32_t label;
  };
  using Samples = std::vector<Sample>;

  struct Column {
    spatial_hash::IndexHashMap<Samples> active_blocks;
    Samples archived_samples;
    CellIds cells;
  };

  struct BlockReplacement {
    BlockIndex index;
    std::map<SurfaceCellIndex, Samples> columns;
  };

  struct ActivityUpdate {
    bool is_active;
    uint64_t timestamp_ns;
  };

  struct PlaceChanges {
    std::map<NodeId, Attributes::Ptr> node_updates;
    std::map<NodeId, ActivityUpdate> activity_updates;
    NodeIds node_removals;
    std::set<PlaceEdge> edge_removals;
    std::map<PlaceEdge, spark_dsg::EdgeAttributes::Ptr> edge_updates;
  };

  struct ConnectionCandidates {
    NodeIds adjacent;
    NodeIds nearby;
  };

  SurfaceCellIndex footprintBin(const Attributes& attrs) const;
  BlockReplacement selectBlockSamples(const MeshBlock& block) const;
  void removeBlockSupport(const BlockIndex& index, bool archive);
  void replaceBlock(BlockReplacement& replacement);
  static bool supports(const Samples& samples, const SurfaceRegionCell& cell);
  static bool cellActive(const Column& column, const SurfaceRegionCell& cell);
  static Samples collectSamples(const Column& column);
  void rebuildColumn(const SurfaceCellIndex& index, CellIds& candidates);
  NodeIds affectedRegions() const;
  void unindexRegion(NodeId id);
  PatchMatches matchPatches(const Patches& patches, const Regions& previous) const;
  void publishPatch(NodeId id, Region& patch, uint64_t stamp, PlaceChanges& changes);
  void includeSparseSupport(CellIds& candidates) const;
  void rebuildRegions(uint64_t stamp, PlaceChanges& changes);
  void releaseCell(size_t id);
  void updateActivity(uint64_t stamp, PlaceChanges& changes);
  NodeIds takePlaceNeighbors(NodeId id);
  void queueEdgeRemovals(NodeId id, PlaceChanges& changes);
  ConnectionCandidates connectionCandidates(NodeId id) const;
  void updatePlaceConnections(PlaceChanges& changes);
  void retireArchivedPlaces();
  PlaceChanges computeChanges(const ActiveWindowOutput& msg);
  void applyChanges(PlaceChanges& changes, SharedDsgInfo& dsg) const;

  std::set<uint32_t> labels_;
  spark_dsg::NodeSymbol next_id_;
  Sink::List sinks_;
  size_t next_cell_ = 0;
  size_t regions_rebuilt_ = 0;
  std::map<SurfaceCellIndex, Column> columns_;
  spatial_hash::IndexHashMap<std::set<SurfaceCellIndex>> block_columns_;
  std::unordered_map<size_t, SurfaceRegionCell> cells_;
  //! Active geometry and one graph hop of archived neighbors, without raw points.
  Regions regions_;
  std::map<SurfaceCellIndex, NodeIds> support_index_;
  std::map<SurfaceCellIndex, NodeIds> footprint_bins_;
  std::map<NodeId, NodeIds> place_neighbors_;
  std::set<SurfaceCellIndex> dirty_columns_;
  std::set<SurfaceCellIndex> activity_columns_;
};

void declare_config(SurfacePlaceExtractor::Config& config);

}  // namespace hydra
