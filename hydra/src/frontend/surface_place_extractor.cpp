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

#include <algorithm>
#include <cmath>
#include <compare>
#include <deque>
#include <limits>
#include <map>
#include <mutex>
#include <optional>
#include <set>
#include <unordered_map>
#include <vector>

#include "hydra/frontend/surface_place_regions.h"
#include "hydra/utils/mesh_utilities.h"

namespace hydra {
namespace {

const auto registration = config::RegistrationWithConfig<SurfacePlaceExtractor,
                                                         SurfacePlaceExtractor,
                                                         SurfacePlaceExtractor::Config,
                                                         std::set<uint32_t>,
                                                         RobotConfig>("place_2d");

}  // namespace

struct SurfacePlaceExtractor::Impl {
  using NodeId = spark_dsg::NodeId;
  using Place2dNodeAttributes = spark_dsg::Place2dNodeAttributes;
  using PlaceEdge = spark_dsg::EdgeKey;

  struct Sample {
    Eigen::Vector3f point;
    uint32_t label;
  };
  using Samples = std::vector<Sample>;

  struct Column {
    spatial_hash::IndexHashMap<Samples> active_blocks;
    Samples archived_samples;
    std::set<size_t> cells;
  };

  struct Region {
    std::set<size_t> cells;
    SurfaceSupport support;
    Place2dNodeAttributes attrs;
  };

  struct BlockReplacement {
    BlockIndex index;
    std::map<SurfaceCellIndex, Samples> columns;
  };

  struct PatchMatch {
    size_t overlap;
    size_t candidate;
    NodeId node;
    auto operator<=>(const PatchMatch&) const = default;
  };

  struct PlaceUpdate {
    Place2dNodeAttributes::Ptr attrs;
    bool geometry_changed = true;
  };

  struct PlaceChanges {
    std::map<NodeId, PlaceUpdate> node_updates;
    std::set<NodeId> node_removals;
    std::set<PlaceEdge> edge_removals;
    std::map<PlaceEdge, spark_dsg::EdgeAttributes::Ptr> edge_updates;
  };

  Impl(const Config& config, const std::set<uint32_t>& labels, const RobotConfig& robot)
      : config(config),
        labels(labels),
        next_id(config.prefix, 0),
        sinks(Sink::instantiate(config.sinks, robot)) {}

  const Config& config;
  std::set<uint32_t> labels;
  spark_dsg::NodeSymbol next_id;
  Sink::List sinks;
  size_t next_cell = 0;
  size_t regions_rebuilt = 0;
  std::map<SurfaceCellIndex, Column> columns;
  spatial_hash::IndexHashMap<std::set<SurfaceCellIndex>> block_columns;
  std::unordered_map<size_t, SurfaceRegionCell> cells;
  //! Active geometry and one graph hop of archived neighbors, without raw points.
  std::map<NodeId, Region> regions;
  std::map<SurfaceCellIndex, std::set<NodeId>> support_index;
  std::map<SurfaceCellIndex, std::set<NodeId>> footprint_bins;
  std::map<NodeId, std::set<NodeId>> place_neighbors;
  std::set<SurfaceCellIndex> dirty_columns;
  std::set<SurfaceCellIndex> activity_columns;

  SurfaceCellIndex footprintBin(const Place2dNodeAttributes& attrs) const {
    return SurfaceCellIndex::fromPoint(attrs.position.cast<float>(),
                                       config.pure_final_place_size);
  }

  BlockReplacement selectBlockSamples(const MeshBlock& block) const {
    BlockReplacement replacement{block.index, {}};
    MeshVertexSet seen;
    seen.reserve(block.numVertices());
    for (const auto& [label, indices] : selectMeshVertices(block, labels, seen)) {
      for (const auto index : indices) {
        const auto point = block.pos(index);
        const auto cell = SurfaceCellIndex::fromPoint(point, config.cell_size);
        replacement.columns[cell].push_back({point, label});
      }
    }

    return replacement;
  }

  void removeBlockSupport(const BlockIndex& index, bool archive) {
    const auto found = block_columns.find(index);
    if (found == block_columns.end()) {
      return;
    }

    for (const auto& key : found->second) {
      auto& column = columns.at(key);
      auto block = column.active_blocks.extract(index);
      if (archive) {
        const auto& samples = block.mapped();
        column.archived_samples.insert(
            column.archived_samples.end(), samples.begin(), samples.end());
        activity_columns.insert(key);
      } else {
        dirty_columns.insert(key);
      }
    }

    block_columns.erase(found);
  }

  void replaceBlock(BlockReplacement& replacement) {
    removeBlockSupport(replacement.index, false);
    for (auto& [key, samples] : replacement.columns) {
      columns[key].active_blocks[replacement.index] = std::move(samples);
      block_columns[replacement.index].insert(key);
      dirty_columns.insert(key);
    }
  }

  static bool supports(const Samples& samples, const SurfaceRegionCell& cell) {
    return std::any_of(samples.begin(), samples.end(), [&](const auto& sample) {
      return sample.label == cell.label && sample.point.z() >= cell.height.min &&
             sample.point.z() <= cell.height.max;
    });
  }

  static bool cellActive(const Column& column, const SurfaceRegionCell& cell) {
    return std::any_of(column.active_blocks.begin(),
                       column.active_blocks.end(),
                       [&](const auto& block) { return supports(block.second, cell); });
  }

  static Samples collectSamples(const Column& column) {
    auto samples = column.archived_samples;
    for (const auto& [index, block] : column.active_blocks) {
      samples.insert(samples.end(), block.begin(), block.end());
    }

    std::sort(samples.begin(), samples.end(), [](const auto& lhs, const auto& rhs) {
      if (lhs.label != rhs.label) {
        return lhs.label < rhs.label;
      }

      if (lhs.point.z() != rhs.point.z()) {
        return lhs.point.z() < rhs.point.z();
      }

      if (lhs.point.x() != rhs.point.x()) {
        return lhs.point.x() < rhs.point.x();
      }

      return lhs.point.y() < rhs.point.y();
    });
    const auto end = std::unique(
        samples.begin(), samples.end(), [](const auto& lhs, const auto& rhs) {
          return lhs.label == rhs.label && lhs.point == rhs.point;
        });
    samples.erase(end, samples.end());
    return samples;
  }

  void rebuildColumn(const SurfaceCellIndex& index, std::set<size_t>& candidates) {
    auto& column = columns.at(index);
    for (const auto id : column.cells) {
      cells.erase(id);
    }

    column.cells.clear();
    const auto samples = collectSamples(column);
    auto begin = samples.begin();
    while (begin != samples.end()) {
      const auto end = std::find_if(begin, samples.end(), [&](const auto& sample) {
        return sample.label != begin->label ||
               sample.point.z() - begin->point.z() > config.place_max_neighbor_z_diff;
      });
      SurfaceRegionCell cell{index,
                             begin->label,
                             {begin->point.z(), std::prev(end)->point.z()},
                             {},
                             false,
                             std::nullopt};
      cell.points.reserve(std::distance(begin, end));
      for (auto sample = begin; sample != end; ++sample) {
        cell.points.push_back(sample->point);
        cell.point_sum += sample->point.cast<double>();
      }

      cell.active = cellActive(column, cell);
      const auto id = next_cell;
      ++next_cell;
      cells.emplace(id, std::move(cell));
      column.cells.insert(id);
      candidates.insert(id);
      begin = end;
    }
  }

  std::set<NodeId> affectedRegions() const {
    std::set<NodeId> affected;
    for (const auto& index : dirty_columns) {
      for (const auto delta :
           {SurfaceCellIndex{0, 0}, {0, 1}, {0, -1}, {1, 0}, {-1, 0}}) {
        const auto key = index.offset(delta.row, delta.column);
        if (!key) {
          continue;
        }

        const auto column = columns.find(*key);
        if (column == columns.end()) {
          continue;
        }

        for (const auto id : column->second.cells) {
          const auto& cell = cells.at(id);
          if (cell.owner) {
            affected.insert(*cell.owner);
          }
        }
      }
    }

    return affected;
  }

  void unindexRegion(NodeId id) {
    const auto& region = regions.at(id);
    for (const auto& [cell, height] : region.support) {
      auto found = support_index.find(cell);
      found->second.erase(id);
      if (found->second.empty()) {
        support_index.erase(found);
      }
    }

    const auto bin = footprintBin(region.attrs);
    auto found = footprint_bins.find(bin);
    found->second.erase(id);
    if (found->second.empty()) {
      footprint_bins.erase(found);
    }
  }

  std::map<size_t, NodeId> matchPatches(
      const std::vector<SurfaceRegionPatch>& patches,
      const std::map<NodeId, Region>& previous) const {
    std::map<SurfaceCellIndex, std::vector<NodeId>> previous_support;
    for (const auto& [id, region] : previous) {
      for (const auto& [index, height] : region.support) {
        previous_support[index].push_back(id);
      }
    }

    std::vector<PatchMatch> matches;
    for (size_t i = 0; i < patches.size(); ++i) {
      const auto& patch = patches[i];
      std::map<NodeId, size_t> overlaps;
      for (const auto& [cell, height] : patch.support) {
        const auto found = previous_support.find(cell);
        if (found == previous_support.end()) {
          continue;
        }

        for (const auto id : found->second) {
          ++overlaps[id];
        }
      }

      for (const auto& [id, count] : overlaps) {
        const auto& attrs = previous.at(id).attrs;
        if (attrs.semantic_label == patch.attrs.semantic_label &&
            std::abs(attrs.position.z() - patch.attrs.position.z()) <=
                config.place_max_neighbor_z_diff) {
          matches.push_back({count, i, id});
        }
      }
    }

    std::sort(matches.rbegin(), matches.rend());
    std::map<size_t, NodeId> associations;
    std::set<NodeId> assigned;
    for (const auto& match : matches) {
      if (!associations.count(match.candidate) && assigned.insert(match.node).second) {
        associations.emplace(match.candidate, match.node);
      }
    }

    return associations;
  }

  void publishPatch(NodeId id,
                    SurfaceRegionPatch& patch,
                    uint64_t stamp,
                    PlaceChanges& changes) {
    patch.attrs.last_update_time_ns = stamp;
    auto published = std::make_unique<Place2dNodeAttributes>(patch.attrs);
    for (const auto cell_id : patch.cells) {
      auto& cell = cells.at(cell_id);
      cell.owner = id;
      published->points.insert(
          published->points.end(), cell.points.begin(), cell.points.end());
    }

    for (const auto& [cell, height] : patch.support) {
      support_index[cell].insert(id);
    }

    footprint_bins[footprintBin(patch.attrs)].insert(id);
    regions.emplace(
        id,
        Region{
            std::move(patch.cells), std::move(patch.support), std::move(patch.attrs)});
    changes.node_updates.emplace(id, PlaceUpdate{std::move(published)});
    changes.node_removals.erase(id);
  }

  void includeSparseSupport(std::set<size_t>& candidates) const {
    struct PendingCell {
      size_t id;
      double distance;
    };
    std::deque<PendingCell> frontier;
    for (const auto id : candidates) {
      frontier.push_back({id, 0});
    }

    // Bound repair to nearby unassigned support; assigned regions stay frozen.
    while (!frontier.empty()) {
      const auto pending = frontier.front();
      frontier.pop_front();
      const auto distance = pending.distance + config.cell_size;
      if (distance > 2 * config.pure_final_place_size) {
        continue;
      }

      const auto& cell = cells.at(pending.id);
      for (const auto delta : {SurfaceCellIndex{0, 1}, {0, -1}, {1, 0}, {-1, 0}}) {
        const auto key = cell.index.offset(delta.row, delta.column);
        if (!key || !columns.count(*key)) {
          continue;
        }

        for (const auto id : columns.at(*key).cells) {
          const auto& neighbor = cells.at(id);
          const auto spread = std::max(cell.height.max, neighbor.height.max) -
                              std::min(cell.height.min, neighbor.height.min);
          if (!neighbor.owner && neighbor.label == cell.label &&
              spread <= config.place_max_neighbor_z_diff &&
              candidates.insert(id).second) {
            frontier.push_back({id, distance});
          }
        }
      }
    }
  }

  void rebuildRegions(uint64_t stamp, PlaceChanges& changes) {
    const auto affected = affectedRegions();
    std::map<NodeId, Region> previous;
    std::set<size_t> candidates;
    for (const auto id : affected) {
      unindexRegion(id);
      auto region = regions.extract(id);
      candidates.insert(region.mapped().cells.begin(), region.mapped().cells.end());
      previous.emplace(id, std::move(region.mapped()));
      changes.node_removals.insert(id);
    }

    for (const auto& index : dirty_columns) {
      for (const auto id : columns.at(index).cells) {
        candidates.erase(id);
      }

      rebuildColumn(index, candidates);
    }

    includeSparseSupport(candidates);
    for (const auto id : candidates) {
      auto& cell = cells.at(id);
      cell.owner.reset();
      if (!cell.active) {
        activity_columns.insert(cell.index);
      }
    }

    regions_rebuilt = affected.size();
    auto patches = SurfaceRegionGrowing(config, cells, candidates).extract();
    const auto associations = matchPatches(patches, previous);
    for (size_t i = 0; i < patches.size(); ++i) {
      const auto found = associations.find(i);
      const NodeId id =
          found == associations.end() ? static_cast<NodeId>(next_id) : found->second;
      if (found == associations.end()) {
        ++next_id;
      }

      publishPatch(id, patches[i], stamp, changes);
    }

    activity_columns.insert(dirty_columns.begin(), dirty_columns.end());
    dirty_columns.clear();
  }

  void releaseCell(size_t id) {
    const auto& cell = cells.at(id);
    auto& column = columns.at(cell.index);
    auto& archived = column.archived_samples;
    std::erase_if(archived, [&](const auto& sample) {
      return sample.label == cell.label && sample.point.z() >= cell.height.min &&
             sample.point.z() <= cell.height.max;
    });
    column.cells.erase(id);
    cells.erase(id);
  }

  void updateActivity(uint64_t stamp, PlaceChanges& changes) {
    std::set<NodeId> affected;
    std::set<SurfaceCellIndex> visited = activity_columns;
    for (const auto& [id, update] : changes.node_updates) {
      affected.insert(id);
    }

    for (const auto& index : activity_columns) {
      for (const auto id : columns.at(index).cells) {
        auto& cell = cells.at(id);
        cell.active = cellActive(columns.at(index), cell);
        if (cell.owner) {
          affected.insert(*cell.owner);
        }
      }
    }

    for (const auto id : affected) {
      auto& region = regions.at(id);
      const auto active = std::any_of(region.cells.begin(),
                                      region.cells.end(),
                                      [&](auto cell) { return cells.at(cell).active; });
      region.attrs.is_active = active;
      region.attrs.last_update_time_ns = stamp;
      const auto update = changes.node_updates.find(id);
      if (update != changes.node_updates.end()) {
        update->second.attrs->is_active = active;
      } else {
        changes.node_updates.emplace(
            id,
            PlaceUpdate{std::make_unique<Place2dNodeAttributes>(region.attrs), false});
      }

      if (active) {
        continue;
      }

      for (const auto cell : region.cells) {
        visited.insert(cells.at(cell).index);
        releaseCell(cell);
      }

      region.cells.clear();
    }

    for (const auto& index : visited) {
      auto& column = columns.at(index);
      const auto ids = column.cells;
      for (const auto id : ids) {
        const auto& cell = cells.at(id);
        if (!cell.active && !cell.owner) {
          releaseCell(id);
        }
      }

      if (column.cells.empty() && column.active_blocks.empty()) {
        columns.erase(index);
      }
    }

    activity_columns.clear();
  }

  std::set<NodeId> takePlaceNeighbors(NodeId id) {
    auto node = place_neighbors.extract(id);
    if (node.empty()) {
      return {};
    }

    for (const auto other : node.mapped()) {
      auto& adjacent = place_neighbors.at(other);
      adjacent.erase(id);
      if (adjacent.empty()) {
        place_neighbors.erase(other);
      }
    }

    return std::move(node.mapped());
  }

  void queueEdgeRemovals(NodeId id, PlaceChanges& changes) {
    for (const auto other : takePlaceNeighbors(id)) {
      changes.edge_removals.emplace(id, other);
    }
  }

  struct ConnectionCandidates {
    std::set<NodeId> adjacent;
    std::set<NodeId> nearby;
  };

  ConnectionCandidates connectionCandidates(NodeId id) const {
    const auto& region = regions.at(id);
    ConnectionCandidates neighbors;
    for (const auto& [cell, height] : region.support) {
      for (const auto delta :
           {SurfaceCellIndex{0, 0}, {0, 1}, {0, -1}, {1, 0}, {-1, 0}}) {
        const auto key = cell.offset(delta.row, delta.column);
        if (key && support_index.count(*key)) {
          const auto& nearby = support_index.at(*key);
          neighbors.adjacent.insert(nearby.begin(), nearby.end());
        }
      }
    }

    // Preserve configured ellipse connections as well as actual cell adjacency.
    const auto bin = footprintBin(region.attrs);
    const int radius =
        1 + std::ceil(std::sqrt(2.0) * (1 + config.connection_ellipse_scale_factor));
    for (int x = -radius; x <= radius; ++x) {
      for (int y = -radius; y <= radius; ++y) {
        const auto key = bin.offset(x, y);
        if (key && footprint_bins.count(*key)) {
          const auto& nearby = footprint_bins.at(*key);
          neighbors.nearby.insert(nearby.begin(), nearby.end());
        }
      }
    }

    neighbors.nearby.insert(neighbors.adjacent.begin(), neighbors.adjacent.end());
    neighbors.nearby.erase(id);
    return neighbors;
  }

  void updatePlaceConnections(PlaceChanges& changes) {
    for (const auto id : changes.node_removals) {
      queueEdgeRemovals(id, changes);
    }

    for (const auto& [id, update] : changes.node_updates) {
      if (update.geometry_changed) {
        queueEdgeRemovals(id, changes);
      }
    }

    for (const auto& [id, update] : changes.node_updates) {
      if (!update.geometry_changed) {
        continue;
      }

      const auto& region = regions.at(id);
      const auto candidates = connectionCandidates(id);
      for (const auto other_id : candidates.nearby) {
        const auto other_update = changes.node_updates.find(other_id);
        if (other_id < id && other_update != changes.node_updates.end() &&
            other_update->second.geometry_changed) {
          continue;
        }

        const auto& other = regions.at(other_id);
        spark_dsg::EdgeAttributes edge;
        if (!shouldAddPlaceConnection(region.attrs,
                                      other.attrs,
                                      config.place_overlap_threshold,
                                      config.place_max_neighbor_z_diff,
                                      edge)) {
          if (!candidates.adjacent.count(other_id) ||
              !adjacentSurfaceSupport(
                  region.support, other.support, config.place_max_neighbor_z_diff)) {
            continue;
          }

          edge.weighted = true;
          edge.weight = config.cell_size;
        }

        changes.edge_updates.emplace(PlaceEdge(id, other_id),
                                     std::make_unique<spark_dsg::EdgeAttributes>(edge));
        place_neighbors[id].insert(other_id);
        place_neighbors[other_id].insert(id);
      }
    }
  }

  void retireArchivedPlaces() {
    std::vector<NodeId> retired;
    for (const auto& [id, region] : regions) {
      if (region.attrs.is_active) {
        continue;
      }

      const auto neighbors = place_neighbors.find(id);
      const auto adjacent =
          neighbors != place_neighbors.end() &&
          std::any_of(neighbors->second.begin(),
                      neighbors->second.end(),
                      [&](auto other) { return regions.at(other).attrs.is_active; });
      if (!adjacent) {
        retired.push_back(id);
      }
    }

    for (const auto id : retired) {
      unindexRegion(id);
      takePlaceNeighbors(id);
      regions.erase(id);
    }
  }

  PlaceChanges computeChanges(const ActiveWindowOutput& msg) {
    regions_rebuilt = 0;
    std::vector<BlockReplacement> replacements;
    for (const auto& block : msg.map().getMeshLayer()) {
      replacements.push_back(selectBlockSamples(block));
    }

    for (auto& replacement : replacements) {
      replaceBlock(replacement);
    }

    for (const auto& index : msg.archived) {
      removeBlockSupport(index, true);
    }

    PlaceChanges changes;
    rebuildRegions(msg.timestamp_ns, changes);
    updateActivity(msg.timestamp_ns, changes);
    if (changes.node_updates.empty() && changes.node_removals.empty()) {
      return changes;
    }

    updatePlaceConnections(changes);
    retireArchivedPlaces();
    return changes;
  }

  //! Graph access is confined to applying the already computed mutation batch.
  void applyChanges(PlaceChanges& changes, SharedDsgInfo& dsg) const {
    if (changes.node_updates.empty() && changes.node_removals.empty()) {
      return;
    }

    std::lock_guard<std::mutex> lock(dsg.mutex);
    for (const auto& edge : changes.edge_removals) {
      dsg.graph->removeEdge(edge.k1, edge.k2);
    }

    for (const auto id : changes.node_removals) {
      dsg.graph->removeNode(id);
    }

    for (auto& [id, update] : changes.node_updates) {
      if (update.geometry_changed) {
        dsg.graph->addOrUpdateNode(config.layer, id, std::move(update.attrs));
      } else {
        auto& attrs = dsg.graph->getNode(id).attributes();
        attrs.is_active = update.attrs->is_active;
        attrs.last_update_time_ns = update.attrs->last_update_time_ns;
      }
    }

    for (auto& [edge, attrs] : changes.edge_updates) {
      dsg.graph->insertEdge(edge.k1, edge.k2, std::move(attrs));
    }
  }
};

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

size_t SurfacePlaceExtractor::regionsRebuilt() const { return impl_->regions_rebuilt; }

size_t SurfacePlaceExtractor::cachedPlaces() const { return impl_->regions.size(); }

size_t SurfacePlaceExtractor::activeColumns() const { return impl_->columns.size(); }

bool SurfacePlaceExtractor::stateEmpty() const {
  return impl_->columns.empty() && impl_->block_columns.empty() &&
         impl_->cells.empty() && impl_->regions.empty() &&
         impl_->support_index.empty() && impl_->footprint_bins.empty() &&
         impl_->place_neighbors.empty();
}

size_t SurfacePlaceExtractor::retainedVertices() const {
  size_t result = 0;
  for (const auto& [key, column] : impl_->columns) {
    result += column.archived_samples.size();
    for (const auto& [index, samples] : column.active_blocks) {
      result += samples.size();
    }
  }

  return result;
}

}  // namespace hydra
