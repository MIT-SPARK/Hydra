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
#include <iterator>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <tuple>
#include <unordered_map>
#include <vector>

#include "hydra/frontend/surface_place_regions.h"
#include "hydra/utils/mesh_utilities.h"
#include "hydra/utils/timing_utilities.h"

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
      labels_(labels),
      next_id_(this->config.prefix, 0),
      sinks_(Sink::instantiate(this->config.sinks, robot)) {}

void SurfacePlaceExtractor::call(const ActiveWindowOutput& msg,
                                 SharedDsgInfo& dsg,
                                 FrontendOutput&,
                                 const VolumetricWindow*) {
  timing::ScopedTimer timer("frontend/places_2d", msg.timestamp_ns, true, 1, false);
  auto changes = computeChanges(msg);
  applyChanges(changes, dsg);
}

void SurfacePlaceExtractor::callPostUpdate(SharedDsgInfo& dsg, FrontendOutput& output) {
  Sink::callAll(sinks_, output.timestamp_ns, *dsg.graph);
}

SurfaceCellIndex SurfacePlaceExtractor::footprintBin(const Attributes& attrs) const {
  return SurfaceCellIndex::fromPoint(attrs.position.cast<float>(),
                                     config.pure_final_place_size);
}

auto SurfacePlaceExtractor::selectBlockSamples(const MeshBlock& block) const
    -> BlockReplacement {
  BlockReplacement replacement{block.index, {}};
  MeshVertexSet seen;
  seen.reserve(block.numVertices());
  for (const auto& [label, indices] : selectMeshVertices(block, labels_, seen)) {
    for (const auto index : indices) {
      const auto point = block.pos(index);
      const auto cell = SurfaceCellIndex::fromPoint(point, config.cell_size);
      replacement.columns[cell].push_back({point, label});
    }
  }

  return replacement;
}

void SurfacePlaceExtractor::removeBlockSupport(const BlockIndex& index, bool archive) {
  const auto found = block_columns_.find(index);
  if (found == block_columns_.end()) {
    return;
  }

  for (const auto& key : found->second) {
    auto& column = columns_.at(key);
    auto block = column.active_blocks.extract(index);
    if (archive) {
      const auto& samples = block.mapped();
      column.archived_samples.insert(
          column.archived_samples.end(), samples.begin(), samples.end());
      activity_columns_.insert(key);
    } else {
      dirty_columns_.insert(key);
    }
  }

  block_columns_.erase(found);
}

void SurfacePlaceExtractor::replaceBlock(BlockReplacement& replacement) {
  removeBlockSupport(replacement.index, false);
  for (auto& [key, samples] : replacement.columns) {
    columns_[key].active_blocks[replacement.index] = std::move(samples);
    block_columns_[replacement.index].insert(key);
    dirty_columns_.insert(key);
  }
}

bool SurfacePlaceExtractor::supports(const Samples& samples,
                                     const SurfaceRegionCell& cell) {
  return std::ranges::any_of(samples, [&](const auto& sample) {
    return sample.label == cell.label && sample.point.z() >= cell.height.min &&
           sample.point.z() <= cell.height.max;
  });
}

bool SurfacePlaceExtractor::cellActive(const Column& column,
                                       const SurfaceRegionCell& cell) {
  return std::ranges::any_of(column.active_blocks, [&](const auto& block) {
    return supports(block.second, cell);
  });
}

auto SurfacePlaceExtractor::collectSamples(const Column& column) -> Samples {
  auto samples = column.archived_samples;
  for (const auto& [index, block] : column.active_blocks) {
    samples.insert(samples.end(), block.begin(), block.end());
  }

  std::sort(samples.begin(), samples.end(), [](const auto& lhs, const auto& rhs) {
    return std::tuple(lhs.label, lhs.point.z(), lhs.point.x(), lhs.point.y()) <
           std::tuple(rhs.label, rhs.point.z(), rhs.point.x(), rhs.point.y());
  });
  const auto end =
      std::unique(samples.begin(), samples.end(), [](const auto& lhs, const auto& rhs) {
        return lhs.label == rhs.label && lhs.point == rhs.point;
      });
  samples.erase(end, samples.end());
  return samples;
}

void SurfacePlaceExtractor::rebuildColumn(const SurfaceCellIndex& index,
                                          CellIds& candidates) {
  auto& column = columns_.at(index);
  for (const auto id : column.cells) {
    cells_.erase(id);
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
    const auto id = next_cell_;
    ++next_cell_;
    cells_.emplace(id, std::move(cell));
    column.cells.insert(id);
    candidates.insert(id);
    begin = end;
  }
}

auto SurfacePlaceExtractor::affectedRegions() const -> NodeIds {
  NodeIds affected;
  for (const auto& index : dirty_columns_) {
    for (const auto delta :
         {SurfaceCellIndex{0, 0}, {0, 1}, {0, -1}, {1, 0}, {-1, 0}}) {
      const auto key = index.offset(delta.row, delta.column);
      if (!key) {
        continue;
      }

      const auto column = columns_.find(*key);
      if (column == columns_.end()) {
        continue;
      }

      for (const auto id : column->second.cells) {
        const auto& cell = cells_.at(id);
        if (cell.owner) {
          affected.insert(*cell.owner);
        }
      }
    }
  }

  return affected;
}

void SurfacePlaceExtractor::unindexRegion(NodeId id) {
  const auto& region = regions_.at(id);
  for (const auto& [cell, height] : region.support) {
    auto found = support_index_.find(cell);
    found->second.erase(id);
    if (found->second.empty()) {
      support_index_.erase(found);
    }
  }

  const auto bin = footprintBin(region.attrs);
  auto found = footprint_bins_.find(bin);
  found->second.erase(id);
  if (found->second.empty()) {
    footprint_bins_.erase(found);
  }
}

auto SurfacePlaceExtractor::matchPatches(const Patches& patches,
                                         const Regions& previous) const
    -> PatchMatches {
  struct PatchMatch {
    size_t overlap;
    size_t candidate;
    NodeId node;
    auto operator<=>(const PatchMatch&) const = default;
  };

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
  PatchMatches associations;
  NodeIds assigned;
  for (const auto& match : matches) {
    if (!associations.count(match.candidate) && assigned.insert(match.node).second) {
      associations.emplace(match.candidate, match.node);
    }
  }

  return associations;
}

void SurfacePlaceExtractor::publishPatch(NodeId id,
                                         Region& patch,
                                         uint64_t stamp,
                                         PlaceChanges& changes) {
  patch.attrs.last_update_time_ns = stamp;
  auto published = std::make_unique<Attributes>(patch.attrs);
  for (const auto cell_id : patch.cells) {
    auto& cell = cells_.at(cell_id);
    cell.owner = id;
    published->points.insert(
        published->points.end(), cell.points.begin(), cell.points.end());
  }

  for (const auto& [cell, height] : patch.support) {
    support_index_[cell].insert(id);
  }

  footprint_bins_[footprintBin(patch.attrs)].insert(id);
  regions_.emplace(id, std::move(patch));
  changes.node_updates.emplace(id, std::move(published));
  changes.node_removals.erase(id);
}

void SurfacePlaceExtractor::includeSparseSupport(CellIds& candidates) const {
  struct PendingCell {
    size_t id;
    double distance;
  };
  std::deque<PendingCell> frontier;
  for (const auto id : candidates) {
    frontier.push_back({id, 0});
  }

  // Bound repair to nearby unassigned support; assigned regions_ stay frozen.
  while (!frontier.empty()) {
    const auto pending = frontier.front();
    frontier.pop_front();
    const auto distance = pending.distance + config.cell_size;
    if (distance > 2 * config.pure_final_place_size) {
      continue;
    }

    const auto& cell = cells_.at(pending.id);
    for (const auto delta : {SurfaceCellIndex{0, 1}, {0, -1}, {1, 0}, {-1, 0}}) {
      const auto key = cell.index.offset(delta.row, delta.column);
      if (!key || !columns_.count(*key)) {
        continue;
      }

      for (const auto id : columns_.at(*key).cells) {
        const auto& neighbor = cells_.at(id);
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

void SurfacePlaceExtractor::rebuildRegions(uint64_t stamp, PlaceChanges& changes) {
  const auto affected = affectedRegions();
  Regions previous;
  CellIds candidates;
  for (const auto id : affected) {
    unindexRegion(id);
    auto region = regions_.extract(id);
    candidates.insert(region.mapped().cells.begin(), region.mapped().cells.end());
    previous.emplace(id, std::move(region.mapped()));
    changes.node_removals.insert(id);
  }

  for (const auto& index : dirty_columns_) {
    for (const auto id : columns_.at(index).cells) {
      candidates.erase(id);
    }

    rebuildColumn(index, candidates);
  }

  includeSparseSupport(candidates);
  for (const auto id : candidates) {
    auto& cell = cells_.at(id);
    cell.owner.reset();
    if (!cell.active) {
      activity_columns_.insert(cell.index);
    }
  }

  regions_rebuilt_ = affected.size();
  auto patches = SurfaceRegionGrowing(config, cells_, candidates).extract();
  const auto associations = matchPatches(patches, previous);
  for (size_t i = 0; i < patches.size(); ++i) {
    const auto found = associations.find(i);
    const NodeId id =
        found == associations.end() ? static_cast<NodeId>(next_id_) : found->second;
    if (found == associations.end()) {
      ++next_id_;
    }

    publishPatch(id, patches[i], stamp, changes);
  }

  activity_columns_.insert(dirty_columns_.begin(), dirty_columns_.end());
  dirty_columns_.clear();
}

void SurfacePlaceExtractor::releaseCell(size_t id) {
  const auto& cell = cells_.at(id);
  auto& column = columns_.at(cell.index);
  auto& archived = column.archived_samples;
  std::erase_if(archived, [&](const auto& sample) {
    return sample.label == cell.label && sample.point.z() >= cell.height.min &&
           sample.point.z() <= cell.height.max;
  });
  column.cells.erase(id);
  cells_.erase(id);
}

void SurfacePlaceExtractor::updateActivity(uint64_t stamp, PlaceChanges& changes) {
  NodeIds affected;
  std::set<SurfaceCellIndex> visited = activity_columns_;
  for (const auto& [id, update] : changes.node_updates) {
    affected.insert(id);
  }

  for (const auto& index : activity_columns_) {
    for (const auto id : columns_.at(index).cells) {
      auto& cell = cells_.at(id);
      cell.active = cellActive(columns_.at(index), cell);
      if (cell.owner) {
        affected.insert(*cell.owner);
      }
    }
  }

  for (const auto id : affected) {
    auto& region = regions_.at(id);
    const auto active = std::ranges::any_of(
        region.cells, [&](auto cell) { return cells_.at(cell).active; });
    region.attrs.is_active = active;
    region.attrs.last_update_time_ns = stamp;
    const auto update = changes.node_updates.find(id);
    if (update != changes.node_updates.end()) {
      update->second->is_active = active;
    } else {
      changes.activity_updates.emplace(id, ActivityUpdate{active, stamp});
    }

    if (active) {
      continue;
    }

    for (const auto cell : region.cells) {
      visited.insert(cells_.at(cell).index);
      releaseCell(cell);
    }

    region.cells.clear();
  }

  for (const auto& index : visited) {
    auto& column = columns_.at(index);
    const auto ids = column.cells;
    for (const auto id : ids) {
      const auto& cell = cells_.at(id);
      if (!cell.active && !cell.owner) {
        releaseCell(id);
      }
    }

    if (column.cells.empty() && column.active_blocks.empty()) {
      columns_.erase(index);
    }
  }

  activity_columns_.clear();
}

auto SurfacePlaceExtractor::takePlaceNeighbors(NodeId id) -> NodeIds {
  auto node = place_neighbors_.extract(id);
  if (node.empty()) {
    return {};
  }

  for (const auto other : node.mapped()) {
    auto& adjacent = place_neighbors_.at(other);
    adjacent.erase(id);
    if (adjacent.empty()) {
      place_neighbors_.erase(other);
    }
  }

  return std::move(node.mapped());
}

void SurfacePlaceExtractor::queueEdgeRemovals(NodeId id, PlaceChanges& changes) {
  for (const auto other : takePlaceNeighbors(id)) {
    changes.edge_removals.emplace(id, other);
  }
}

auto SurfacePlaceExtractor::connectionCandidates(NodeId id) const
    -> ConnectionCandidates {
  const auto& region = regions_.at(id);
  ConnectionCandidates neighbors;
  for (const auto& [cell, height] : region.support) {
    for (const auto delta :
         {SurfaceCellIndex{0, 0}, {0, 1}, {0, -1}, {1, 0}, {-1, 0}}) {
      const auto key = cell.offset(delta.row, delta.column);
      if (key && support_index_.count(*key)) {
        const auto& nearby = support_index_.at(*key);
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
      if (key && footprint_bins_.count(*key)) {
        const auto& nearby = footprint_bins_.at(*key);
        neighbors.nearby.insert(nearby.begin(), nearby.end());
      }
    }
  }

  neighbors.nearby.insert(neighbors.adjacent.begin(), neighbors.adjacent.end());
  neighbors.nearby.erase(id);
  return neighbors;
}

void SurfacePlaceExtractor::updatePlaceConnections(PlaceChanges& changes) {
  for (const auto id : changes.node_removals) {
    queueEdgeRemovals(id, changes);
  }

  for (const auto& [id, attrs] : changes.node_updates) {
    queueEdgeRemovals(id, changes);
  }

  for (const auto& [id, attrs] : changes.node_updates) {
    const auto& region = regions_.at(id);
    const auto candidates = connectionCandidates(id);
    for (const auto other_id : candidates.nearby) {
      if (other_id < id && changes.node_updates.count(other_id)) {
        continue;
      }

      const auto& other = regions_.at(other_id);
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
      place_neighbors_[id].insert(other_id);
      place_neighbors_[other_id].insert(id);
    }
  }
}

void SurfacePlaceExtractor::retireArchivedPlaces() {
  std::vector<NodeId> retired;
  for (const auto& [id, region] : regions_) {
    if (region.attrs.is_active) {
      continue;
    }

    const auto neighbors = place_neighbors_.find(id);
    const auto adjacent = neighbors != place_neighbors_.end() &&
                          std::ranges::any_of(neighbors->second, [&](auto other) {
                            return regions_.at(other).attrs.is_active;
                          });
    if (!adjacent) {
      retired.push_back(id);
    }
  }

  for (const auto id : retired) {
    unindexRegion(id);
    takePlaceNeighbors(id);
    regions_.erase(id);
  }
}

auto SurfacePlaceExtractor::computeChanges(const ActiveWindowOutput& msg)
    -> PlaceChanges {
  regions_rebuilt_ = 0;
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
  if (changes.node_updates.empty() && changes.node_removals.empty() &&
      changes.activity_updates.empty()) {
    return changes;
  }

  updatePlaceConnections(changes);
  retireArchivedPlaces();
  return changes;
}

void SurfacePlaceExtractor::applyChanges(PlaceChanges& changes,
                                         SharedDsgInfo& dsg) const {
  if (changes.node_updates.empty() && changes.node_removals.empty() &&
      changes.activity_updates.empty()) {
    return;
  }

  std::lock_guard<std::mutex> lock(dsg.mutex);
  for (const auto& edge : changes.edge_removals) {
    dsg.graph->removeEdge(edge.k1, edge.k2);
  }

  for (const auto id : changes.node_removals) {
    dsg.graph->removeNode(id);
  }

  for (auto& [id, attrs] : changes.node_updates) {
    dsg.graph->addOrUpdateNode(config.layer, id, std::move(attrs));
  }

  for (const auto& [id, update] : changes.activity_updates) {
    auto& attrs = dsg.graph->getNode(id).attributes();
    attrs.is_active = update.is_active;
    attrs.last_update_time_ns = update.timestamp_ns;
  }

  for (auto& [edge, attrs] : changes.edge_updates) {
    dsg.graph->insertEdge(edge.k1, edge.k2, std::move(attrs));
  }
}

}  // namespace hydra
