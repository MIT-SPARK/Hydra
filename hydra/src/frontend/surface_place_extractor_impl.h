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

#include <algorithm>
#include <cmath>
#include <compare>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <stdexcept>
#include <utility>
#include <vector>

#include "hydra/frontend/surface_place_extractor.h"
#include "hydra/places/2d_places/place_geometry.h"
#include "hydra/utils/mesh_utilities.h"

namespace hydra {

struct SurfacePlaceExtractor::Impl {
  using Points = std::vector<Eigen::Vector3f>;
  using NodeId = spark_dsg::NodeId;
  using Place2dNodeAttributes = spark_dsg::Place2dNodeAttributes;

  static int64_t gridCoordinate(double position, double width) {
    const auto coordinate = std::floor(position / width);
    // The positive int64 endpoint rounds up to 2^63 when converted to double.
    const auto lower = static_cast<double>(std::numeric_limits<int64_t>::min());
    if (!std::isfinite(coordinate) || coordinate < lower || coordinate >= -lower) {
      throw std::invalid_argument("Surface place grid coordinate is out of range");
    }

    return static_cast<int64_t>(coordinate);
  }

  //! Fixed XY ownership region on the tile grid, independent of the voxel grid.
  struct TileIndex {
    int64_t x;
    int64_t y;

    static TileIndex fromPoint(const Eigen::Vector2d& point, double width) {
      return {gridCoordinate(point.x(), width), gridCoordinate(point.y(), width)};
    }

    auto operator<=>(const TileIndex&) const = default;

    std::optional<TileIndex> offset(int64_t dx, int64_t dy) const {
      const auto min = std::numeric_limits<int64_t>::min();
      const auto max = std::numeric_limits<int64_t>::max();
      if ((dx > 0 && x > max - dx) || (dx < 0 && x < min - dx) ||
          (dy > 0 && y > max - dy) || (dy < 0 && y < min - dy)) {
        return std::nullopt;
      }

      return TileIndex{x + dx, y + dy};
    }
  };

  //! Global voxel-resolution XY bin: rows follow Y and columns follow X.
  struct CellIndex {
    int64_t row;
    int64_t column;

    static CellIndex fromPoint(const Eigen::Vector3f& point, double width) {
      return {gridCoordinate(point.y(), width), gridCoordinate(point.x(), width)};
    }

    auto operator<=>(const CellIndex&) const = default;
  };

  //! Occupied cells for one label with Z spread bounded by the height threshold.
  struct SurfaceBand {
    uint32_t label;
    double min_height;
    //! Global cell row -> column -> support points.
    std::map<int64_t, std::map<int64_t, Points>> rows;
  };

  //! Rectangular occupied-cell support for one candidate surface place.
  struct Patch {
    explicit Patch(uint32_t label) : label(label) {}

    uint32_t label;
    std::set<CellIndex> support_cells;
    Points support_points;
    Place2dNodeAttributes attrs;
  };

  //! Identity support for a published patch; its geometry is cached separately.
  struct TrackedPatch {
    uint32_t label;
    double height;
    std::set<CellIndex> support_cells;
  };

  //! Semantically labeled mesh sample in the frontend graph coordinate frame.
  struct Sample {
    Eigen::Vector3f point;
    uint32_t label;
  };
  using Samples = std::vector<Sample>;

  //! Block provenance and patch identities survive until all tile blocks leave.
  struct Tile {
    spatial_hash::IndexHashMap<Samples> active_blocks;
    Samples archived_samples;
    std::map<NodeId, TrackedPatch> tracked_patches;
  };

  using TileSamples = std::map<TileIndex, Samples>;

  struct BlockReplacement {
    BlockIndex index;
    TileSamples samples;
  };

  enum class SupportRemoval { Discard, Archive };
  using PlaceEdge = spark_dsg::EdgeKey;

  struct ColumnRange {
    int64_t first;
    int64_t last;
    auto operator<=>(const ColumnRange&) const = default;
  };

  struct PatchMatch {
    size_t overlap;
    size_t candidate;
    NodeId node;
    auto operator<=>(const PatchMatch&) const = default;
  };

  struct PlaceUpdate {
    TileIndex tile_index;
    Place2dNodeAttributes::Ptr attrs;
    bool geometry_changed = true;
  };

  //! Coalesce active observations and archival into one final mutation per node.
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
        sinks(Sink::instantiate(config.sinks, robot)),
        tile_width(config.pure_final_place_size / std::sqrt(2.0)) {}

  const Config& config;
  std::set<uint32_t> labels;
  spark_dsg::NodeSymbol next_id;
  Sink::List sinks;
  //! Width in meters; the tile diagonal equals the place size limit.
  double tile_width;
  size_t tiles_rebuilt = 0;
  //! Raw support and patch identities for live tiles and pending final rebuilds.
  std::map<TileIndex, Tile> active_tiles;
  //! Reverse block provenance makes replacement and archival local to their tiles.
  spatial_hash::IndexHashMap<std::set<TileIndex>> block_tiles;
  //! Lightweight geometry for active places and their direct archived neighbors.
  std::map<TileIndex, std::map<NodeId, Place2dNodeAttributes>> place_footprints;
  //! Symmetric place adjacency, distinct from neighboring cells or tiles.
  std::map<NodeId, std::set<NodeId>> place_neighbors;
  std::set<TileIndex> dirty_tiles;
  std::set<TileIndex> archived_tiles;

  void removeBlockSupport(const BlockIndex& index, SupportRemoval mode) {
    const auto found = block_tiles.find(index);
    if (found == block_tiles.end()) {
      return;
    }

    for (const auto& tile_index : found->second) {
      auto& tile = active_tiles.at(tile_index);
      const auto block = tile.active_blocks.find(index);
      if (mode == SupportRemoval::Archive) {
        tile.archived_samples.insert(
            tile.archived_samples.end(), block->second.begin(), block->second.end());
      }

      tile.active_blocks.erase(block);
      if (mode == SupportRemoval::Archive) {
        archived_tiles.insert(tile_index);
      } else {
        dirty_tiles.insert(tile_index);
      }
    }

    block_tiles.erase(found);
  }

  void addSample(TileSamples& samples, const Sample& sample, double cell_width) const {
    const auto cell = CellIndex::fromPoint(sample.point, cell_width);
    const Eigen::Vector2d cell_min(cell.column * cell_width, cell.row * cell_width);
    const Eigen::Vector2d cell_max = cell_min + Eigen::Vector2d::Constant(cell_width);
    const auto first = TileIndex::fromPoint(cell_min, tile_width);
    const auto last = TileIndex::fromPoint(cell_max, tile_width);

    // The two grids need not align. Share a seam cell's support with every tile it
    // touches; each tile will clip the fitted boundary to its own XY bounds.
    for (int64_t x = first.x; x <= last.x; ++x) {
      for (int64_t y = first.y; y <= last.y; ++y) {
        const TileIndex tile_index{x, y};
        samples[tile_index].push_back(sample);
      }
    }
  }

  TileSamples selectBlockSamples(const MeshBlock& block, double cell_width) const {
    TileSamples samples;
    MeshVertexSet seen;
    seen.reserve(block.numVertices());
    for (const auto& [label, indices] : selectMeshVertices(block, labels, seen)) {
      for (const auto index : indices) {
        addSample(samples, {block.pos(index), label}, cell_width);
      }
    }

    return samples;
  }

  void replaceBlock(BlockReplacement& replacement) {
    removeBlockSupport(replacement.index, SupportRemoval::Discard);
    for (auto& [tile_index, samples] : replacement.samples) {
      active_tiles[tile_index].active_blocks[replacement.index] = std::move(samples);
      block_tiles[replacement.index].insert(tile_index);
      dirty_tiles.insert(tile_index);
    }
  }

  static std::map<uint32_t, Points> collectSamplesByLabel(const Tile& tile) {
    auto sample_count = tile.archived_samples.size();
    for (const auto& [index, samples] : tile.active_blocks) {
      sample_count += samples.size();
    }

    std::map<uint32_t, Points> labeled;
    MeshVertexSet seen;
    seen.reserve(sample_count);
    const auto add = [&](const Samples& samples) {
      for (const auto& sample : samples) {
        const auto& point = sample.point;
        if (seen.insert({point.x(), point.y(), point.z(), sample.label}).second) {
          labeled[sample.label].push_back(point);
        }
      }
    };
    add(tile.archived_samples);
    for (const auto& [index, samples] : tile.active_blocks) {
      add(samples);
    }

    return labeled;
  }

  std::vector<SurfaceBand> rasterizeTile(const Tile& tile, double cell_width) const {
    auto labeled = collectSamplesByLabel(tile);
    std::vector<SurfaceBand> bands;
    for (auto& [label, points] : labeled) {
      std::sort(points.begin(), points.end(), [](const auto& lhs, const auto& rhs) {
        return lhs.z() < rhs.z();
      });
      for (const auto& point : points) {
        // Bound the whole band's height spread, rather than chaining nearby Zs.
        if (bands.empty() || bands.back().label != label ||
            point.z() - bands.back().min_height > config.place_max_neighbor_z_diff) {
          bands.push_back({label, point.z(), {}});
        }

        const auto cell = CellIndex::fromPoint(point, cell_width);
        bands.back().rows[cell.row][cell.column].push_back(point);
      }
    }

    return bands;
  }

  static std::map<ColumnRange, size_t> appendRow(
      uint32_t label,
      int64_t row,
      const std::map<int64_t, Points>& columns,
      const std::map<ColumnRange, size_t>& previous_runs,
      std::vector<Patch>& patches) {
    std::map<ColumnRange, size_t> current_runs;
    auto next_run = columns.begin();
    while (next_run != columns.end()) {
      const auto run_begin = next_run;
      auto last_column = next_run->first;
      ++next_run;
      while (next_run != columns.end() && next_run->first == last_column + 1) {
        last_column = next_run->first;
        ++next_run;
      }

      const ColumnRange range{run_begin->first, last_column};
      const auto continuation = previous_runs.find(range);
      const auto patch_index =
          continuation == previous_runs.end() ? patches.size() : continuation->second;
      if (continuation == previous_runs.end()) {
        patches.emplace_back(label);
      }

      current_runs.emplace(range, patch_index);
      auto& patch = patches[patch_index];
      for (auto cell = run_begin; cell != next_run; ++cell) {
        patch.support_cells.insert({row, cell->first});
        patch.support_points.insert(
            patch.support_points.end(), cell->second.begin(), cell->second.end());
      }
    }

    return current_runs;
  }

  static std::vector<Patch> buildCellPatches(const std::vector<SurfaceBand>& bands) {
    // A patch extends only through consecutive rows with the same occupied column
    // range. Its support cells therefore form a filled rectangle, preserving gaps
    // and concavities by splitting them into separate place candidates.
    std::vector<Patch> patches;
    for (const auto& band : bands) {
      std::map<ColumnRange, size_t> previous_runs;
      std::optional<int64_t> previous_row;
      for (const auto& [row, columns] : band.rows) {
        if (!previous_row || row != *previous_row + 1) {
          previous_runs.clear();
        }

        previous_runs = appendRow(band.label, row, columns, previous_runs, patches);
        previous_row = row;
      }
    }

    return patches;
  }

  //! Return only valid footprints clipped to the owning tile and within size limits.
  std::vector<Patch> fitTilePatches(const TileIndex& tile_index,
                                    const Tile& tile,
                                    double cell_width) const {
    const auto bands = rasterizeTile(tile, cell_width);
    auto patches = buildCellPatches(bands);
    const Eigen::Vector2d tile_min(tile_index.x * tile_width,
                                   tile_index.y * tile_width);
    const Eigen::Vector2d tile_max = tile_min + Eigen::Vector2d::Constant(tile_width);
    std::vector<Patch> fitted;
    fitted.reserve(patches.size());
    for (auto& patch : patches) {
      if (patch.support_points.size() < config.min_final_place_points) {
        continue;
      }

      // Borrowed seam support remains intact; only the footprint is tile-clipped.
      patch.attrs.semantic_label = patch.label;
      if (!fitSurfacePlace(patch.support_points,
                           config.connection_ellipse_scale_factor,
                           patch.attrs) ||
          !clipSurfacePlace(tile_min,
                            tile_max,
                            config.connection_ellipse_scale_factor,
                            patch.attrs) ||
          surfacePlaceSize(patch.attrs.boundary) > config.pure_final_place_size) {
        continue;
      }

      fitted.push_back(std::move(patch));
    }

    return fitted;
  }

  std::map<size_t, NodeId> matchPatches(const std::vector<Patch>& candidates,
                                        const Tile& tile) const {
    std::vector<PatchMatch> matches;
    for (size_t i = 0; i < candidates.size(); ++i) {
      const auto& candidate = candidates[i];
      for (const auto& [id, previous_patch] : tile.tracked_patches) {
        if (previous_patch.label != candidate.label ||
            std::abs(previous_patch.height - candidate.attrs.position.z()) >
                config.place_max_neighbor_z_diff) {
          continue;
        }

        size_t overlap = 0;
        for (const auto& cell : candidate.support_cells) {
          overlap += previous_patch.support_cells.count(cell);
        }

        if (overlap) {
          matches.push_back({overlap, i, id});
        }
      }
    }

    // Greedy one-to-one matching preserves IDs for the strongest shared-cell
    // support, independently of point count or changing hull vertices.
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

  void queueTileUpdates(const TileIndex& tile_index,
                        Tile& tile,
                        std::vector<Patch>& candidates,
                        const std::map<size_t, NodeId>& associations,
                        uint64_t stamp,
                        PlaceChanges& changes) {
    std::set<NodeId> assigned;
    for (const auto& [index, id] : associations) {
      assigned.insert(id);
    }

    for (const auto& [id, old] : tile.tracked_patches) {
      if (!assigned.count(id)) {
        changes.node_updates.erase(id);
        changes.node_removals.insert(id);
        place_footprints[tile_index].erase(id);
      }
    }

    tile.tracked_patches.clear();
    for (size_t i = 0; i < candidates.size(); ++i) {
      auto& candidate = candidates[i];
      const auto association = associations.find(i);
      const NodeId id = association == associations.end() ? static_cast<NodeId>(next_id)
                                                          : association->second;
      if (association == associations.end()) {
        ++next_id;
      }

      candidate.attrs.num_support_points = candidate.support_points.size();
      candidate.attrs.max_extent = config.pure_final_place_size;
      candidate.attrs.last_update_time_ns = stamp;
      // All patches in a tile share its activity flag, even when an individual
      // patch has only archived support.
      candidate.attrs.is_active = !tile.active_blocks.empty();
      auto published = std::make_unique<Place2dNodeAttributes>(candidate.attrs);
      published->points = std::move(candidate.support_points);
      changes.node_updates.insert_or_assign(
          id, PlaceUpdate{tile_index, std::move(published)});
      changes.node_removals.erase(id);
      place_footprints[tile_index].insert_or_assign(id, candidate.attrs);
      tile.tracked_patches.emplace(id,
                                   TrackedPatch{candidate.label,
                                                candidate.attrs.position.z(),
                                                std::move(candidate.support_cells)});
    }
  }

  void rebuildDirtyTiles(uint64_t stamp, double cell_width, PlaceChanges& changes) {
    for (const auto& tile_index : dirty_tiles) {
      archived_tiles.erase(tile_index);
      ++tiles_rebuilt;
      auto& tile = active_tiles.at(tile_index);
      auto candidates = fitTilePatches(tile_index, tile, cell_width);
      const auto associations = matchPatches(candidates, tile);
      queueTileUpdates(tile_index, tile, candidates, associations, stamp, changes);
      if (tile.active_blocks.empty()) {
        // The batch owns any final geometry; release raw support and matching
        // state once every block contributing to this tile has left.
        active_tiles.erase(tile_index);
      }
    }

    dirty_tiles.clear();
  }

  void updateArchivedTiles(uint64_t stamp, PlaceChanges& changes) {
    for (const auto& tile_index : archived_tiles) {
      auto& tile = active_tiles.at(tile_index);
      for (const auto& [id, tracked] : tile.tracked_patches) {
        auto& attrs = place_footprints.at(tile_index).at(id);
        attrs.is_active = !tile.active_blocks.empty();
        attrs.last_update_time_ns = stamp;
        changes.node_updates.insert_or_assign(
            id,
            PlaceUpdate{
                tile_index, std::make_unique<Place2dNodeAttributes>(attrs), false});
      }

      if (tile.active_blocks.empty()) {
        active_tiles.erase(tile_index);
      }
    }

    archived_tiles.clear();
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
    const auto previous = takePlaceNeighbors(id);
    for (const auto other : previous) {
      changes.edge_removals.emplace(id, other);
    }
  }

  void retireArchivedPlaces() {
    // Retain active places and exactly one graph hop of archived neighbors.
    std::set<NodeId> retained;
    for (const auto& [key, places] : place_footprints) {
      for (const auto& [id, attrs] : places) {
        if (!attrs.is_active) {
          continue;
        }

        retained.insert(id);
        const auto adjacent = place_neighbors.find(id);
        if (adjacent != place_neighbors.end()) {
          retained.insert(adjacent->second.begin(), adjacent->second.end());
        }
      }
    }

    auto tile = place_footprints.begin();
    while (tile != place_footprints.end()) {
      auto place = tile->second.begin();
      while (place != tile->second.end()) {
        if (retained.count(place->first)) {
          ++place;
          continue;
        }

        // Retirement only releases local state; published graph history remains.
        takePlaceNeighbors(place->first);
        place = tile->second.erase(place);
      }

      if (tile->second.empty()) {
        tile = place_footprints.erase(tile);
      } else {
        ++tile;
      }
    }
  }

  void updatePlaceConnections(PlaceChanges& changes) {
    for (const auto id : changes.node_removals) {
      queueEdgeRemovals(id, changes);
    }

    for (const auto& [id, update] : changes.node_updates) {
      if (!update.geometry_changed) {
        continue;
      }

      queueEdgeRemovals(id, changes);
    }

    // Only changed places need new incident edges; each updated pair is checked
    // once. Tile lookup limits the search to nearby cached place footprints.
    // Each ellipse reaches at most scale * tile_width from its center.
    const int radius = 1 + std::ceil(2 * config.connection_ellipse_scale_factor);
    for (const auto& [id, update] : changes.node_updates) {
      if (!update.geometry_changed) {
        continue;
      }

      for (int64_t x = -radius; x <= radius; ++x) {
        for (int64_t y = -radius; y <= radius; ++y) {
          const auto neighbor_tile = update.tile_index.offset(x, y);
          if (!neighbor_tile) {
            continue;
          }

          const auto found = place_footprints.find(*neighbor_tile);
          if (found == place_footprints.end()) {
            continue;
          }

          for (const auto& [other_id, other_attrs] : found->second) {
            const auto other_update = changes.node_updates.find(other_id);
            if (other_id == id ||
                (other_update != changes.node_updates.end() &&
                 other_update->second.geometry_changed && other_id < id)) {
              continue;
            }

            spark_dsg::EdgeAttributes edge;
            if (!shouldAddPlaceConnection(*update.attrs,
                                          other_attrs,
                                          config.place_overlap_threshold,
                                          config.place_max_neighbor_z_diff,
                                          edge)) {
              continue;
            }

            changes.edge_updates.emplace(PlaceEdge(id, other_id), edge.clone());
            place_neighbors[id].insert(other_id);
            place_neighbors[other_id].insert(id);
          }
        }
      }
    }
  }

  PlaceChanges computeChanges(const ActiveWindowOutput& msg) {
    tiles_rebuilt = 0;
    const auto cell_width = msg.map().config.voxel_size;
    std::vector<BlockReplacement> replacements;
    for (const auto& block : msg.map().getMeshLayer()) {
      replacements.push_back({block.index, selectBlockSamples(block, cell_width)});
    }

    for (auto& replacement : replacements) {
      replaceBlock(replacement);
    }

    PlaceChanges changes;
    for (const auto& index : msg.archived) {
      removeBlockSupport(index, SupportRemoval::Archive);
    }

    rebuildDirtyTiles(msg.timestamp_ns, cell_width, changes);
    updateArchivedTiles(msg.timestamp_ns, changes);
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

}  // namespace hydra
