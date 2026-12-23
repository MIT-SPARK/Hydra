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

#include <array>
#include <cmath>
#include <numeric>
#include <optional>

#include "hydra/places/2d_places/place_geometry.h"
#include "hydra/utils/mesh_utilities.h"

namespace hydra {
namespace {

const auto registration = config::RegistrationWithConfig<SurfacePlaceExtractor,
                                                         SurfacePlaceExtractor,
                                                         SurfacePlaceExtractor::Config,
                                                         std::set<uint32_t>,
                                                         RobotConfig>("place_2d");

using TileKey = std::array<int64_t, 2>;
using CellKey = std::array<int64_t, 2>;  // row, column
using Points = std::vector<Eigen::Vector3f>;
using spark_dsg::NodeId;
using spark_dsg::Place2dNodeAttributes;

struct Patch {
  uint32_t label;
  std::set<CellKey> cells;
  Points points;
  Place2dNodeAttributes attrs;
};

struct Sample {
  Eigen::Vector3f point;
  uint32_t label;
};

using Samples = std::vector<Sample>;
using RowCells = std::map<int64_t, std::map<int64_t, Points>>;
using SurfaceRows = std::map<std::pair<uint32_t, int64_t>, RowCells>;

struct Tile {
  spatial_hash::IndexHashMap<Samples> active;
  Samples archived;
  std::map<NodeId, Patch> patches;
};

bool fitPatch(Patch& patch, double ellipse_scale) {
  auto& attrs = patch.attrs;
  attrs.semantic_label = patch.label;
  return fitSurfacePlace(patch.points, ellipse_scale, attrs);
}

}  // namespace

void declare_config(SurfacePlaceExtractor::Config& config) {
  using namespace config;
  name("SurfacePlaceExtractor::Config");
  base<VerbosityConfig>(config);
  field(config.layer, "layer");
  field<CharConversion>(config.prefix, "prefix");
  field(config.pure_final_place_size, "pure_final_place_size", "m");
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
  check(config.min_final_place_points, GE, 3, "min_final_place_points");
  checkCondition(std::isfinite(config.pure_final_place_size), "finite place size");
  checkCondition(std::isfinite(config.place_max_neighbor_z_diff),
                 "finite height threshold");
  checkCondition(std::isfinite(config.connection_ellipse_scale_factor),
                 "finite ellipse scale");
}

SurfacePlaceExtractor::Config::Config() : VerbosityConfig("surface_places") {}

struct SurfacePlaceExtractor::Impl {
  Impl(const Config& config, const std::set<uint32_t>& labels, const RobotConfig& robot)
      : config(config),
        labels(labels),
        next_id(config.prefix, 0),
        sinks(Sink::instantiate(config.sinks, robot)),
        tile_size(config.pure_final_place_size / (std::sqrt(2.0) * 1.000001)) {}

  const Config& config;
  std::set<uint32_t> labels;
  spark_dsg::NodeSymbol next_id;
  Sink::List sinks;
  double tile_size;
  size_t tiles_rebuilt = 0;
  std::map<TileKey, Tile> tiles;
  spatial_hash::IndexHashMap<std::set<TileKey>> block_tiles;
  std::map<TileKey, std::set<NodeId>> tile_nodes;
  std::set<TileKey> dirty;

  void remove(const BlockIndex& index, bool archive) {
    const auto found = block_tiles.find(index);
    if (found == block_tiles.end()) {
      return;
    }

    for (const auto& key : found->second) {
      auto& tile = tiles.at(key);
      const auto iter = tile.active.find(index);
      if (archive) {
        tile.archived.insert(
            tile.archived.end(), iter->second.begin(), iter->second.end());
      }

      tile.active.erase(iter);
      dirty.insert(key);
    }

    block_tiles.erase(found);
  }

  void replace(const MeshBlock& block, double resolution) {
    remove(block.index, false);
    MeshVertexSet seen;
    seen.reserve(block.numVertices());
    for (const auto& [label, indices] : selectMeshVertices(block, labels, seen)) {
      for (const auto index : indices) {
        const auto point = block.pos(index);
        const Eigen::Vector2d cell_min =
            (point.head<2>().cast<double>() / resolution).array().floor() * resolution;
        const Eigen::Vector2d cell_max =
            cell_min + Eigen::Vector2d::Constant(resolution);
        const TileKey first{static_cast<int64_t>(std::floor(cell_min.x() / tile_size)),
                            static_cast<int64_t>(std::floor(cell_min.y() / tile_size))};
        const TileKey last{static_cast<int64_t>(std::floor(cell_max.x() / tile_size)),
                           static_cast<int64_t>(std::floor(cell_max.y() / tile_size))};
        // Share a cell's support across a seam, then clip its fitted geometry.
        for (int64_t x = first[0]; x <= last[0]; ++x) {
          for (int64_t y = first[1]; y <= last[1]; ++y) {
            const TileKey key{x, y};
            tiles[key].active[block.index].push_back({point, label});
            block_tiles[block.index].insert(key);
            dirty.insert(key);
          }
        }
      }
    }
  }

  SurfaceRows groupSamples(const Tile& tile, double resolution) const {
    SurfaceRows rows;
    std::map<uint32_t, Points> labeled;
    auto sample_count = tile.archived.size();
    for (const auto& [index, samples] : tile.active) {
      sample_count += samples.size();
    }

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
    add(tile.archived);
    for (const auto& [index, samples] : tile.active) {
      add(samples);
    }

    for (auto& [label, points] : labeled) {
      std::sort(points.begin(), points.end(), [](const auto& lhs, const auto& rhs) {
        return lhs.z() < rhs.z();
      });
      std::optional<double> min_height;
      int64_t band = 0;
      for (const auto& point : points) {
        if (!min_height || point.z() - *min_height > config.place_max_neighbor_z_diff) {
          min_height = point.z();
          ++band;
        }

        const auto row = static_cast<int64_t>(std::floor(point.y() / resolution));
        const auto column = static_cast<int64_t>(std::floor(point.x() / resolution));
        rows[{label, band}][row][column].push_back(point);
      }
    }

    return rows;
  }

  // Equal runs in successive rows form convex patches without filling gaps.
  std::vector<Patch> patches(const Tile& tile, double resolution) const {
    const auto rows = groupSamples(tile, resolution);
    std::vector<Patch> result;
    for (const auto& [group, row_cells] : rows) {
      std::map<std::pair<int64_t, int64_t>, size_t> previous;
      std::optional<int64_t> previous_row;
      for (const auto& [row, columns] : row_cells) {
        if (!previous_row || row != *previous_row + 1) {
          previous.clear();
        }

        std::map<std::pair<int64_t, int64_t>, size_t> current;
        auto iter = columns.begin();
        while (iter != columns.end()) {
          const auto begin = iter;
          auto end_column = iter->first;
          ++iter;
          while (iter != columns.end() && iter->first == end_column + 1) {
            end_column = iter->first;
            ++iter;
          }

          const auto extent = std::make_pair(begin->first, end_column);
          const auto old = previous.find(extent);
          const auto patch_index = old == previous.end() ? result.size() : old->second;
          if (old == previous.end()) {
            auto& patch = result.emplace_back();
            patch.label = group.first;
          }

          current.emplace(extent, patch_index);
          auto& patch = result[patch_index];
          for (auto cell = begin; cell != iter; ++cell) {
            patch.cells.insert({row, cell->first});
            patch.points.insert(
                patch.points.end(), cell->second.begin(), cell->second.end());
          }
        }

        previous = std::move(current);
        previous_row = row;
      }
    }

    return result;
  }

  void reconcile(const TileKey& key,
                 const std::set<NodeId>& changed,
                 spark_dsg::SceneGraph& graph) {
    const int radius =
        1 + std::ceil(std::sqrt(2.0) * config.connection_ellipse_scale_factor);
    for (const auto id : changed) {
      const auto& node = graph.getNode(id);
      const auto siblings = node.siblings();
      for (const auto other : siblings) {
        graph.removeEdge(id, other);
      }

      const auto& attrs = node.attributes<Place2dNodeAttributes>();
      for (int x = -radius; x <= radius; ++x) {
        for (int y = -radius; y <= radius; ++y) {
          const TileKey neighbor{key[0] + x, key[1] + y};
          const auto found = tile_nodes.find(neighbor);
          if (found == tile_nodes.end()) {
            continue;
          }

          for (const auto other : found->second) {
            if (other == id || !graph.hasNode(other)) {
              continue;
            }

            const auto& target =
                graph.getNode(other).attributes<Place2dNodeAttributes>();
            spark_dsg::EdgeAttributes edge;
            if (shouldAddPlaceConnection(attrs,
                                         target,
                                         config.place_overlap_threshold,
                                         config.place_max_neighbor_z_diff,
                                         edge)) {
              graph.insertEdge(id, other, edge.clone());
            }
          }
        }
      }
    }
  }

  std::vector<Patch> fitCandidates(const TileKey& key,
                                   const Tile& tile,
                                   double resolution) const {
    auto candidates = patches(tile, resolution);
    for (auto& candidate : candidates) {
      if (candidate.points.size() < config.min_final_place_points) {
        continue;
      }

      const Eigen::Vector2d tile_min(key[0] * tile_size, key[1] * tile_size);
      const Eigen::Vector2d tile_max = tile_min + Eigen::Vector2d::Constant(tile_size);
      if (!fitPatch(candidate, config.connection_ellipse_scale_factor) ||
          !clipSurfacePlace(tile_min,
                            tile_max,
                            config.connection_ellipse_scale_factor,
                            candidate.attrs) ||
          surfacePlaceSize(candidate.attrs.boundary) > config.pure_final_place_size) {
        candidate.attrs.boundary.clear();
        continue;
      }
    }

    return candidates;
  }

  std::map<size_t, NodeId> associate(const std::vector<Patch>& candidates,
                                     const Tile& tile) const {
    std::vector<std::tuple<size_t, size_t, NodeId>> matches;
    for (size_t i = 0; i < candidates.size(); ++i) {
      const auto& candidate = candidates[i];
      if (candidate.attrs.boundary.size() < 3) {
        continue;
      }

      for (const auto& [id, old] : tile.patches) {
        if (old.label != candidate.label ||
            std::abs(old.attrs.position.z() - candidate.attrs.position.z()) >
                config.place_max_neighbor_z_diff) {
          continue;
        }

        size_t overlap = 0;
        for (const auto& cell : candidate.cells) {
          overlap += old.cells.count(cell);
        }

        if (overlap) {
          matches.emplace_back(overlap, i, id);
        }
      }
    }

    std::sort(matches.rbegin(), matches.rend());
    std::map<size_t, NodeId> associations;
    std::set<NodeId> assigned;
    for (const auto& [overlap, i, id] : matches) {
      if (!associations.count(i) && assigned.insert(id).second) {
        associations.emplace(i, id);
      }
    }

    return associations;
  }

  std::set<NodeId> publish(const TileKey& key,
                           Tile& tile,
                           std::vector<Patch>& candidates,
                           const std::map<size_t, NodeId>& associations,
                           uint64_t stamp,
                           spark_dsg::SceneGraph& graph) {
    std::set<NodeId> assigned;
    for (const auto& [index, id] : associations) {
      assigned.insert(id);
    }

    std::set<NodeId> changed;
    for (const auto& [id, old] : tile.patches) {
      if (!assigned.count(id)) {
        graph.removeNode(id);
        tile_nodes[key].erase(id);
      }
    }

    tile.patches.clear();
    for (size_t i = 0; i < candidates.size(); ++i) {
      auto& candidate = candidates[i];
      if (candidate.attrs.boundary.size() < 3) {
        continue;
      }

      const auto association = associations.find(i);
      const NodeId id = association == associations.end() ? static_cast<NodeId>(next_id)
                                                          : association->second;
      if (association == associations.end()) {
        ++next_id;
      }

      candidate.attrs.num_support_points = candidate.points.size();
      candidate.attrs.max_extent = config.pure_final_place_size;
      candidate.attrs.last_update_time_ns = stamp;
      candidate.attrs.is_active = !tile.active.empty();
      auto published = std::make_unique<Place2dNodeAttributes>(candidate.attrs);
      published->points = std::move(candidate.points);
      graph.addOrUpdateNode(config.layer, id, std::move(published));
      tile_nodes[key].insert(id);
      changed.insert(id);
      tile.patches.emplace(id, std::move(candidate));
    }

    return changed;
  }

  void rebuild(uint64_t stamp, double resolution, spark_dsg::SceneGraph& graph) {
    std::map<TileKey, std::set<NodeId>> changed;
    for (const auto& key : dirty) {
      ++tiles_rebuilt;
      auto& tile = tiles.at(key);
      auto candidates = fitCandidates(key, tile, resolution);
      const auto associations = associate(candidates, tile);
      changed.emplace(key, publish(key, tile, candidates, associations, stamp, graph));
      if (tile.active.empty()) {
        tiles.erase(key);
      }
    }

    dirty.clear();
    for (const auto& [key, ids] : changed) {
      reconcile(key, ids, graph);
    }
  }
};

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
  std::lock_guard<std::mutex> lock(dsg.mutex);
  impl_->tiles_rebuilt = 0;
  for (const auto& block : msg.map().getMeshLayer()) {
    impl_->replace(block, msg.map().config.voxel_size);
  }

  impl_->rebuild(msg.timestamp_ns, msg.map().config.voxel_size, *dsg.graph);
  for (const auto& index : msg.archived) {
    impl_->remove(index, true);
  }

  impl_->rebuild(msg.timestamp_ns, msg.map().config.voxel_size, *dsg.graph);

  Sink::callAll(impl_->sinks, msg.timestamp_ns, *dsg.graph);
}

size_t SurfacePlaceExtractor::tilesRebuilt() const { return impl_->tiles_rebuilt; }

size_t SurfacePlaceExtractor::retainedVertices() const {
  size_t result = 0;
  for (const auto& [key, tile] : impl_->tiles) {
    result += tile.archived.size();
    for (const auto& [index, samples] : tile.active) {
      result += samples.size();
    }
  }

  return result;
}

}  // namespace hydra
