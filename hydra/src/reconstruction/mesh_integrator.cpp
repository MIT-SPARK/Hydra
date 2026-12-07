// The original implementation from https://github.com/personalrobotics/OpenChisel and
// subsequent modifications falls under the following license:
//
// The MIT License (MIT)
// Copyright (c) 2014 Matthew Klingensmith and Ivan Dryanovski
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.
//
// Modifications are also subject to the following copyright and disclaimer:
//
// Copyright 2022 Massachusetts Institute of Technology.
// All Rights Reserved
//
// Research was sponsored by the United States Air Force Research Laboratory and
// the United States Air Force Artificial Intelligence Accelerator and was
// accomplished under Cooperative Agreement Number FA8750-19-2-1000. The views
// and conclusions contained in this document are those of the authors and should
// not be interpreted as representing the official policies, either expressed or
// implied, of the United States Air Force or the U.S. Government. The U.S.
// Government is authorized to reproduce and distribute reprints for Government
// purposes notwithstanding any copyright notation herein.
#include "hydra/reconstruction/mesh_integrator.h"

#include <config_utilities/config.h>
#include <config_utilities/types/conversions.h>
#include <config_utilities/validation.h>

#include <functional>
#include <iomanip>
#include <list>
#include <thread>

#include "hydra/common/config_utilities.h"
#include "hydra/common/run_settings.h"
#include "hydra/reconstruction/marching_cubes.h"
#include "hydra/reconstruction/volumetric_map.h"
#include "hydra/utils/logging.h"
#include "hydra/utils/printing.h"

namespace hydra {
namespace {

MeshIntegrator::Config resolveConfig(MeshIntegrator::Config config) {
  config.integrator_threads = config::ThreadNumConversion::getNumThreads(
      config.integrator_threads.value_or(RunSettings::instance().default_num_threads));
  return config::checkValid(config);
}

using spatial_hash::globalIndexFromLocalIndices;

template <typename Block>
Block* maybeGetBlockPtr(spatial_hash::BlockLayer<Block>* layer,
                        const BlockIndex& index) {
  if (!layer) {
    return nullptr;
  }

  return layer->getBlockPtr(index).get();
}

void appendMeshCell(const MarchingCubes::SdfPoints& points,
                    const BlockIndex& block_idx,
                    const VoxelIndex& idx,
                    size_t voxels_per_side,
                    MeshBlock& mesh,
                    MarchingCubes::EdgeCache* cache,
                    bool add_normals) {
  const auto new_faces = MarchingCubes::meshCube(points, mesh, idx, cache, add_normals);
  if (!new_faces) {
    return;
  }

  const auto global_idx = globalIndexFromLocalIndices(block_idx, idx, voxels_per_side);
  mesh.face_voxels.insert(mesh.face_voxels.end(), new_faces, global_idx);
}

}  // namespace

const Eigen::Matrix<int, 3, 8> MeshIntegrator::cube_index_offsets_ = [] {
  Eigen::Matrix<int, 3, 8> offsets;
  // clang-format off
  offsets << 0, 1, 1, 0, 0, 1, 1, 0,
             0, 0, 1, 1, 0, 0, 1, 1,
             0, 0, 0, 0, 1, 1, 1, 1;
  // clang-format on
  return offsets;
}();

void declare_config(MeshIntegrator::Config& config) {
  config::base<VerbosityConfig>(config);
  using namespace config;
  name("MeshIntegratorConfig");
  field(config.min_weight, "min_weight");
  field(config.compute_normals, "compute_normals");
  field(config.integrator_threads, "integrator_threads");
  check(config.min_weight, GT, 0.0f, "min_weight");
}

MeshIntegrator::MeshIntegrator(const Config& config) : config(resolveConfig(config)) {}

void MeshIntegrator::allocateBlocks(const BlockIndices& blocks,
                                    VolumetricMap& map) const {
  auto& mesh_layer = map.getMeshLayer();
  for (const BlockIndex& block_index : blocks) {
    auto& mesh =
        mesh_layer.allocateBlock(block_index, map.hasSemantics(), map.hasTracking());
    mesh.clear();
  }
}

void MeshIntegrator::showUpdateInfo(const VolumetricMap& map,
                                    const BlockIndices& blocks,
                                    int verbosity) const {
  if (!config.enabled(verbosity)) {
    return;
  }

  const auto& mesh_layer = map.getMeshLayer();
  std::stringstream ss;
  ss << "Updated blocks:";
  for (const auto& idx : blocks) {
    const auto& block = mesh_layer.getBlock(idx);
    ss << "  - " << std::setw(4) << std::setfill(' ') << block.points.size()
       << " vertices @ " << showIndex(idx);
  }

  MLOG(verbosity, "{}", ss.str());
}

void MeshIntegrator::generateMesh(VolumetricMap& map,
                                  bool only_mesh_updated_blocks,
                                  bool clear_updated_flag) const {
  const CubeOffsets cube_offsets =
      cube_index_offsets_.cast<float>() * map.config.voxel_size;
  const auto& tsdf = map.getTsdfLayer();
  const BlockIndices blocks =
      only_mesh_updated_blocks ? tsdf.blockIndicesWithCondition(TsdfBlock::meshUpdated)
                               : tsdf.allocatedBlockIndices();

  allocateBlocks(blocks, map);

  launchThreads(blocks, map, cube_offsets);
  showUpdateInfo(map, blocks, 4);

  for (const auto& block_idx : blocks) {
    map.getMeshLayer().getBlock(block_idx).updated = true;
  }

  if (!clear_updated_flag) {
    return;
  }

  for (const auto& block_idx : blocks) {
    tsdf.getBlock(block_idx).mesh_updated = false;
  }
}

void MeshIntegrator::launchThreads(const BlockIndices& blocks,
                                   VolumetricMap& map,
                                   const CubeOffsets& cube_offsets) const {
  BlockIndexGetter index_getter(blocks);
  std::list<std::thread> threads;
  for (int i = 0; i < *config.integrator_threads; ++i) {
    threads.emplace_back(&MeshIntegrator::processBlocks,
                         this,
                         &map,
                         &index_getter,
                         std::cref(cube_offsets));
  }

  for (std::thread& thread : threads) {
    thread.join();
  }
}

void MeshIntegrator::processBlocks(VolumetricMap* map,
                                   BlockIndexGetter* index_getter,
                                   const CubeOffsets& cube_offsets) const {
  BlockIndex block_index;

  while (index_getter->getNextIndex(block_index)) {
    MarchingCubes::EdgeCache cache(map->config.voxels_per_side);
    MLOG(4, "Extracting interior for block: {}", showIndex(block_index));

    VoxelIndex v_idx;
    const int limit = map->config.voxels_per_side - 1;
    for (v_idx.x() = 0; v_idx.x() < limit; ++v_idx.x()) {
      for (v_idx.y() = 0; v_idx.y() < limit; ++v_idx.y()) {
        for (v_idx.z() = 0; v_idx.z() < limit; ++v_idx.z()) {
          meshBlockInterior(block_index, v_idx, *map, cube_offsets, &cache);
        }
      }
    }

    MLOG(4, "Extracting exterior for block: {}", showIndex(block_index));
    const auto vps = static_cast<int>(map->config.voxels_per_side);

    // Max X plane
    // takes care of edge (x_max, y_max, z), takes care of edge (x_max, y, z_max).
    v_idx.x() = vps - 1;
    for (v_idx.z() = 0; v_idx.z() < vps; v_idx.z()++) {
      for (v_idx.y() = 0; v_idx.y() < vps; v_idx.y()++) {
        meshBlockExterior(block_index, v_idx, *map, cube_offsets, &cache);
      }
    }

    // Max Y plane.
    // takes care of edge (x, y_max, z_max) without corner (x_max, y_max, z_max).
    v_idx.y() = vps - 1;
    for (v_idx.z() = 0; v_idx.z() < vps; v_idx.z()++) {
      for (v_idx.x() = 0; v_idx.x() < vps - 1; v_idx.x()++) {
        meshBlockExterior(block_index, v_idx, *map, cube_offsets, &cache);
      }
    }

    // Max Z plane.
    v_idx.z() = vps - 1;
    for (v_idx.y() = 0; v_idx.y() < vps - 1; v_idx.y()++) {
      for (v_idx.x() = 0; v_idx.x() < vps - 1; v_idx.x()++) {
        meshBlockExterior(block_index, v_idx, *map, cube_offsets, &cache);
      }
    }
  }
}

void MeshIntegrator::meshBlockInterior(const BlockIndex& block_index,
                                       const VoxelIndex& index,
                                       VolumetricMap& map,
                                       const CubeOffsets& cube_offsets,
                                       MarchingCubes::EdgeCache* cache) const {
  MLOG(4, "processing interior voxel: {}", index.transpose());
  auto mesh = map.getMeshLayer().getBlockPtr(block_index);
  auto block = map.getTsdfLayer().getBlockPtr(block_index);
  if (!block || !mesh) {
    HYDRA_LOG(ERROR, "Invalid block index: {}", block_index.transpose());
    return;
  }

  const auto coords = block->getVoxelPosition(index);
  const auto tracking_block = maybeGetBlockPtr(map.getTrackingLayer(), block_index);
  const auto semantics = maybeGetBlockPtr(map.getSemanticLayer(), block_index);

  MarchingCubes::SdfPoints points;
  for (int i = 0; i < 8; ++i) {
    auto& point = points[i];
    VoxelIndex corner_index = index + cube_index_offsets_.col(i);
    const auto& voxel = block->getVoxel(corner_index);
    if (voxel.weight < config.min_weight) {
      return;
    }

    point.weight = voxel.weight;
    point.distance = voxel.distance;
    point.pos = coords + cube_offsets.col(i);
    point.color = voxel.color;
    if (semantics) {
      const auto& semantic_voxel = semantics->getVoxel(corner_index);
      if (!semantic_voxel.empty) {
        point.label = semantic_voxel.semantic_label;
      }
    }

    if (tracking_block) {
      point.tracking_voxel = &tracking_block->getVoxel(corner_index);
    }
  }

  appendMeshCell(points,
                 block_index,
                 index,
                 map.config.voxels_per_side,
                 *mesh,
                 cache,
                 config.compute_normals);
}

BlockIndex MeshIntegrator::getNeighborIndex(const BlockIndex& block_idx,
                                            int voxels_per_side,
                                            VoxelIndex& corner_index) {
  BlockIndex block_offset = BlockIndex::Zero();
  for (unsigned int j = 0u; j < 3u; j++) {
    if (corner_index(j) < 0) {
      block_offset(j) = -1;
      corner_index(j) = corner_index(j) + voxels_per_side;
    } else if (corner_index(j) >= static_cast<BlockIndex::Scalar>(voxels_per_side)) {
      block_offset(j) = 1;
      corner_index(j) = corner_index(j) - voxels_per_side;
    }
  }

  return block_idx + block_offset;
}

void MeshIntegrator::meshBlockExterior(const BlockIndex& block_index,
                                       const VoxelIndex& index,
                                       VolumetricMap& map,
                                       const CubeOffsets& cube_offsets,
                                       MarchingCubes::EdgeCache* cache) const {
  MLOG(4, "processing exterior voxel: {}", index.transpose());
  auto mesh = map.getMeshLayer().getBlockPtr(block_index);
  auto block = map.getTsdfLayer().getBlockPtr(block_index);
  if (!block || !mesh) {
    HYDRA_LOG(ERROR, "Invalid block index: {}", block_index.transpose());
    return;
  }

  const auto coords = block->getVoxelPosition(index);
  const auto tracking_block = maybeGetBlockPtr(map.getTrackingLayer(), block_index);
  const auto semantics = maybeGetBlockPtr(map.getSemanticLayer(), block_index);

  MarchingCubes::SdfPoints points;
  for (int i = 0; i < 8; ++i) {
    auto& point = points[i];
    VoxelIndex c_idx = index + cube_index_offsets_.col(i);

    const TsdfVoxel* voxel;
    const SemanticVoxel* semantic_voxel = nullptr;
    if (block->isValidVoxelIndex(c_idx)) {
      voxel = &block->getVoxel(c_idx);
      if (tracking_block) {
        point.tracking_voxel = &tracking_block->getVoxel(c_idx);
      }
      if (semantics) {
        semantic_voxel = &semantics->getVoxel(c_idx);
      }
    } else {
      // we have to access a different block
      const auto n_idx =
          getNeighborIndex(block_index, map.config.voxels_per_side, c_idx);
      const auto n_block = map.getTsdfLayer().getBlockPtr(n_idx);
      if (!n_block) {
        return;
      }

      HYDRA_CHECK(n_block->isValidVoxelIndex(c_idx));
      voxel = &n_block->getVoxel(c_idx);
      if (semantics) {
        const auto& s_block = map.getSemanticLayer()->getBlock(n_idx);
        semantic_voxel = &s_block.getVoxel(c_idx);
      }

      if (tracking_block) {
        const auto& t_block = map.getTrackingLayer()->getBlock(n_idx);
        point.tracking_voxel = &t_block.getVoxel(c_idx);
      }
    }

    if (voxel->weight < config.min_weight) {
      return;
    }
    point.distance = voxel->distance;
    point.weight = voxel->weight;
    point.pos = coords + cube_offsets.col(i);
    point.color = voxel->color;
    if (semantic_voxel && !semantic_voxel->empty) {
      point.label = semantic_voxel->semantic_label;
    }
  }

  appendMeshCell(points,
                 block_index,
                 index,
                 map.config.voxels_per_side,
                 *mesh,
                 cache,
                 config.compute_normals);
}

}  // namespace hydra
