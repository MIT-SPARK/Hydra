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

#include "hydra/reconstruction/index_getter.h"
#include "hydra/reconstruction/marching_cubes.h"
#include "hydra/reconstruction/voxel_types.h"
#include "hydra/utils/verbosity_config.h"

namespace hydra {

class VolumetricMap;

class MeshIntegrator {
 public:
  using BlockIndexGetter = IndexGetter<BlockIndex>;
  using CubeOffsets = Eigen::Matrix<float, 3, 8>;

  struct Config : VerbosityConfig {
    Config() : VerbosityConfig("mesh_integrator") {}

    float min_weight = 1.0e-4f;
    //! Inherit the run thread count when unset; non-positive counts use all threads
    std::optional<int> integrator_threads;
    //! Request normals; currently unsupported by spark_dsg::Mesh.
    bool compute_normals = true;
  } const config;

  explicit MeshIntegrator(const Config& config);

  virtual ~MeshIntegrator() = default;

  //! Thread-safe: one integrator can mesh multiple maps concurrently.
  virtual void generateMesh(VolumetricMap& map,
                            bool only_mesh_updated_blocks,
                            bool clear_updated_flag) const;

  void allocateBlocks(const BlockIndices& blocks, VolumetricMap& map) const;

  void showUpdateInfo(const VolumetricMap& map,
                      const BlockIndices& blocks,
                      int verbosity) const;

  void launchThreads(const BlockIndices& blocks,
                     VolumetricMap& map,
                     const CubeOffsets& cube_offsets) const;

  void processBlocks(VolumetricMap* map,
                     BlockIndexGetter* index_getter,
                     const CubeOffsets& cube_offsets) const;

  virtual void meshBlockInterior(const BlockIndex& block_index,
                                 const VoxelIndex& voxel_index,
                                 VolumetricMap& map,
                                 const CubeOffsets& cube_offsets,
                                 MarchingCubes::EdgeCache* cache = nullptr) const;

  virtual void meshBlockExterior(const BlockIndex& block_index,
                                 const VoxelIndex& voxel_index,
                                 VolumetricMap& map,
                                 const CubeOffsets& cube_offsets,
                                 MarchingCubes::EdgeCache* cache = nullptr) const;

  static BlockIndex getNeighborIndex(const BlockIndex& block_idx,
                                     int voxels_per_side,
                                     VoxelIndex& corner_index);

 protected:
  const static Eigen::Matrix<int, 3, 8> cube_index_offsets_;
};

void declare_config(MeshIntegrator::Config& config);

// TODO(nathan) drop shim typedef when khronos is updated
using MeshIntegratorConfig = MeshIntegrator::Config;

}  // namespace hydra
