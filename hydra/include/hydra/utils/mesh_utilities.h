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
#include <spark_dsg/bounding_box.h>
#include <spark_dsg/node_attributes.h>

#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <set>
#include <unordered_set>
#include <vector>

#include "hydra/reconstruction/voxel_types.h"

namespace hydra {

using BoxType = spark_dsg::BoundingBox::Type;
using ComponentIndices = std::vector<std::vector<size_t>>;

// Exact position and label identify repeated mesh vertices.
struct MeshVertexKey {
  float x;
  float y;
  float z;
  uint32_t label;

  bool operator==(const MeshVertexKey& other) const;
};

struct MeshVertexKeyHash {
  size_t operator()(const MeshVertexKey& key) const;
};

using MeshVertexSet = std::unordered_set<MeshVertexKey, MeshVertexKeyHash>;

using BlockLabelIndices = std::map<uint32_t, std::vector<size_t>>;

MeshVertexKey meshVertexKey(const MeshBlock& block, size_t index);

// Select finite, labeled vertices, counting duplicates once. A shared seen set
// also removes duplicates when selecting vertices from several blocks.
BlockLabelIndices selectMeshVertices(const MeshBlock& block,
                                     const std::set<uint32_t>& labels,
                                     MeshVertexSet& seen);

bool updateNodeCentroid(const spark_dsg::Mesh& mesh,
                        const std::vector<size_t>& indices,
                        spark_dsg::NodeAttributes& attrs);

bool updateObjectGeometry(const spark_dsg::Mesh& mesh,
                          spark_dsg::ObjectNodeAttributes& attrs,
                          const std::vector<size_t>* indices = nullptr,
                          std::optional<BoxType> type = std::nullopt);

MeshLayer::Ptr getActiveMesh(const MeshLayer& mesh_layer,
                             const BlockIndices& archived_blocks);

spark_dsg::BoundingBox fitBoxToFilteredMesh(const spark_dsg::Mesh& mesh,
                                            BoxType type = BoxType::AABB,
                                            int inlier_min_neighbors = 5,
                                            double inlier_search_radius = 0.1);

ComponentIndices getConnectedComponents(const std::vector<Eigen::Vector3f>& points,
                                        float connection_radius);

}  // namespace hydra
