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
#include "hydra/utils/mesh_utilities.h"

#include <pcl/point_types.h>
#include <spark_dsg/node_attributes.h>

#include <boost/container_hash/hash.hpp>
#define PCL_NO_PRECOMPILE
#include <pcl/filters/radius_outlier_removal.h>
#undef PCL_NO_PRECOMPILE
#include <spark_dsg/bounding_box_extraction.h>

#include <deque>

#include "hydra/utils/nearest_neighbor_utilities.h"

namespace hydra {

using spark_dsg::BoundingBox;
using spark_dsg::Mesh;
using spark_dsg::NodeAttributes;
using spark_dsg::ObjectNodeAttributes;

bool MeshVertexKey::operator==(const MeshVertexKey& other) const {
  return x == other.x && y == other.y && z == other.z && label == other.label;
}

size_t MeshVertexKeyHash::operator()(const MeshVertexKey& key) const {
  size_t hash = 0;
  boost::hash_combine(hash, key.x);
  boost::hash_combine(hash, key.y);
  boost::hash_combine(hash, key.z);
  boost::hash_combine(hash, key.label);
  return hash;
}

MeshVertexKey meshVertexKey(const MeshBlock& block, size_t index) {
  const auto& pos = block.pos(index);
  return {pos.x(), pos.y(), pos.z(), block.label(index)};
}

BlockLabelIndices selectMeshVertices(const MeshBlock& block,
                                     const std::set<uint32_t>& labels,
                                     MeshVertexSet& seen) {
  BlockLabelIndices result;
  if (!block.has_labels) {
    return result;
  }

  for (size_t i = 0; i < block.numVertices(); ++i) {
    const auto label = block.label(i);
    if (!labels.count(label) || !block.pos(i).allFinite()) {
      continue;
    }

    if (seen.insert(meshVertexKey(block, i)).second) {
      result[label].push_back(i);
    }
  }

  return result;
}

bool updateNodeCentroid(const spark_dsg::Mesh& mesh,
                        const std::vector<size_t>& indices,
                        NodeAttributes& attrs) {
  size_t num_valid = 0;
  Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
  for (const auto idx : indices) {
    const auto pos = mesh.pos(idx).cast<double>();
    if (!pos.array().isFinite().all()) {
      continue;
    }

    centroid += pos;
    ++num_valid;
  }

  if (!num_valid) {
    return false;
  }

  attrs.position = centroid / num_valid;
  return true;
}

bool updateObjectGeometry(const spark_dsg::Mesh& mesh,
                          ObjectNodeAttributes& attrs,
                          const std::vector<size_t>* indices,
                          std::optional<BoundingBox::Type> type) {
  std::vector<size_t> mesh_connections;
  if (!indices) {
    mesh_connections.assign(attrs.mesh_connections.begin(),
                            attrs.mesh_connections.end());
  }

  const BoundingBox::MeshAdaptor adaptor(mesh, indices ? indices : &mesh_connections);
  attrs.bounding_box = BoundingBox(adaptor, type.value_or(attrs.bounding_box.type));
  if (indices) {
    return updateNodeCentroid(mesh, *indices, attrs);
  } else {
    return updateNodeCentroid(mesh, mesh_connections, attrs);
  }
}

MeshLayer::Ptr getActiveMesh(const MeshLayer& mesh_layer,
                             const BlockIndices& archived_blocks) {
  auto active_mesh = std::make_shared<MeshLayer>(mesh_layer.blockSize());
  const BlockIndexSet archived_set(archived_blocks.begin(), archived_blocks.end());
  for (const auto& block : mesh_layer.updatedBlockIndices()) {
    if (archived_set.count(block)) {
      continue;
    }

    active_mesh->allocateBlock(block) = mesh_layer.getBlock(block);
  }

  return active_mesh;
}

BoundingBox fitBoxToFilteredMesh(const Mesh& mesh,
                                 BoundingBox::Type type,
                                 int inlier_min_neighbors,
                                 double inlier_search_radius) {
  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>());
  for (const auto& vertex : mesh.points) {
    auto& p = cloud->emplace_back();
    p.x = vertex[0];
    p.y = vertex[1];
    p.z = vertex[2];
  }

  pcl::RadiusOutlierRemoval<pcl::PointXYZ> filter;
  filter.setMinNeighborsInRadius(inlier_min_neighbors);
  filter.setRadiusSearch(inlier_search_radius);
  filter.setInputCloud(cloud);

  pcl::Indices valid_list;
  filter.filter(valid_list);

  std::vector<size_t> mesh_connections(valid_list.begin(), valid_list.end());
  if (mesh_connections.empty()) {
    return {};
  }

  const BoundingBox::MeshAdaptor adaptor(mesh, &mesh_connections);
  return BoundingBox(adaptor, type);
}

// TODO(nathan) make this work with adapter pointers
ComponentIndices getConnectedComponents(const std::vector<Eigen::Vector3f>& points,
                                        float radius_m) {
  std::vector<std::vector<size_t>> clusters;
  PointNeighborSearch search(points);
  std::vector<bool> seen(points.size(), false);
  for (size_t seed = 0; seed < points.size(); ++seed) {
    if (seen[seed]) {
      continue;
    }

    seen[seed] = true;
    std::deque<size_t> frontier{seed};
    auto& cluster = clusters.emplace_back();
    while (!frontier.empty()) {
      const size_t i = frontier.front();
      frontier.pop_front();

      const auto& pos = points[i];
      cluster.push_back(i);
      const auto neighbors = search.pointsInRadius(pos, radius_m);
      for (const auto idx : neighbors) {
        if (seen[idx]) {
          continue;
        }

        frontier.push_back(idx);
        seen[idx] = true;
      }
    }
  }

  return clusters;
}

}  // namespace hydra
