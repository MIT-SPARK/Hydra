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
#include "hydra/backend/updates/update_surface_places_functor.h"

#include <config_utilities/config.h>
#include <config_utilities/validation.h>
#include <spark_dsg/scene_graph.h>

#include <cmath>
#include <limits>

#include "hydra/places/2d_places/ellipsoid_math.h"
#include "hydra/places/2d_places/place_geometry.h"

namespace hydra {
namespace {

const auto registration = config::RegistrationWithConfig<UpdateFunctor,
                                                         Update2dPlacesFunctor,
                                                         Update2dPlacesFunctor::Config>(
    "Update2dPlacesFunctor");

using spark_dsg::NodeId;
using spark_dsg::Place2dNodeAttributes;
using spark_dsg::SceneGraph;

bool fitMergedGeometry(const SceneGraph& graph,
                       const std::vector<NodeId>& nodes,
                       const Update2dPlacesFunctor::Config& config,
                       Place2dNodeAttributes& attrs) {
  if (nodes.empty()) {
    return false;
  }

  const auto& target = graph.getNode(nodes.front());
  const auto first = target.tryAttributes<Place2dNodeAttributes>();
  if (!first) {
    return false;
  }

  auto limit = first->max_extent.value_or(config.pure_final_place_size);
  Eigen::Vector3d sum = Eigen::Vector3d::Zero();
  size_t count = 0;
  std::vector<Eigen::Vector3d> boundary;
  for (const auto id : nodes) {
    const auto source = graph.getNode(id).tryAttributes<Place2dNodeAttributes>();
    if (!source || source->semantic_label != first->semantic_label) {
      return false;
    }

    const auto weight = source->num_support_points.value_or(1);
    const auto bound = source->max_extent.value_or(config.pure_final_place_size);
    if (!std::isfinite(bound) || bound <= 0 || !source->position.allFinite() ||
        !weight || weight > std::numeric_limits<size_t>::max() - count) {
      return false;
    }

    sum += static_cast<double>(weight) * source->position;
    count += weight;
    limit = std::min(limit, bound);
    boundary.insert(boundary.end(), source->boundary.begin(), source->boundary.end());
  }

  attrs.position = sum / count;
  if (!attrs.position.allFinite() ||
      !fitSurfacePlaceBoundary(
          boundary, config.connection_ellipse_scale_factor, attrs) ||
      surfacePlaceSize(attrs.boundary) > static_cast<float>(limit)) {
    return false;
  }

  attrs.num_support_points = count;
  attrs.max_extent = limit;
  return true;
}

}  // namespace

void declare_config(Update2dPlacesFunctor::Config& config) {
  using namespace config;
  name("Update2dPlacesFunctor::Config");
  base<VerbosityConfig>(config);
  field(config.layer, "layer");
  field(config.merge_max_delta_z, "merge_max_delta_z");
  field(config.connection_overlap_threshold, "connection_overlap_threshold");
  field(config.connection_max_delta_z, "connection_max_delta_z");
  field(config.connection_ellipse_scale_factor, "connection_ellipse_scale_factor");
  field(config.pure_final_place_size, "pure_final_place_size", "m");
  field(config.merge_proposer, "merge_proposer");
  check(config.pure_final_place_size, GT, 0.0, "pure_final_place_size");
  check(config.connection_ellipse_scale_factor,
        GT,
        0.0,
        "connection_ellipse_scale_factor");
}

Update2dPlacesFunctor::Update2dPlacesFunctor(const Config& config)
    : config(config::checkValid(config)), merge_proposer(config.merge_proposer) {}

void Update2dPlacesFunctor::call(const SceneGraph& unmerged,
                                 SharedDsgInfo&,
                                 const InfoPtr& info) const {
  const auto layer = unmerged.findLayer(config.layer);
  if (!layer) {
    return;
  }

  active_tracker.update(*layer, info->new_nodes);
}

void Update2dPlacesFunctor::cleanup(const InfoPtr&, SharedDsgInfo& merged) const {
  std::lock_guard<std::mutex> lock(merged.mutex);
  auto& graph = *merged.graph;
  const auto layer = graph.findLayer(config.layer);
  if (!layer) {
    return;
  }

  std::vector<spark_dsg::EdgeKey> removed;
  for (const auto& edge : layer->edges()) {
    const auto from = graph.getNode(edge.source).tryAttributes<Place2dNodeAttributes>();
    const auto to = graph.getNode(edge.target).tryAttributes<Place2dNodeAttributes>();
    if (!from || !to) {
      continue;
    }

    spark_dsg::EdgeAttributes attrs;
    if (!shouldAddPlaceConnection(*from,
                                  *to,
                                  config.connection_overlap_threshold,
                                  config.connection_max_delta_z,
                                  attrs)) {
      if (surfacePlaceBoundariesIntersect(*from, *to, config.connection_max_delta_z)) {
        continue;
      }

      removed.emplace_back(edge.source, edge.target);
      continue;
    }

    edge.info->weighted = true;
    edge.info->weight = attrs.weight;
  }

  for (const auto& edge : removed) {
    graph.removeEdge(edge.k1, edge.k2);
  }
}

bool Update2dPlacesFunctor::canMerge(const Graph& unmerged,
                                     const MergeIds& nodes) const {
  Place2dNodeAttributes attrs;
  return fitMergedGeometry(unmerged, nodes, config, attrs);
}

MergeList Update2dPlacesFunctor::findMerges(const SceneGraph& graph,
                                            const InfoPtr& info) const {
  const auto layer = graph.findLayer(config.layer);
  if (!layer) {
    return {};
  }

  const auto view = info->full_update ? spark_dsg::LayerView(*layer)
                                      : active_tracker.view(*layer, true);
  MergeList result;
  merge_proposer.findMerges(
      *layer,
      view,
      [this](const auto& lhs, const auto& rhs) {
        const auto from = lhs.template tryAttributes<Place2dNodeAttributes>();
        const auto to = rhs.template tryAttributes<Place2dNodeAttributes>();
        return from && to && shouldMerge(*from, *to);
      },
      result);
  return result;
}

bool Update2dPlacesFunctor::shouldMerge(const Place2dNodeAttributes& from,
                                        const Place2dNodeAttributes& to) const {
  if (to.is_active || from.semantic_label != to.semantic_label ||
      std::abs(from.position.z() - to.position.z()) > config.merge_max_delta_z) {
    return false;
  }

  const auto overlap =
      ellipse::getEllipsoidTransverseOverlapDistance(from.ellipse_matrix_compress,
                                                     from.ellipse_centroid.head(2),
                                                     to.ellipse_matrix_compress,
                                                     to.ellipse_centroid.head(2));
  if (!(overlap > 0)) {
    return false;
  }

  auto boundary = from.boundary;
  boundary.insert(boundary.end(), to.boundary.begin(), to.boundary.end());
  const auto limit = std::min(from.max_extent.value_or(config.pure_final_place_size),
                              to.max_extent.value_or(config.pure_final_place_size));
  return surfacePlaceSize(boundary) <= static_cast<float>(limit);
}

spark_dsg::NodeAttributes::Ptr Update2dPlacesFunctor::mergeAttributes(
    const SceneGraph& graph, const std::vector<NodeId>& nodes) const {
  if (nodes.empty()) {
    return nullptr;
  }

  // Preserve the target activity state when merging active sources.
  auto result = graph.getNode(nodes.front()).attributes().clone();
  auto& attrs = dynamic_cast<Place2dNodeAttributes&>(*result);
  if (!fitMergedGeometry(graph, nodes, config, attrs)) {
    return nullptr;
  }

  for (size_t i = 1; i < nodes.size(); ++i) {
    const auto& points =
        graph.getNode(nodes[i]).attributes<Place2dNodeAttributes>().points;
    attrs.points.insert(attrs.points.end(), points.begin(), points.end());
  }

  return result;
}

}  // namespace hydra
