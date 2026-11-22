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
#include "hydra/backend/merge_tracker.h"

#include <spark_dsg/node_symbol.h>
#include <spark_dsg/scene_graph.h>

#include <sstream>

#include "hydra/utils/logging.h"

using namespace spark_dsg;

namespace hydra {

namespace {

// Checks that a merge parent is in both graphs before rebuilding its attributes.
//
// Merge parents are archived nodes, and the frontend does not delete archived nodes,
// so a parent is not expected to go missing. A parent that is removed anyway (e.g., by
// an update functor that removes nodes from the graphs) can't be used to rebuild the
// merged attributes, so its merge set is dropped instead of CHECK-failing (the merges
// themselves stay recorded in SharedDsgInfo::merges). A parent missing from only one
// of the graphs is logged as a warning, since the two graphs disagree.
bool hasParent(const SceneGraph& unmerged, const SceneGraph& merged, NodeId parent) {
  const bool in_unmerged = unmerged.hasNode(parent);
  const bool in_merged = merged.hasNode(parent);
  if (in_unmerged && in_merged) {
    return true;
  }

  if (in_unmerged != in_merged) {
    HYDRA_LOG(WARNING,
              "Dropping merge set for parent {}: missing from the {} graph only "
              "(inconsistent graphs)",
              NodeSymbol(parent).str(),
              (in_unmerged ? "merged" : "unmerged"));
  } else {
    HYDRA_VLOG(1, "Dropping merge set for deleted parent {}", NodeSymbol(parent).str());
  }

  return false;
}

}  // namespace

size_t MergeTracker::applyMerges(const SceneGraph& unmerged,
                                 const MergeList& proposals,
                                 SharedDsgInfo& dsg,
                                 const MergeFunc& merge_attrs,
                                 const CanMergeFunc& can_merge) {
  auto& prior_merges = dsg.merges;

  size_t num_applied = 0;
  auto& graph = *dsg.graph;
  std::set<NodeId> to_update;
  for (const auto& orig_merge : proposals) {
    const auto merge = orig_merge.remap(prior_merges);
    if (merge.from == merge.to) {
      HYDRA_VLOG(4, "Found present merge: {} (remapped: {})", orig_merge, merge);
      to_update.insert(merge.to);
      continue;
    }

    if (can_merge && graph.hasNode(merge.from) && graph.hasNode(merge.to)) {
      std::set<NodeId> sources{merge.from, merge.to};
      for (const auto parent : {merge.from, merge.to}) {
        const auto found = merge_sets_.find(parent);
        if (found != merge_sets_.end()) {
          sources.insert(found->second.begin(), found->second.end());
        }
      }

      std::vector<NodeId> nodes{merge.to};
      for (const auto source : sources) {
        if (source != merge.to && unmerged.hasNode(source)) {
          nodes.push_back(source);
        }
      }

      if (!unmerged.hasNode(merge.to) || !can_merge(unmerged, nodes)) {
        continue;
      }
    }

    if (!graph.mergeNodes(merge.from, merge.to)) {
      HYDRA_LOG(WARNING,
                "Failed to apply merge: {} (original: {}, from: {}, to: {})",
                merge,
                orig_merge,
                graph.hasNode(merge.from),
                graph.hasNode(merge.to));
      continue;
    }

    HYDRA_VLOG(3, "Applied merge: {} (original: {})", merge, orig_merge);

    ++num_applied;
    to_update.insert(merge.to);
    updateParents(prior_merges, merge);
  }

  if (!merge_attrs) {
    return num_applied;
  }

  for (const auto& node : to_update) {
    auto iter = merge_sets_.find(node);
    if (iter == merge_sets_.end()) {
      continue;
    }

    if (!hasParent(unmerged, graph, node)) {
      merge_sets_.erase(iter);
      continue;
    }

    auto child_iter = iter->second.begin();
    while (child_iter != iter->second.end()) {
      if (!unmerged.hasNode(*child_iter)) {
        child_iter = iter->second.erase(child_iter);
      } else {
        ++child_iter;
      }
    }

    std::vector<NodeId> nodes{node};
    nodes.insert(nodes.end(), iter->second.begin(), iter->second.end());
    auto attrs = merge_attrs(unmerged, nodes);
    if (attrs) {
      graph.setNodeAttributes(node, std::move(attrs));
    }
  }

  return num_applied;
}

void MergeTracker::validateMerges(const SceneGraph& unmerged,
                                  SharedDsgInfo& dsg,
                                  const CanMergeFunc& can_merge) {
  if (!can_merge) {
    return;
  }

  auto& graph = *dsg.graph;
  auto iter = merge_sets_.begin();
  while (iter != merge_sets_.end()) {
    const auto parent = iter->first;
    std::vector<NodeId> sources;
    for (const auto id : iter->second) {
      if (unmerged.hasNode(id)) {
        sources.push_back(id);
      }
    }

    if (!unmerged.hasNode(parent)) {
      ++iter;
      continue;
    }

    sources.insert(sources.begin(), parent);
    if (can_merge(unmerged, sources)) {
      ++iter;
      continue;
    }

    for (const auto child : iter->second) {
      dsg.merges.erase(child);
    }

    for (const auto id : sources) {
      const auto existing = graph.findNode(id);
      if (existing) {
        const auto connections = existing->connections();
        for (const auto other : connections) {
          graph.removeEdge(id, other);
        }
      }

      const auto& source = unmerged.getNode(id);
      graph.addOrUpdateNode(
          source.layer.layer, id, source.attributes().clone(), source.layer.partition);
    }

    for (const auto id : sources) {
      const auto& source = unmerged.getNode(id);
      for (const auto other : source.connections()) {
        const auto mapped = Merge{id, other}.remap(dsg.merges).to;
        if (mapped != id && graph.hasNode(mapped)) {
          graph.addOrUpdateEdge(id, mapped, unmerged.getEdge(id, other).info->clone());
        }
      }
    }

    iter = merge_sets_.erase(iter);
  }
}

void MergeTracker::updateAllMergeAttributes(const SceneGraph& unmerged,
                                            SceneGraph& merged,
                                            const MergeFunc& merge_attrs) {
  auto iter = merge_sets_.begin();
  while (iter != merge_sets_.end()) {
    const auto parent = iter->first;
    if (!hasParent(unmerged, merged, parent)) {
      iter = merge_sets_.erase(iter);
      continue;
    }

    auto& children = iter->second;
    auto child_iter = children.begin();
    while (child_iter != children.end()) {
      if (!unmerged.hasNode(*child_iter)) {
        child_iter = children.erase(child_iter);
      } else {
        ++child_iter;
      }
    }

    std::vector<NodeId> nodes{parent};
    nodes.insert(nodes.end(), children.begin(), children.end());
    auto attrs = merge_attrs(unmerged, nodes);
    if (attrs) {
      merged.setNodeAttributes(parent, std::move(attrs));
    }

    ++iter;
  }
}

std::string MergeTracker::print() const {
  std::stringstream ss;
  for (const auto& [parent, children] : merge_sets_) {
    ss << " - " << NodeSymbol(parent).str() << ": [";
    auto iter = children.begin();
    while (iter != children.end()) {
      ss << NodeSymbol(*iter).str();
      ++iter;
      if (iter != children.end()) {
        ss << ", ";
      }
    }

    ss << "]\n";
  }

  return ss.str();
}

void MergeTracker::clear() { merge_sets_.clear(); }

void MergeTracker::erase_nodes(std::vector<NodeId> nodes_to_erase) {
  for (auto n : nodes_to_erase) {
    merge_sets_.erase(n);
  }
}

void MergeTracker::updateParents(std::map<NodeId, NodeId>& prior_merges,
                                 const Merge& merge) {
  // look up (and maybe initialize new parent)
  auto to_iter = merge_sets_.find(merge.to);
  if (to_iter == merge_sets_.end()) {
    to_iter = merge_sets_.emplace(merge.to, std::set<NodeId>()).first;
  }

  // record merge parent
  to_iter->second.insert(merge.from);
  prior_merges[merge.from] = merge.to;

  // find prior merges
  auto from_iter = merge_sets_.find(merge.from);
  if (from_iter == merge_sets_.end()) {
    return;  // no previous merges
  }

  // rewire old merges
  for (const auto& child : from_iter->second) {
    prior_merges[child] = merge.to;
    to_iter->second.insert(child);
  }

  merge_sets_.erase(from_iter);
}

void GroupedMergeTracker::initializeTracker(std::string name) {
  group_to_tracker_.insert({name, MergeTracker()});
}

void GroupedMergeTracker::clear() {
  for (auto& [name, tracker] : group_to_tracker_) {
    tracker.clear();
  }
}

void GroupedMergeTracker::erase_nodes(std::vector<NodeId> nodes) {
  for (auto& [name, tracker] : group_to_tracker_) {
    tracker.erase_nodes(nodes);
  }
}

std::string GroupedMergeTracker::print() const {
  std::stringstream ss;
  for (auto& [name, tracker] : group_to_tracker_) {
    ss << "Group '" << name << "' merges:\n" << tracker.print();
  }

  return ss.str();
}

MergeTracker& GroupedMergeTracker::getMergeGroup(std::string name) {
  return group_to_tracker_.at(name);
}

}  // namespace hydra
