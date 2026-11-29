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
#include "hydra_visualizer/layer_info.h"

#include <config_utilities/config.h>
#include <config_utilities/dynamic_config.h>
#include <config_utilities/parsing/yaml.h>
#include <config_utilities/types/enum.h>
#include <spark_dsg/node_attributes.h>

#include <utility>

namespace hydra::visualizer {

using namespace spark_dsg;

namespace {

inline Color getNodeColor(const SceneGraphNode& node) {
  auto attrs = node.tryAttributes<SemanticNodeAttributes>();
  return attrs ? attrs->color : Color{};
}

}  // namespace

void declare_config(LayerConfig::Nodes& config) {
  using namespace config;
  name("LayerConfig::Nodes");
  field(config.draw, "draw");
  field(config.scale, "scale");
  config.color.setOptional();
  field(config.color, "color");
  field(config.alpha, "alpha");
  field(config.use_sphere, "use_sphere");

  check(config.scale, GT, 0.0, "scale");
  checkInRange(config.alpha, 0.0, 1.0, "alpha");
}

void declare_config(LayerConfig::Edges& config) {
  using namespace config;
  name("LayerConfig::Edges");
  field(config.draw, "draw");
  field(config.scale, "scale");
  field(config.alpha, "alpha");
  config.color.setOptional();
  field(config.color, "color");
  field(config.insertion_skip, "insertion_skip");

  check(config.scale, GT, 0.0, "scale");
  checkInRange(config.alpha, 0.0, 1.0, "alpha");
}

void declare_config(LayerConfig::Text& config) {
  using namespace config;
  name("LayerConfig::Text");
  field(config.draw, "draw");
  field(config.draw_layer, "draw_layer");
  field(config.collapse, "collapse");
  config.adapter.setOptional();
  field(config.adapter, "adapter");
  field(config.height, "height");
  field(config.scale, "scale");
  field(config.add_jitter, "add_jitter");
  field(config.jitter_scale, "jitter_scale");
  enum_field(config.color, "color");

  check(config.scale, GT, 0.0, "scale");
  check(config.jitter_scale, GE, 0.0, "jitter_scale");
}

void declare_config(LayerConfig::BoundingBoxes& config) {
  using namespace config;
  name("LayerConfig::BoundingBoxes");
  field(config.draw, "draw");
  field(config.collapse, "collapse");
  field(config.scale, "scale");
  field(config.edge_scale, "edge_scale");
  field(config.alpha, "alpha");
  field(config.edge_break_ratio, "edge_break_ratio");

  check(config.scale, GT, 0.0, "scale");
  check(config.edge_scale, GT, 0.0, "edge_scale");
  checkInRange(config.alpha, 0.0, 1.0, "alpha");
  checkInRange(config.edge_break_ratio, 0.0, 1.0, "edge_break_ratio");
}

void declare_config(LayerConfig& config) {
  using namespace config;
  name("LayerConfig");
  field(config.visualize, "visualize");
  field(config.z_offset_scale, "z_offset_scale");
  config.node_filter.setOptional();
  field(config.node_filter, "node_filter");

  // subconfigs
  field(config.nodes, "nodes");
  field(config.edges, "edges");
  field(config.text, "text");
  field(config.bounding_boxes, "bounding_boxes");
}

bool DrawingContext::valid(const Node& node) const {
  if (!filter) {
    return true;
  }

  return filter(node);
}

LayerInfo::LayerInfo(const std::string& ns, const LayerConfig& config)
    : config_(std::make_unique<config::DynamicConfig<LayerConfig>>(
          ns, config, [this]() { onConfigChange(); })) {
  onConfigChange();
}

LayerInfo::~LayerInfo() = default;

LayerInfo::LayerInfo(LayerInfo&& other) { *this = std::move(other); }

LayerInfo& LayerInfo::operator=(LayerInfo&& other) {
  if (this == &other) {
    return *this;
  }

  has_change_ = std::exchange(other.has_change_, false);
  config_ = std::move(other.config_);
  node_filter_ = std::move(other.node_filter_);
  text_adapter_ = std::move(other.text_adapter_);
  node_color_adapter_ = std::move(other.node_color_adapter_);
  edge_color_adapter_ = std::move(other.edge_color_adapter_);
  if (config_) {
    config_->setCallback([this]() { onConfigChange(); });
  }

  return *this;
}

bool LayerInfo::hasChange() const { return has_change_; }

void LayerInfo::clearChangeFlag() { has_change_ = false; }

YAML::Node LayerInfo::dumpConfig() const {
  if (!config_) {
    return {};
  }

  return config::toYaml(config_->get());
}

void LayerInfo::onConfigChange() {
  const auto config = config_->get();

  // TODO(nathan) make it so config changes don't override adapters

  has_change_ = true;
  node_filter_ = config.node_filter.create();
  text_adapter_ = config.text.adapter.create();
  node_color_adapter_ = config.nodes.color.create();
  edge_color_adapter_ = config.edges.color.create();
}

DrawingContext::Ptr LayerInfo::context(const SceneGraph& graph,
                                       LayerKey layer,
                                       double offset_size,
                                       bool collapse) const {
  if (!config_) {
    return nullptr;
  }

  const auto config = config_->get();
  if (!config.visualize) {
    return nullptr;
  }

  if (node_color_adapter_) {
    node_color_adapter_->setGraph(graph, layer);
  }

  if (edge_color_adapter_) {
    edge_color_adapter_->setGraph(graph, layer);
  }

  auto context = std::make_shared<DrawingContext>();
  context->z_offset = collapse ? 0.0 : offset_size * config.z_offset_scale;
  context->nodes = config.nodes;
  context->edges = config.edges;
  context->text_color = colorFromName(config.text.color);
  context->text = config.text;
  context->bounding_boxes = config.bounding_boxes;

  if (node_filter_) {
    context->filter = [this, &graph](const SceneGraphNode& node) {
      return node_filter_->valid(graph, node);
    };
  }

  context->node_text = [this, &graph](const SceneGraphNode& node) {
    return text_adapter_ ? text_adapter_->getText(graph, node) : "";
  };

  context->node_color = [this, &graph](const SceneGraphNode& node) {
    if (!node_color_adapter_) {
      return getNodeColor(node);
    }

    return node_color_adapter_->getColor(graph, node);
  };

  context->edge_color = [this, context, &graph](const SceneGraphEdge& edge) {
    if (!edge_color_adapter_) {
      return std::make_pair(context->node_color(graph.getNode(edge.source)),
                            context->node_color(graph.getNode(edge.target)));
    }

    return edge_color_adapter_->getColor(graph, edge);
  };

  return context;
}

}  // namespace hydra::visualizer
