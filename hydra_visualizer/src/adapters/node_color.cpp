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
#include "hydra_visualizer/adapters/node_color.h"

#include <config_utilities/config.h>
#include <config_utilities/factory.h>
#include <config_utilities/validation.h>
#include <spark_dsg/node_attributes.h>
#include <spark_dsg/node_symbol.h>

#include "hydra_visualizer/color/color_parsing.h"

namespace hydra {
namespace {

#define REGISTER_COLOR_ADAPTER(adapter)                                           \
  static const auto adapter##registration =                                       \
      config::RegistrationWithConfig<NodeColorAdapter, adapter, adapter::Config>( \
          #adapter)

REGISTER_COLOR_ADAPTER(AttributeColorAdapter);
REGISTER_COLOR_ADAPTER(UniformColorAdapter);
REGISTER_COLOR_ADAPTER(LabelColorAdapter);
REGISTER_COLOR_ADAPTER(IdColorAdapter);
REGISTER_COLOR_ADAPTER(ParentColorAdapter);
REGISTER_COLOR_ADAPTER(StatusColorAdapter);
REGISTER_COLOR_ADAPTER(FrontierColorAdapter);
REGISTER_COLOR_ADAPTER(PartitionColorAdapter);
REGISTER_COLOR_ADAPTER(ValueColorAdapter);
REGISTER_COLOR_ADAPTER(LabelDistributionAdapter);

static const auto is_active_reg =
    config::Registration<StatusFunctor, IsActiveFunctor>("is_active");

static const auto has_active_mesh_reg =
    config::Registration<StatusFunctor, HasActiveMeshFunctor>("has_active_mesh");

static const auto has_feature_reg =
    config::Registration<StatusFunctor, HasFeatureFunctor>("has_feature");

static const auto place_distance_reg =
    config::Registration<ValueFunctor, DistanceFunctor>("place_distance");

static const auto last_updated_reg =
    config::Registration<ValueFunctor, LastUpdatedFunctor>("last_updated");

static const auto vmf_reg =
    config::Registration<ValueFunctor, VmfKappaFunctor>("vmf_kappa");

#undef REGISTER_COLOR_ADAPTER

}  // namespace

using namespace spark_dsg;

void declare_config(AttributeColorAdapter::Config& config) {
  using namespace config;
  name("AttributeColorAdapter::Config");
  field(config.default_color, "default_color");
}

AttributeColorAdapter::AttributeColorAdapter(const Config& config) : config(config) {}

Color AttributeColorAdapter::getColor(const SceneGraph&,
                                      const SceneGraphNode& node) const {
  try {
    return node.attributes<SemanticNodeAttributes>().color;
  } catch (const std::bad_cast&) {
    return config.default_color;
  }
}

void declare_config(UniformColorAdapter::Config& config) {
  using namespace config;
  name("UniformColorAdapter::Config");
  field(config.color, "color");
}

UniformColorAdapter::UniformColorAdapter(const Config& config) : config(config) {}

Color UniformColorAdapter::getColor(const SceneGraph&,
                                    const SceneGraphNode& /* node */) const {
  return config.color;
}

LabelColorAdapter::LabelColorAdapter(const Config& config)
    : config(config::checkValid(config)), colormap_(config.colormap) {}

Color LabelColorAdapter::getColor(const SceneGraph&, const SceneGraphNode& node) const {
  const auto attrs = node.tryAttributes<SemanticNodeAttributes>();
  if (!attrs) {
    return colormap_.getColor(SemanticNodeAttributes::NO_SEMANTIC_LABEL);
  }

  return colormap_.getColor(attrs->semantic_label);
}

void declare_config(LabelColorAdapter::Config& config) {
  using namespace config;
  name("LabelColorAdapter::Config");
  field(config.colormap, "colormap");
}

IdColorAdapter::IdColorAdapter(const Config& config)
    : config(config::checkValid(config)), colormap_(config.colormap) {}

Color IdColorAdapter::getColor(const SceneGraph&, const SceneGraphNode& node) const {
  return colormap_.getColor(NodeSymbol(node.id).categoryId());
}

void declare_config(IdColorAdapter::Config& config) {
  using namespace config;
  name("IdColorAdapter::Config");
  field(config.colormap, "colormap");
}

ParentColorAdapter::ParentColorAdapter(const Config& config)
    : config(config::checkValid(config)),
      parent_adapter_(config.parent_adapter.create()) {}

Color ParentColorAdapter::getColor(const SceneGraph& graph,
                                   const SceneGraphNode& node) const {
  auto parent = node.getParent();
  if (!parent || !parent_adapter_) {
    return config.default_color;
  }

  return parent_adapter_->getColor(graph, graph.getNode(*parent));
}

void declare_config(ParentColorAdapter::Config& config) {
  using namespace config;
  name("ParentColorAdapter::Config");
  config.parent_adapter.setOptional();
  field(config.parent_adapter, "parent_adapter");
  field(config.default_color, "default_color");
}

bool IsActiveFunctor::eval(const SceneGraph&, const SceneGraphNode& node) const {
  return node.attributes().is_active;
}

bool HasActiveMeshFunctor::eval(const SceneGraph&, const SceneGraphNode& node) const {
  const auto attrs = node.tryAttributes<Place2dNodeAttributes>();
  return attrs ? attrs->has_active_mesh_indices : false;
}

bool HasFeatureFunctor::eval(const SceneGraph&, const SceneGraphNode& node) const {
  const auto attrs = node.tryAttributes<SemanticNodeAttributes>();
  return attrs ? attrs->semantic_feature.size() > 0 : false;
}

StatusColorAdapter::StatusColorAdapter(const Config& config)
    : config(config), functor_(config::create<StatusFunctor>(config.status_functor)) {}

Color StatusColorAdapter::getColor(const SceneGraph& graph,
                                   const SceneGraphNode& node) const {
  const auto status = functor_->eval(graph, node);
  return status ? config.true_color : config.false_color;
}

void declare_config(StatusColorAdapter::Config& config) {
  using namespace config;
  name("StatusColorAdapter::Config");
  field(config.true_color, "true_color");
  field(config.false_color, "false_color");
  field(config.status_functor, "status_functor");
}

PartitionColorAdapter::PartitionColorAdapter(const Config& config)
    : config(config), colormap_(config.colormap) {}

Color PartitionColorAdapter::getColor(const SceneGraph&,
                                      const SceneGraphNode& node) const {
  return colormap_.getColor(node.layer.partition);
}

void declare_config(PartitionColorAdapter::Config& config) {
  using namespace config;
  name("PartitionColorAdapter::Config");
  field(config.colormap, "colormap");
}

FrontierColorAdapter::FrontierColorAdapter(const Config& config) : config(config) {}

Color FrontierColorAdapter::getColor(const SceneGraph&,
                                     const SceneGraphNode& node) const {
  try {
    const auto& attrs = node.attributes<FrontierNodeAttributes>();
    if (attrs.real_place) {
      return Color();
    }

    if (attrs.is_predicted) {
      return config.predicted;
    }

    if (attrs.anti_frontier) {
      return config.anti_frontier;
    }

    return attrs.active_frontier ? config.active : config.archived;
  } catch (const std::bad_cast&) {
    return Color();
  }
}

void declare_config(FrontierColorAdapter::Config& config) {
  using namespace config;
  name("FrontierColorAdapter::Config");
  field(config.real, "real");
  field(config.predicted, "predicted");
  field(config.active, "active");
  field(config.archived, "archived");
}

double DistanceFunctor::eval(const SceneGraph&, const SceneGraphNode& node) const {
  if (auto attrs = node.tryAttributes<PlaceNodeAttributes>()) {
    return attrs->distance;
  } else if (auto attrs = node.tryAttributes<TravNodeAttributes>()) {
    return attrs->min_radius;
  }

  return 0.0;
}

double LastUpdatedFunctor::eval(const SceneGraph&, const SceneGraphNode& node) const {
  return node.attributes().last_update_time_ns;
}

double VmfKappaFunctor::eval(const SceneGraph&, const SceneGraphNode& node) const {
  auto attrs = node.tryAttributes<SemanticNodeAttributes>();
  if (!attrs || attrs->feature_concentration.size() != 1) {
    return std::numeric_limits<double>::quiet_NaN();
  }

  const auto kappa = attrs->feature_concentration(0, 0);
  return std::log(kappa);
}

ValueColorAdapter::ValueColorAdapter(const Config& config)
    : config(config),
      min_value_(0.0),
      max_value_(1.0),
      functor_(config::create<ValueFunctor>(config.value_functor)),
      colormap_(config.colormap) {}

void ValueColorAdapter::setGraph(const SceneGraph& graph, LayerKey layer_key) {
  if (!functor_) {
    return;
  }

  bool is_first = true;
  const auto& layer = graph.getLayer(layer_key.layer, layer_key.partition);
  for (const auto& node : layer.nodes()) {
    const auto value = functor_->eval(graph, node);
    if (!std::isfinite(value)) {
      continue;
    }

    if (is_first) {
      min_value_ = value;
      max_value_ = value;
      is_first = false;
    } else {
      min_value_ = std::min(value, min_value_);
      max_value_ = std::max(value, max_value_);
    }
  }
}

Color ValueColorAdapter::getColor(const SceneGraph& graph,
                                  const SceneGraphNode& node) const {
  const auto value = functor_->eval(graph, node);
  if (!std::isfinite(value)) {
    return config.default_color;
  }

  return colormap_.getColor(value, min_value_, max_value_);
}

void declare_config(ValueColorAdapter::Config& config) {
  using namespace config;
  name("ValueColorAdapter::Config");
  field(config.default_color, "default_color");
  field(config.colormap, "colormap");
  field(config.value_functor, "value_functor");
}

LabelDistributionAdapter::LabelDistributionAdapter(const Config& config)
    : config(config::checkValid(config)), colormap_(config.colormap) {}

Color LabelDistributionAdapter::getColor(const SceneGraph&,
                                         const SceneGraphNode& node) const {
  SemanticLabel label = SemanticNodeAttributes::NO_SEMANTIC_LABEL;
  auto attrs = node.tryAttributes<SemanticNodeAttributes>();
  if (attrs && attrs->hasFeature()) {
    Eigen::Index max_idx;
    attrs->semantic_feature.maxCoeff(&max_idx);
    label = static_cast<SemanticLabel>(max_idx);
  }

  return colormap_.getColor(label);
}

void declare_config(LabelDistributionAdapter::Config& config) {
  using namespace config;
  name("LabelDistributionAdapter::Config");
  field(config.colormap, "colormap");
}

}  // namespace hydra
