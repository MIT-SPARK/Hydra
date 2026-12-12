#include <config_utilities/parsing/yaml.h>
#include <spark_dsg/node_attributes.h>
#include <spark_dsg/scene_graph.h>
#include <yaml-cpp/yaml.h>

#include <CLI/CLI.hpp>
#include <algorithm>
#include <chrono>
#include <fstream>
#include <iostream>
#include <nlohmann/json.hpp>
#include <optional>
#include <stdexcept>

#include "hydra/openset/layer_clustering.h"

namespace hydra::eval {
namespace {

using Json = nlohmann::json;

Json run(const std::string& graph_path,
         const YAML::Node& settings,
         std::optional<float> kappa_max,
         size_t minimum,
         size_t repeats) {
  const auto method =
      config::fromYaml<config::VirtualConfig<LayerClustering>>(settings);
  const auto clustering = method.create();
  if (!clustering) {
    throw std::runtime_error("Cannot create clustering method");
  }

  const auto graph = spark_dsg::SceneGraph::load(graph_path);
  const auto& layer = graph->getLayer(spark_dsg::DsgLayers::PLACES);
  if (kappa_max) {
    for (const auto& node : layer.nodes()) {
      auto& attrs = node.attributes<spark_dsg::SemanticNodeAttributes>();
      attrs.feature_concentration = attrs.feature_concentration.cwiseMin(*kappa_max);
    }
  }

  std::vector<double> times;
  LayerClustering::Clusters clusters;
  for (size_t i = 0; i < repeats; ++i) {
    const auto start = std::chrono::steady_clock::now();
    auto next = clustering->cluster(layer);
    times.push_back(std::chrono::duration<double, std::milli>(
                        std::chrono::steady_clock::now() - start)
                        .count());
    clusters = std::move(next);
  }

  auto ordered = times;
  std::sort(ordered.begin(), ordered.end());
  const auto mid = ordered.size() / 2;
  const auto median =
      ordered.size() % 2 ? ordered[mid] : (ordered[mid - 1] + ordered[mid]) / 2;
  Json result{{"runtime_ms", median},
              {"runtime_samples_ms", times},
              {"clusters", Json::array()}};
  for (const auto& cluster : clusters) {
    if (cluster->nodes.size() < minimum) {
      continue;
    }

    result["clusters"].push_back({{"nodes", cluster->nodes},
                                  {"label", cluster->best_query},
                                  {"score", cluster->score}});
  }

  auto resolved = config::toYaml(method);
  resolved.remove("queries");
  result["configuration_yaml"] = YAML::Dump(resolved);
  result["kappa_max"] = kappa_max ? Json(*kappa_max) : Json(nullptr);
  return result;
}

}  // namespace
}  // namespace hydra::eval

int main(int argc, char** argv) {
  CLI::App app("Benchmark production region clustering on a saved graph");
  std::string graph_path, output, config_path;
  size_t minimum = 5, repeats = 9;
  float kappa_max = 500;
  app.add_option("graph", graph_path)->required()->check(CLI::ExistingFile);
  app.add_option("output", output)->required();
  app.add_option("--config", config_path)->required()->check(CLI::ExistingFile);
  app.add_option("--min-region-nodes", minimum)->check(CLI::PositiveNumber);
  app.add_option("--repeats", repeats)->check(CLI::PositiveNumber);
  auto cap = app.add_option("--kappa-max", kappa_max)->check(CLI::PositiveNumber);
  CLI11_PARSE(app, argc, argv);
  try {
    const auto result =
        hydra::eval::run(graph_path,
                         YAML::LoadFile(config_path),
                         cap->count() ? std::optional<float>(kappa_max) : std::nullopt,
                         minimum,
                         repeats);

    std::ofstream destination(output);
    destination.exceptions(std::ios::failbit | std::ios::badbit);
    destination << result.dump() << '\n';
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }

  return 0;
}
