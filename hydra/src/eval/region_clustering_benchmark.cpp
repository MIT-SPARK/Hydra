#include <config_utilities/parsing/yaml.h>
#include <spark_dsg/node_attributes.h>
#include <yaml-cpp/yaml.h>

#include <CLI/CLI.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <nlohmann/json.hpp>
#include <optional>

#include "hydra/openset/layer_clustering.h"

namespace hydra::eval {
namespace {

using Json = nlohmann::json;

Eigen::VectorXf readVector(const Json& value) {
  const auto values = value.get<std::vector<float>>();
  return Eigen::Map<const Eigen::VectorXf>(values.data(), values.size());
}

// The runner injects the same query set into every algorithm configuration.
Json run(const Json& input,
         const YAML::Node& settings,
         std::optional<float> kappa_max,
         size_t minimum,
         size_t repeats) {
  const auto dimension = input.at("queries").at(0).size();
  auto config = YAML::Clone(settings);
  config["queries"] = YAML::Node(YAML::NodeType::Map);
  auto queries = config["queries"];
  queries["type"] = "from_config";
  for (const auto& query : input.at("queries")) {
    const auto vector = readVector(query);
    if (vector.size() != static_cast<Eigen::Index>(dimension) || !vector.allFinite() ||
        vector.norm() == 0.0f) {
      throw std::runtime_error(
          "Queries must have a common dimension and positive norm");
    }

    queries["embeddings"].push_back(query.get<std::vector<float>>());
  }

  queries["names"] = input.at("names").get<std::vector<std::string>>();
  const auto method = config::fromYaml<config::VirtualConfig<LayerClustering>>(config);
  const auto clustering = method.create();
  if (!clustering) {
    throw std::runtime_error("Cannot create clustering method");
  }

  spark_dsg::SceneGraphLayer layer(spark_dsg::DsgLayers::PLACES);
  const auto ids = input.at("ids").get<std::vector<spark_dsg::NodeId>>();
  if (input.at("embeddings").size() != ids.size() ||
      input.at("kappas").size() != ids.size()) {
    throw std::runtime_error("Place IDs, features, and concentrations must be aligned");
  }

  for (size_t i = 0; i < ids.size(); ++i) {
    auto attrs = std::make_unique<spark_dsg::SemanticNodeAttributes>();
    attrs->semantic_feature = readVector(input.at("embeddings").at(i));
    const auto& feature = attrs->semantic_feature;
    if (feature.size() && (feature.size() != static_cast<Eigen::Index>(dimension) ||
                           !feature.allFinite() || feature.norm() == 0.0f)) {
      throw std::runtime_error("Place and query features must use the same encoder");
    }

    auto kappa = input.at("kappas").at(i).get<float>();
    if (kappa_max && feature.size()) {
      kappa = std::min(kappa, *kappa_max);
    }

    if (!std::isfinite(kappa) || kappa < 0.0f) {
      throw std::runtime_error("Concentrations must be finite and nonnegative");
    }

    if (feature.size()) {
      attrs->feature_concentration = Eigen::MatrixXf::Constant(1, 1, kappa);
    }

    if (!layer.emplaceNode(ids[i], std::move(attrs))) {
      throw std::runtime_error("Duplicate place ID");
    }
  }

  for (const auto& edge : input.at("edges")) {
    if (!layer.insertEdge(edge.at(0).get<spark_dsg::NodeId>(),
                          edge.at(1).get<spark_dsg::NodeId>())) {
      throw std::runtime_error("Invalid or duplicate edge");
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
  CLI::App app("Run production region clustering on frozen benchmark inputs");
  std::string input, output, config_path;
  size_t minimum = 5, repeats = 9;
  float kappa_max = 500;
  app.add_option("input", input)->required()->check(CLI::ExistingFile);
  app.add_option("output", output)->required();
  app.add_option("--config", config_path)->required()->check(CLI::ExistingFile);
  app.add_option("--min-region-nodes", minimum)->check(CLI::PositiveNumber);
  app.add_option("--repeats", repeats)->check(CLI::PositiveNumber);
  auto cap = app.add_option("--kappa-max", kappa_max)->check(CLI::PositiveNumber);
  CLI11_PARSE(app, argc, argv);
  try {
    std::ifstream source(input);
    const auto data = nlohmann::json::parse(source);
    const auto result =
        hydra::eval::run(data,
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
