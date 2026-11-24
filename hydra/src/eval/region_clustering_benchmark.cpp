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
#include <opencv2/imgcodecs.hpp>
#include <optional>

#include "hydra/frontend/feature_selector.h"
#include "hydra/input/camera.h"
#include "hydra/input/input_data.h"
#include "hydra/openset/layer_clustering.h"
#include "hydra/openset/vmf_distance.h"

namespace hydra::eval {
namespace {

using Json = nlohmann::json;

Eigen::VectorXf readVector(const Json& value) {
  const auto values = value.get<std::vector<float>>();
  return Eigen::Map<const Eigen::VectorXf>(values.data(), values.size());
}

Json assignFeatures(const Json& input, const Json& source) {
  const auto& calibration = source.at("camera");
  Camera::Config config;
  config.min_range = calibration.value("min_range", 0.1f);
  config.max_range = calibration.value("max_range", 5.0f);
  config.width = calibration.at("width");
  config.height = calibration.at("height");
  config.fx = calibration.at("fx");
  config.fy = calibration.at("fy");
  config.cx = calibration.at("cx");
  config.cy = calibration.at("cy");
  config.extrinsics = ParamSensorExtrinsics::Config();
  const auto camera = std::make_shared<Camera>(config, "benchmark");
  // FeatureView stores references to the inputs. Keep them alive for the full pass.
  std::vector<InputData::Ptr> frames;
  FeatureSelector::FeatureList views;
  Eigen::Index dimension = 0;
  for (const auto& entry : source.at("views")) {
    auto frame = std::make_shared<InputData>(camera);
    frame->feature = readVector(entry.at("feature"));
    if (!dimension) {
      dimension = frame->feature.size();
    }

    if (!dimension || frame->feature.size() != dimension ||
        !frame->feature.allFinite() || frame->feature.norm() == 0.0f) {
      throw std::runtime_error(
          "View features must have a common positive dimension and norm");
    }

    const auto depth =
        cv::imread(entry.at("depth").get<std::string>(), cv::IMREAD_UNCHANGED);
    if (depth.type() != CV_16UC1 || depth.cols != config.width ||
        depth.rows != config.height) {
      throw std::runtime_error(
          "View depth must be a calibrated uint16 millimeter image");
    }

    depth.convertTo(frame->depth_image, CV_32FC1, 0.001);
    for (Eigen::Index r = 0; r < 4; ++r) {
      for (Eigen::Index c = 0; c < 4; ++c) {
        frame->world_T_body.matrix()(r, c) = entry.at("world_T_camera").at(r).at(c);
      }
    }

    if (!camera->finalizeRepresentations(*frame)) {
      throw std::runtime_error("Cannot finalize view depth representations");
    }

    frames.push_back(frame);
    views.emplace_back(*frame);
  }

  if (!dimension) {
    throw std::runtime_error("At least one keyframe is required");
  }

  const auto ids = input.at("ids").get<std::vector<spark_dsg::NodeId>>();
  Json output{{"ids", ids},
              {"embeddings", Json::array()},
              {"kappas", Json::array()},
              {"statistics", Json::array()}};
  for (size_t i = 0; i < ids.size(); ++i) {
    const auto position = input.at("positions").at(i).get<std::vector<double>>();
    if (position.size() != 3) {
      throw std::runtime_error("Place positions must have three coordinates");
    }

    const Eigen::Vector3d point(position[0], position[1], position[2]);
    Eigen::VectorXf sum = Eigen::VectorXf::Zero(dimension);
    size_t count = 0;
    for (const auto& view : views) {
      if (!view.pointInView(point, source.value("max_range_difference_m", 0.1f))) {
        continue;
      }

      sum += view.feature.normalized();
      ++count;
    }

    const auto stats = computeVmfStats(sum, count, 500.0f);
    const auto mean =
        stats.valid
            ? std::vector<float>(stats.mu.data(), stats.mu.data() + stats.mu.size())
            : std::vector<float>{};
    output["embeddings"].push_back(mean);
    output["kappas"].push_back(stats.kappa);
    output["statistics"].push_back({{"r_bar", stats.r_bar}, {"count", count}});
  }

  return output;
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
      const auto& stats = input.at("statistics").at(i);
      kappa = estimateVmfKappa(
          stats.at("r_bar"), feature.size(), stats.at("count"), *kappa_max);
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
  std::string input, output, config_path, views_path;
  size_t minimum = 5, repeats = 9;
  float kappa_max = 500;
  app.add_option("input", input)->required()->check(CLI::ExistingFile);
  app.add_option("output", output)->required();
  app.add_option("--config", config_path)->check(CLI::ExistingFile);
  app.add_option("--assign-features", views_path)->check(CLI::ExistingFile);
  app.add_option("--min-region-nodes", minimum)->check(CLI::PositiveNumber);
  app.add_option("--repeats", repeats)->check(CLI::PositiveNumber);
  auto cap = app.add_option("--kappa-max", kappa_max)->check(CLI::PositiveNumber);
  CLI11_PARSE(app, argc, argv);
  if (config_path.empty() == views_path.empty()) {
    std::cerr << "Supply exactly one of --config or --assign-features\n";
    return 1;
  }

  try {
    std::ifstream source(input);
    const auto data = nlohmann::json::parse(source);
    nlohmann::json result;
    if (!views_path.empty()) {
      std::ifstream views(views_path);
      result = hydra::eval::assignFeatures(data, nlohmann::json::parse(views));
    } else {
      result = hydra::eval::run(
          data,
          YAML::LoadFile(config_path),
          cap->count() ? std::optional<float>(kappa_max) : std::nullopt,
          minimum,
          repeats);
    }

    std::ofstream destination(output);
    destination.exceptions(std::ios::failbit | std::ios::badbit);
    destination << result.dump() << '\n';
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }

  return 0;
}
