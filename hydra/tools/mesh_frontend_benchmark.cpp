#include <hydra/common/run_context.h>
#include <hydra/frontend/delta_mesh_compression.h>
#include <hydra/frontend/graph_builder.h>
#include <hydra/places/2d_places/place_geometry.h>
#include <hydra/utils/logging.h>
#include <spark_dsg/scene_graph.h>
#include <sys/resource.h>

#include <CLI/CLI.hpp>
#include <algorithm>
#include <chrono>
#include <iostream>
#include <map>
#include <opencv2/imgproc.hpp>
#include <optional>

#include "frontend/surface_place_extractor_impl.h"

namespace hydra {
namespace {

using Clock = std::chrono::steady_clock;
using Points = std::vector<Eigen::Vector3f>;
using Samples = std::pair<Points, std::vector<uint32_t>>;

struct Result {
  double median_ms = 0;
  size_t blocks_reclustered = 0;
  size_t connections_visited = 0;
  size_t tiles_rebuilt = 0;
  size_t frontend_mesh_vertices = 0;
  size_t max_delta_vertices = 0;
  std::optional<double> precision;
  std::optional<double> recall;
  std::optional<double> box_iou;
  std::optional<double> coverage;
  size_t place_patches = 0;
  size_t incorrect_edges = 0;
};

Samples samples(size_t block, float z_offset = 0) {
  const float x_offset = 2.0f * block;
  Samples result;
  for (const float x : {0.03f, 0.07f}) {
    for (const float y : {0.03f, 0.07f}) {
      for (const float z : {0.01f, 0.05f}) {
        result.first.emplace_back(x_offset + x, y, z + z_offset);
        result.second.push_back(1);
      }
    }
  }

  for (const auto& point :
       Points{{0.33, 0.33, 0}, {0.37, 0.33, 0}, {0.37, 0.37, 0}, {0.33, 0.37, 0}}) {
    result.first.push_back(point + Eigen::Vector3f(x_offset, 0, 0));
    result.second.push_back(2);
  }

  return result;
}

ActiveWindowOutput::Ptr message(uint64_t timestamp,
                                const std::map<size_t, Samples>& blocks,
                                const std::vector<size_t>& archived = {},
                                bool faces = false) {
  auto data = std::make_shared<InputData>(nullptr);
  data->timestamp_ns = timestamp;
  data->world_T_body = Eigen::Isometry3d::Identity();
  auto result = std::make_shared<ActiveWindowOutput>(data);
  VolumetricMap::Config config;
  config.voxels_per_side = 20;
  auto map = std::make_shared<VolumetricMap>(config);
  for (const auto& [index, sample] : blocks) {
    const BlockIndex key(index, 0, 0);
    auto& block = map->getMeshLayer().allocateBlock(key, true, true);
    block.resizeVertices(sample.first.size());
    for (size_t i = 0; i < sample.first.size(); ++i) {
      block.setPos(i, sample.first[i]);
      block.setLabel(i, sample.second[i]);
      block.setColor(i, spark_dsg::Color(10, 20, 30));
      block.setTimestamp(i, timestamp);
      block.setFirstSeenTimestamp(i, timestamp);
    }

    if (faces) {
      block.faces = {{0, 1, 3},
                     {0, 3, 2},
                     {4, 6, 7},
                     {4, 7, 5},
                     {0, 4, 5},
                     {0, 5, 1},
                     {2, 3, 7},
                     {2, 7, 6},
                     {0, 2, 6},
                     {0, 6, 4},
                     {1, 5, 7},
                     {1, 7, 3},
                     {8, 9, 10},
                     {8, 10, 11}};
      for (size_t i = 0; i < block.faces.size(); ++i) {
        block.face_voxels.emplace_back(
            20 * index + (i < 12 ? 0 : 3), i < 12 ? 0 : 3, 0);
      }
    }
  }

  for (const auto index : archived) {
    result->archived.emplace_back(index, 0, 0);
  }

  result->setMap(map);
  return result;
}

MeshObjectDetector::Config objectConfig() {
  MeshObjectDetector::Config result;
  result.min_cluster_size = 1;
  result.cluster_tolerance = 0.45;
  return result;
}

SurfacePlaceExtractor::Config placeConfig() {
  SurfacePlaceExtractor::Config result;
  result.pure_final_place_size = 1;
  result.min_final_place_points = 3;
  result.place_overlap_threshold = 0;
  return result;
}

class ProfiledSurfacePlaces : public SurfacePlaceExtractor {
 public:
  using SurfacePlaceExtractor::SurfacePlaceExtractor;
  size_t tilesRebuilt() const { return impl_->tiles_rebuilt; }
};

struct Detectors {
  Detectors()
      : objects(objectConfig(), {1}),
        places(placeConfig(), {2}),
        dsg(SharedDsgInfo::Config{}) {}
  MeshObjectDetector objects;
  ProfiledSurfacePlaces places;
  SharedDsgInfo dsg;

  double update(const ActiveWindowOutput::Ptr& input) {
    FrontendOutput output(input->timestamp_ns, input->timestamp_ns);
    const auto start = Clock::now();
    objects.call(*input, dsg, output, nullptr);
    places.call(*input, dsg, output, nullptr);
    return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
  }
};

double median(std::vector<double> values) {
  const auto middle = values.begin() + values.size() / 2;
  std::nth_element(values.begin(), middle, values.end());
  return *middle;
}

bool covered(const spark_dsg::Place2dNodeAttributes& attrs,
             const Eigen::Vector3f& point) {
  std::vector<cv::Point2f> boundary;
  for (const auto& vertex : attrs.boundary) {
    boundary.emplace_back(vertex.x(), vertex.y());
  }

  return cv::pointPolygonTest(boundary, cv::Point2f(point.x(), point.y()), true) >=
         -1e-5;
}

void accuracy(const Detectors& detector, size_t blocks, float edit, Result& result) {
  std::set<size_t> matched;
  double iou_sum = 0;
  const auto& objects = detector.dsg.graph->getLayer(spark_dsg::DsgLayers::OBJECTS);
  for (const auto& node : objects.nodes()) {
    const auto& attrs = node.attributes<spark_dsg::ObjectNodeAttributes>();
    const auto index =
        static_cast<size_t>(std::llround((attrs.position.x() - 0.05) / 2));
    if (index >= blocks || attrs.semantic_label != 1) {
      continue;
    }

    const auto offset = index == 0 ? edit : 0;
    const Eigen::Vector3f min(2.0f * index + 0.03f, 0.03f, 0.01f + offset);
    const Eigen::Vector3f max(2.0f * index + 0.07f, 0.07f, 0.05f + offset);
    const spark_dsg::BoundingBox truth(max - min, (max + min) / 2);
    if ((attrs.position - truth.world_P_center.cast<double>()).norm() < 1e-3) {
      matched.insert(index);
      iou_sum += std::clamp<double>(attrs.bounding_box.computeIoU(truth), 0, 1);
    }
  }

  result.precision =
      objects.numNodes() ? double(matched.size()) / objects.numNodes() : 0;
  result.recall = double(matched.size()) / blocks;
  result.box_iou = matched.empty() ? 0 : iou_sum / matched.size();
  const auto& places = detector.dsg.graph->getLayer(spark_dsg::DsgLayers::MESH_PLACES);
  std::map<size_t, std::vector<const spark_dsg::Place2dNodeAttributes*>> lookup;
  for (const auto& node : places.nodes()) {
    const auto& attrs = node.attributes<spark_dsg::Place2dNodeAttributes>();
    const auto index =
        static_cast<size_t>(std::llround((attrs.position.x() - 0.35) / 2));
    lookup[index].push_back(&attrs);
    for (const auto other : node.siblings()) {
      const auto& target = detector.dsg.graph->getNode(other).attributes();
      const auto other_index =
          static_cast<size_t>(std::llround((target.position.x() - 0.35) / 2));
      if (node.id < other && index != other_index) {
        ++result.incorrect_edges;
      }
    }
  }

  size_t count = 0;
  for (size_t index = 0; index < blocks; ++index) {
    const auto points = samples(index).first;
    for (size_t i = 8; i < points.size(); ++i) {
      bool found = false;
      for (const auto attrs : lookup[index]) {
        found = found || covered(*attrs, points[i]);
      }

      count += found;
    }
  }

  result.coverage = double(count) / (4 * blocks);
  result.place_patches = places.numNodes();
}

Result localEdit(size_t blocks, size_t repeats) {
  Detectors detector;
  std::map<size_t, Samples> initial;
  for (size_t i = 0; i < blocks; ++i) {
    initial.emplace(i, samples(i));
  }

  detector.update(message(1, initial));
  initial.clear();
  std::vector<double> times;
  float edit = 0;
  for (size_t i = 0; i < repeats; ++i) {
    edit = (i % 2) * 0.001f;
    times.push_back(detector.update(message(i + 2, {{0, samples(0, edit)}})));
  }

  Result result;
  result.median_ms = median(times);
  result.blocks_reclustered = detector.objects.stats().blocks_reclustered;
  result.connections_visited = detector.objects.stats().connections_visited;
  result.tiles_rebuilt = detector.places.tilesRebuilt();
  accuracy(detector, blocks, edit, result);
  return result;
}

Result bridge(size_t blocks) {
  Detectors detector;
  std::map<size_t, Samples> initial;
  for (size_t i = 0; i < blocks; ++i) {
    const float x = 2.0f * i;
    initial.emplace(i,
                    Samples{{{x + 0.2f, 0.1, 0.1},
                             {x + 0.6f, 0.1, 0.1},
                             {x + 1.0f, 0.1, 0.1},
                             {x + 1.4f, 0.1, 0.1},
                             {x + 1.8f, 0.1, 0.1}},
                            {1, 1, 1, 1, 1}});
  }

  detector.update(message(1, initial));
  if (detector.dsg.graph->getLayer(spark_dsg::DsgLayers::OBJECTS).numNodes() != 1) {
    throw std::runtime_error("Bridge reference must start as a single object");
  }

  Result result;
  result.median_ms = detector.update(message(2, {{blocks / 2, Samples{}}}));
  result.blocks_reclustered = detector.objects.stats().blocks_reclustered;
  result.connections_visited = detector.objects.stats().connections_visited;
  result.tiles_rebuilt = detector.places.tilesRebuilt();
  const auto remaining =
      detector.dsg.graph->getLayer(spark_dsg::DsgLayers::OBJECTS).numNodes();
  if (blocks > 2 && remaining != 2) {
    throw std::runtime_error("Deleting the bridge must split the object");
  }

  return result;
}

class Frontend : public GraphBuilder {
 public:
  Frontend(const Config& config,
           const RunContext::ConstPtr& context,
           const SharedDsgInfo::Ptr& dsg,
           const std::shared_ptr<SharedModuleState>& state)
      : GraphBuilder(config, context, dsg, state, nullptr) {
    functors_.at("surface_places") = std::make_unique<ProfiledSurfacePlaces>(
        placeConfig(),
        context->labelspace().surface_places_labels,
        context->config.robot);
  }

  using GraphBuilder::spinOnce;
  const MeshObjectDetector& objects() const {
    return dynamic_cast<const MeshObjectDetector&>(*functors_.at("mesh_objects"));
  }

  const ProfiledSurfacePlaces& places() const {
    return dynamic_cast<const ProfiledSurfacePlaces&>(*functors_.at("surface_places"));
  }
};

Result traversal(size_t window, size_t steps, const RunContext::ConstPtr& context) {
  GraphBuilder::Config config;
  config.verbosity = -1;
  config.pose_graph_tracker = {};
  config.deformation_graph_builder = {};
  config.deformation_graph_builder.setOptional();
  config.graph_connector.layers.clear();
  config.mesh_compression = DeltaMeshCompression::Config{};
  config.object_config = objectConfig();
  config.surface_places = placeConfig();
  auto dsg = std::make_shared<SharedDsgInfo>(context->config.graph);
  auto state = std::make_shared<SharedModuleState>();
  state->backend_graph = std::make_shared<SharedDsgInfo>(context->config.graph);
  state->lcd_graph = std::make_shared<SharedDsgInfo>(context->config.graph);
  Frontend frontend(config, context, dsg, state);
  auto queue = std::make_shared<GraphBuilder::OutputQueue>();
  frontend.setBackendQueue(queue);
  std::vector<double> times;
  Result result;
  for (size_t i = 0; i < steps; ++i) {
    const auto archived =
        i >= window ? std::vector<size_t>{i - window} : std::vector<size_t>{};
    auto input = message(i + 1, {{i, samples(i)}}, archived, true);
    const auto start = Clock::now();
    frontend.spinOnce(input);
    const auto elapsed =
        std::chrono::duration<double, std::milli>(Clock::now() - start).count();
    if (i + 100 >= steps) {
      times.push_back(elapsed);
    }

    const auto output = queue->pop();
    if (dsg->graph->mesh() || !output || !output->mesh_update) {
      throw std::runtime_error("Frontend mesh ownership or export invariant failed");
    }

    result.max_delta_vertices =
        std::max(result.max_delta_vertices, output->mesh_update->getNumVertices());
    if (result.max_delta_vertices > 12 * (window + 1)) {
      throw std::runtime_error("Mesh delta grew beyond the fixed active window");
    }
  }

  frontend.save();

  result.median_ms = median(times);
  result.blocks_reclustered = frontend.objects().stats().blocks_reclustered;
  result.connections_visited = frontend.objects().stats().connections_visited;
  result.tiles_rebuilt = frontend.places().tilesRebuilt();
  result.place_patches =
      dsg->graph->getLayer(spark_dsg::DsgLayers::MESH_PLACES).numNodes();
  return result;
}

}  // namespace
}  // namespace hydra

int main(int argc, char** argv) {
  CLI::App app{"Synthetic frontend correctness and scaling benchmark"};
  std::string scenario = "local_edit";
  size_t blocks = 100;
  size_t steps = 1000;
  size_t repeats = 20;
  std::string save_run;
  app.add_option("--scenario", scenario)
      ->check(CLI::IsMember({"local_edit", "bridge", "traversal"}));
  app.add_option("--blocks", blocks)->check(CLI::PositiveNumber);
  app.add_option("--steps", steps)->check(CLI::PositiveNumber);
  app.add_option("--repeats", repeats)->check(CLI::PositiveNumber);
  app.add_option("--save-run", save_run);
  CLI11_PARSE(app, argc, argv);
  hydra::logging::setLogLevel("error");
  hydra::RunContext::Config config;
  hydra::Labelspace labels;
  labels.total_labels = 3;
  labels.object_labels = {1};
  labels.surface_places_labels = {2};
  config.labelspace = labels;
  config.log_path = save_run;
  config.settings.timing_disabled = true;
  const auto context = std::make_shared<hydra::RunContext>(config);
  const auto result = scenario == "local_edit" ? hydra::localEdit(blocks, repeats)
                      : scenario == "bridge"   ? hydra::bridge(blocks)
                                             : hydra::traversal(blocks, steps, context);
  rusage usage{};
  getrusage(RUSAGE_SELF, &usage);
  std::cout << "scenario,blocks,steps,repeats,median_update_ms,blocks_reclustered,"
               "connections_visited,tiles_rebuilt,peak_rss_kib,frontend_mesh_vertices,"
               "max_delta_vertices,object_precision,object_recall,mean_box_iou,"
               "place_coverage,place_patches,incorrect_place_edges\n";
  const auto measured_steps = scenario == "traversal" ? steps : 1;
  const auto measured_repeats = scenario == "local_edit" ? repeats : 1;
  std::cout << scenario << ',' << blocks << ',' << measured_steps << ','
            << measured_repeats << ',' << result.median_ms << ','
            << result.blocks_reclustered << ',' << result.connections_visited << ','
            << result.tiles_rebuilt << ',' << usage.ru_maxrss << ','
            << result.frontend_mesh_vertices << ',' << result.max_delta_vertices << ',';
  for (const auto value :
       {result.precision, result.recall, result.box_iou, result.coverage}) {
    if (value) {
      std::cout << *value;
    }

    std::cout << ',';
  }

  std::cout << result.place_patches << ',' << result.incorrect_edges << '\n';
  return 0;
}
