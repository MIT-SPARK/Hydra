#include <gtest/gtest.h>
#include <hydra/backend/backend_module.h>
#include <hydra/common/run_context.h>
#include <hydra/frontend/delta_mesh_compression.h>
#include <hydra/frontend/graph_builder.h>
#include <hydra/frontend/mesh_compression.h>
#include <hydra/utils/mesh_delta_io.h>
#include <spark_dsg/scene_graph.h>

#include <filesystem>
#include <optional>
#include <tuple>

#include "hydra/utils/temp_path.h"

namespace hydra {
namespace {

class Frontend : public GraphBuilder {
 public:
  using GraphBuilder::GraphBuilder;
  using GraphBuilder::spinOnce;
};

class Backend : public BackendModule {
 public:
  using BackendModule::BackendModule;
  using BackendModule::copyMeshDelta;
};

std::vector<Eigen::Vector3f> positions(float height) {
  return {{0.03f, 0.03f, height},
          {0.07f, 0.03f, height},
          {0.03f, 0.07f, height},
          {0.33f, 0.33f, height},
          {0.37f, 0.33f, height},
          {0.37f, 0.37f, height},
          {0.33f, 0.37f, height}};
}

ActiveWindowOutput::Ptr frame(uint64_t timestamp,
                              std::optional<float> height,
                              bool archive = false) {
  auto data = std::make_shared<InputData>(nullptr);
  data->timestamp_ns = timestamp;
  data->world_T_body = Eigen::Isometry3d::Identity();
  auto msg = std::make_shared<ActiveWindowOutput>(data);
  auto map = std::make_shared<VolumetricMap>(VolumetricMap::Config{});
  if (height) {
    auto& block = map->getMeshLayer().allocateBlock({0, 0, 0}, true, true);
    const auto points = positions(*height);
    block.resizeVertices(points.size());
    for (size_t i = 0; i < points.size(); ++i) {
      block.setPos(i, points[i]);
      block.setColor(i, spark_dsg::Color(10, 20, 30));
      block.setLabel(i, i < 3 ? 1 : 2);
      block.setTimestamp(i, timestamp);
      block.setFirstSeenTimestamp(i, timestamp);
    }

    block.faces = {{0, 1, 2}, {3, 4, 5}, {3, 5, 6}};
    block.face_voxels = {{0, 0, 0}, {3, 3, 0}, {3, 3, 0}};
  }

  if (archive) {
    msg->archived.emplace_back(0, 0, 0);
  }

  msg->setMap(map);
  return msg;
}

ActiveWindowOutput::Ptr boundaryFrame(uint64_t stamp,
                                      bool populate,
                                      bool archive_left,
                                      bool clear_right,
                                      bool duplicate_left = false) {
  auto msg = frame(stamp, std::nullopt);
  auto map = std::make_shared<VolumetricMap>(VolumetricMap::Config{});
  if (populate) {
    const std::vector<std::vector<Eigen::Vector3f>> points{
        {{1.5, 0.03, 0.01}, {1.6, 0.03, 0.01}, {1.6, 0.07, 0.01}},
        {{1.6, 0.03, 0.01}, {1.7, 0.07, 0.01}, {1.6, 0.07, 0.01}}};
    for (int block_index = 0; block_index < 2; ++block_index) {
      auto& block = map->getMeshLayer().allocateBlock({block_index, 0, 0}, true, true);
      block.resizeVertices(3);
      for (size_t i = 0; i < 3; ++i) {
        block.setPos(i, points[block_index][i]);
        block.setColor(i, spark_dsg::Color(10, 20, 30));
        block.setLabel(i, 1);
        block.setTimestamp(i, stamp);
        block.setFirstSeenTimestamp(i, stamp);
      }

      block.faces = {{0, 1, 2}};
      block.face_voxels = {{15 + block_index, 0, 0}};
      if (duplicate_left && block_index == 1) {
        block.resizeVertices(4);
        block.setPos(3, points[0][0]);
        block.setColor(3, spark_dsg::Color(10, 20, 30));
        block.setLabel(3, 1);
        block.setTimestamp(3, stamp);
        block.setFirstSeenTimestamp(3, stamp);
        block.faces.push_back({3, 0, 2});
        block.face_voxels.emplace_back(16, 1, 0);
      }
    }
  }

  if (archive_left) {
    msg->archived.emplace_back(0, 0, 0);
  }

  if (clear_right) {
    map->getMeshLayer().allocateBlock({1, 0, 0}, true, true);
    auto& tsdf = map->getTsdfLayer().allocateBlock({1, 0, 0});
    for (size_t i = 0; i < tsdf.numVoxels(); ++i) {
      auto& voxel = tsdf.getVoxel(i);
      voxel.weight = 1;
      voxel.distance = 1;
    }
  }

  msg->setMap(map);
  return msg;
}

RunContext::ConstPtr makeContext(const std::filesystem::path& path) {
  Labelspace labels;
  labels.total_labels = 3;
  labels.object_labels = {1};
  labels.surface_places_labels = {2};
  RunContext::Config config;
  config.labelspace = labels;
  config.log_path = path;
  config.settings.timing_disabled = true;
  config.settings.enable_pgmo_logging = false;
  return std::make_shared<RunContext>(config);
}

GraphBuilder::Config frontendConfig(bool delta,
                                    bool enabled = true,
                                    bool record = true,
                                    GraphSaveMode mode = GraphSaveMode::JSON) {
  GraphBuilder::Config config;
  config.verbosity = -1;
  config.save_mesh_deltas = record;
  config.save_graph_mode = mode;
  config.graph_connector.layers.clear();
  config.pose_graph_tracker = {};
  config.deformation_graph_builder = {};
  config.deformation_graph_builder.setOptional();
  config.object_config.min_cluster_size = 1;
  SurfacePlaceExtractor::Config places;
  places.pure_final_place_size = 1;
  places.min_final_place_points = 3;
  config.surface_places = places;
  if (!enabled) {
    config.mesh_compression = {};
  } else if (delta) {
    config.mesh_compression = DeltaMeshCompression::Config{};
  }

  return config;
}

BackendModule::Config backendConfig() {
  BackendModule::Config config;
  config.finalize_on_shutdown = false;
  config.pgmo.odom_variance = 0.01;
  config.pgmo.lc_variance = 0.01;
  config.pgmo.prior_variance = 0.01;
  config.pgmo.mesh_edge_variance = 0.01;
  config.pgmo.pose_mesh_variance = 0.01;
  return config;
}

using PointKey = std::tuple<int, int, int>;
using Triangle = std::array<PointKey, 3>;

PointKey key(const Eigen::Vector3f& point) {
  return {std::lround(point.x() * 1000000),
          std::lround(point.y() * 1000000),
          std::lround(point.z() * 1000000)};
}

void expectMesh(const spark_dsg::Mesh& mesh, const std::vector<float>& heights) {
  ASSERT_EQ(mesh.numVertices(), 7 * heights.size());
  ASSERT_EQ(mesh.numFaces(), 3 * heights.size());
  std::multiset<std::pair<PointKey, uint32_t>> expected_vertices;
  std::multiset<Triangle> expected_faces;
  for (const auto height : heights) {
    const auto points = positions(height);
    for (size_t i = 0; i < points.size(); ++i) {
      expected_vertices.emplace(key(points[i]), i < 3 ? 1 : 2);
    }

    for (const auto& indices :
         std::vector<std::array<size_t, 3>>{{0, 1, 2}, {3, 4, 5}, {3, 5, 6}}) {
      Triangle triangle{
          key(points[indices[0]]), key(points[indices[1]]), key(points[indices[2]])};
      std::sort(triangle.begin(), triangle.end());
      expected_faces.insert(triangle);
    }
  }

  std::multiset<std::pair<PointKey, uint32_t>> actual_vertices;
  std::multiset<Triangle> actual_faces;
  for (size_t i = 0; i < mesh.numVertices(); ++i) {
    actual_vertices.emplace(key(mesh.pos(i)), mesh.label(i));
    EXPECT_EQ(mesh.color(i), spark_dsg::Color(10, 20, 30));
    EXPECT_GT(mesh.timestamp(i), 0u);
  }

  for (const auto& face : mesh.faces) {
    Triangle triangle;
    for (size_t i = 0; i < face.size(); ++i) {
      ASSERT_LT(face[i], mesh.numVertices());
      triangle[i] = key(mesh.pos(face[i]));
    }

    std::sort(triangle.begin(), triangle.end());
    actual_faces.insert(triangle);
  }

  EXPECT_EQ(actual_vertices, expected_vertices);
  EXPECT_EQ(actual_faces, expected_faces);
}

struct Pipeline {
  explicit Pipeline(bool delta,
                    bool enabled = true,
                    bool logging = true,
                    bool record = true,
                    GraphSaveMode mode = GraphSaveMode::JSON)
      : context(makeContext(logging ? directory.path : std::filesystem::path{})),
        frontend_dsg(std::make_shared<SharedDsgInfo>(context->config.graph)),
        backend_dsg(std::make_shared<SharedDsgInfo>(context->config.graph)),
        state(std::make_shared<SharedModuleState>()),
        frontend(frontendConfig(delta, enabled, record, mode),
                 context,
                 frontend_dsg,
                 configureState(),
                 nullptr),
        backend(backendConfig(), context, backend_dsg, state) {
    frontend.setBackendQueue(queue);
    frontend.setLcdQueue(std::make_shared<GraphBuilder::OutputQueue>());
    frontend.addSink(
        GraphBuilder::Sink::fromCallback([&](uint64_t timestamp,
                                             const spark_dsg::SceneGraph& graph,
                                             const FrontendOutput& output) {
          EXPECT_EQ(graph.mesh(), nullptr);
          if (output.mesh_update) {
            EXPECT_EQ(output.mesh_update->timestamp_ns, timestamp);
          }

          ++sink_calls;
        }));
  }

  std::shared_ptr<SharedModuleState> configureState() {
    state->backend_graph = std::make_shared<SharedDsgInfo>(context->config.graph);
    state->lcd_graph = std::make_shared<SharedDsgInfo>(context->config.graph);
    return state;
  }

  void step(const ActiveWindowOutput::Ptr& msg) {
    frontend.spinOnce(msg);
    ASSERT_FALSE(queue->empty());
    const auto output = queue->pop();
    ASSERT_NE(output, nullptr);
    if (output->mesh_update) {
      backend.copyMeshDelta(*output);
    }

    EXPECT_TRUE(queue->empty());
    EXPECT_EQ(frontend_dsg->graph->mesh(), nullptr);
    EXPECT_EQ(state->backend_graph->graph->mesh(), nullptr);
    EXPECT_EQ(state->lcd_graph->graph->mesh(), nullptr);
  }

  utils::TempDirectory directory =
      utils::TempDirectory::system_default("mesh-frontend-", true);
  RunContext::ConstPtr context;
  GraphBuilder::OutputQueue::Ptr queue = std::make_shared<GraphBuilder::OutputQueue>();
  SharedDsgInfo::Ptr frontend_dsg;
  SharedDsgInfo::Ptr backend_dsg;
  std::shared_ptr<SharedModuleState> state;
  Frontend frontend;
  Backend backend;
  size_t sink_calls = 0;
};

}  // namespace

TEST(MeshFreeFrontend, ExportsOriginalDeltasOnce) {
  for (const bool delta : {false, true}) {
    SCOPED_TRACE(delta);
    Pipeline pipeline(delta);
    EXPECT_EQ(pipeline.frontend_dsg->graph->mesh(), nullptr);
    pipeline.step(frame(1, 0.01f));
    expectMesh(*pipeline.backend_dsg->graph->mesh(), {0.01f});
    pipeline.step(frame(2, 0.02f));
    expectMesh(*pipeline.backend_dsg->graph->mesh(), {0.02f});
    pipeline.step(frame(3, 0.03f, true));
    expectMesh(*pipeline.backend_dsg->graph->mesh(), {0.03f});
    auto directory = utils::TempDirectory::system_default("mesh-export-", true);
    const DataDirectory output(directory.path);
    pipeline.frontend.save(&output);
    pipeline.step(frame(4, 0.04f));
    expectMesh(*pipeline.backend_dsg->graph->mesh(), {0.03f, 0.04f});
    pipeline.frontend.save(&output);
    const auto saved = directory.path / "frontend";
    const auto graph = spark_dsg::SceneGraph::load(saved / "dsg.json");
    EXPECT_EQ(graph->mesh(), nullptr);
    EXPECT_EQ(pipeline.frontend_dsg->graph->mesh(), nullptr);
    EXPECT_FALSE(std::filesystem::exists(saved / "dsg_with_mesh.json"));
    EXPECT_FALSE(std::filesystem::exists(saved / "mesh.ply"));
    const auto reconstructed = loadMeshDeltaLog(saved / "mesh_deltas.bin");
    expectMesh(*reconstructed, {0.03f, 0.04f});
    EXPECT_EQ(*reconstructed, *pipeline.backend_dsg->graph->mesh());
    EXPECT_EQ(pipeline.sink_calls, 4u);
    ASSERT_GT(graph->numNodes(), 0u);
  }
}

TEST(MeshFreeFrontend, DetectsWithoutCompression) {
  Pipeline pipeline(false, false);
  pipeline.step(frame(1, 0.01f));
  EXPECT_EQ(pipeline.frontend_dsg->graph->mesh(), nullptr);
  EXPECT_EQ(
      pipeline.frontend_dsg->graph->getLayer(spark_dsg::DsgLayers::OBJECTS).numNodes(),
      1u);
  EXPECT_EQ(pipeline.frontend_dsg->graph->getLayer(spark_dsg::DsgLayers::MESH_PLACES)
                .numNodes(),
            1u);
  EXPECT_FALSE(pipeline.backend_dsg->graph->hasMesh());
}

TEST(MeshFreeFrontend, ArchivePreservesSharedBoundary) {
  for (const bool delta : {false, true}) {
    SCOPED_TRACE(delta);
    Pipeline pipeline(delta);
    // The voxel-based compressor tracks duplicate ownership across source voxels.
    pipeline.step(boundaryFrame(1, true, false, false, !delta));
    ASSERT_EQ(pipeline.backend_dsg->graph->mesh()->numVertices(), 4u);
    ASSERT_EQ(pipeline.backend_dsg->graph->mesh()->numFaces(), 2u);
    pipeline.step(boundaryFrame(2, false, true, false));
    ASSERT_EQ(pipeline.backend_dsg->graph->mesh()->numVertices(), 4u);
    ASSERT_EQ(pipeline.backend_dsg->graph->mesh()->numFaces(), 2u);
    pipeline.step(boundaryFrame(3, false, false, true));
    const auto& mesh = *pipeline.backend_dsg->graph->mesh();
    ASSERT_EQ(mesh.numVertices(), 3u);
    ASSERT_EQ(mesh.numFaces(), 1u);
    const std::set<PointKey> expected{
        key({1.5, 0.03, 0.01}), key({1.6, 0.03, 0.01}), key({1.6, 0.07, 0.01})};
    std::set<PointKey> actual;
    for (const auto& point : mesh.points) {
      actual.insert(key(point));
    }

    EXPECT_EQ(actual, expected);
    auto directory = utils::TempDirectory::system_default("mesh-export-", true);
    const DataDirectory output(directory.path);
    pipeline.frontend.save(&output);
    const auto restored = loadMeshDeltaLog(directory.path / "frontend/mesh_deltas.bin");
    EXPECT_EQ(*restored, mesh);
  }
}

TEST(MeshFreeFrontend, SavesBeforeInputAndContinuesRecording) {
  Pipeline pipeline(false);
  pipeline.frontend.save();
  const auto path = pipeline.context->logs.path("frontend");
  EXPECT_EQ(loadMeshDeltaLog(path / "mesh_deltas.bin")->numVertices(), 0u);
  EXPECT_FALSE(spark_dsg::SceneGraph::load(path / "dsg.json")->hasMesh());
  pipeline.step(frame(1, 0.01f));
  pipeline.frontend.save();
  expectMesh(*loadMeshDeltaLog(path / "mesh_deltas.bin"), {0.01f});
}

TEST(MeshFreeFrontend, RespectsOutputSettingsAcrossRuns) {
  for (const bool record : {false, true}) {
    Pipeline pipeline(false, true, true, record, GraphSaveMode::BINARY);
    pipeline.step(frame(1, 0.01f));
    pipeline.frontend.save();
    const auto path = pipeline.context->logs.path("frontend");
    EXPECT_EQ(std::filesystem::exists(path / "mesh_deltas.bin"), record);
    EXPECT_TRUE(std::filesystem::exists(path / "dsg.sparkdsg"));
    EXPECT_FALSE(std::filesystem::exists(path / "dsg.json"));

    Frontend reused(frontendConfig(false, true, false, GraphSaveMode::NONE),
                    pipeline.context,
                    std::make_shared<SharedDsgInfo>(pipeline.context->config.graph),
                    pipeline.state,
                    nullptr);
    auto destination = utils::TempDirectory::system_default("mesh-disabled-", true);
    const DataDirectory output(destination.path);
    reused.save(&output);
    EXPECT_FALSE(std::filesystem::exists(output.path("frontend") / "dsg.json"));
    EXPECT_FALSE(std::filesystem::exists(output.path("frontend") / "mesh_deltas.bin"));
  }
}

TEST(MeshFreeFrontend, DisabledLoggingDoesNotRecordDeltas) {
  Pipeline pipeline(false, true, false);
  pipeline.step(frame(1, 0.01f));
  const DataDirectory output(pipeline.directory.path);
  pipeline.frontend.save(&output);
  EXPECT_FALSE(std::filesystem::exists(output.path("frontend") / "mesh_deltas.bin"));
}

}  // namespace hydra
