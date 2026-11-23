#include <gtest/gtest.h>
#include <kimera_pgmo/utils/mesh_io.h>
#include <spark_dsg/node_attributes.h>

#include <fstream>
#include <map>
#include <set>

#include "hydra/active_window/volumetric_window.h"
#include "hydra/backend/backend_module.h"
#include "hydra/common/hydra_pipeline.h"
#include "hydra/frontend/graph_builder.h"
#include "hydra/utils/pgmo_mesh_traits.h"  // IWYU pragma: keep
#include "hydra/utils/scene_graph_io.h"
#include "hydra/utils/temp_path.h"
#include "hydra/utils/timing_utilities.h"

namespace hydra {
namespace {

SharedDsgInfo::Ptr makeGraph() {
  auto info = std::make_shared<SharedDsgInfo>(SharedDsgInfo::Config{});
  auto attributes = std::make_unique<spark_dsg::NodeAttributes>();
  attributes->position = Eigen::Vector3d(1, 2, 3);
  info->graph->emplaceNode(spark_dsg::DsgLayers::OBJECTS,
                           spark_dsg::NodeSymbol('O', 0),
                           std::move(attributes));
  auto mesh = std::make_shared<spark_dsg::Mesh>();
  mesh->resizeVertices(3);
  mesh->points = {{0, 0, 1}, {1, 0, 1}, {0, 1, 1}};
  mesh->labels = {4, 5, 6};
  mesh->stamps = {10, 20, 30};
  mesh->faces = {{0, 1, 2}};
  info->graph->setMesh(mesh);
  return info;
}

BackendModule::Config backendConfig() {
  BackendModule::Config config;
  config.pgmo.odom_variance = 0.1;
  config.pgmo.lc_variance = 0.1;
  config.pgmo.prior_variance = 0.1;
  config.pgmo.mesh_edge_variance = 0.1;
  config.pgmo.pose_mesh_variance = 0.1;
  return config;
}

}  // namespace

TEST(SceneGraphSaving, GraphModesPreserveNodesAndControlEmbeddedMeshes) {
  const auto temp = utils::TempDirectory::system_default("hydra-exports-", true);
  const auto info = makeGraph();
  const std::map<GraphSaveMode, std::set<std::string>> cases{
      {GraphSaveMode::NONE, {}},
      {GraphSaveMode::JSON, {"dsg.json"}},
      {GraphSaveMode::BINARY, {"dsg.sparkdsg"}},
      {GraphSaveMode::JSON_WITH_MESH, {"dsg_with_mesh.json"}},
      {GraphSaveMode::BINARY_WITH_MESH, {"dsg_with_mesh.sparkdsg"}},
      {GraphSaveMode::JSON_BOTH, {"dsg.json", "dsg_with_mesh.json"}}};
  for (const auto& [mode, expected] : cases) {
    const DataDirectory output(temp / std::to_string(static_cast<int>(mode)));
    saveSceneGraph(*info->graph, output.path(), mode, MeshSaveMode::NONE);
    std::set<std::string> actual;
    for (const auto& entry : std::filesystem::directory_iterator(output.path())) {
      actual.insert(entry.path().filename().string());
    }

    EXPECT_EQ(actual, expected);
    for (const auto& filename : expected) {
      SCOPED_TRACE(filename);
      const auto graph = spark_dsg::SceneGraph::load(output.path() / filename);
      ASSERT_TRUE(graph);
      ASSERT_EQ(graph->numNodes(), 1u);
      EXPECT_EQ(graph->getPosition(spark_dsg::NodeSymbol('O', 0)),
                Eigen::Vector3d(1, 2, 3));
      if (filename.find("with_mesh") == std::string::npos) {
        EXPECT_FALSE(graph->hasMesh());
        continue;
      }

      ASSERT_TRUE(graph->hasMesh());
      EXPECT_EQ(graph->mesh()->numVertices(), 3u);
      EXPECT_EQ(graph->mesh()->points, info->graph->mesh()->points);
      EXPECT_EQ(graph->mesh()->labels, (spark_dsg::Mesh::Labels{4, 5, 6}));
    }
  }
}

TEST(SceneGraphSaving, ModulesOwnIndependentGraphMeshAndDiagnosticSettings) {
  const auto temp = utils::TempDirectory::system_default("hydra-module-exports-", true);
  RunContext::Config run;
  run.log_path = temp / "run";
  run.log_to_file = true;
  const auto context = std::make_shared<RunContext>(run);
  for (const auto variant : {0, 1, 2}) {
    GraphBuilder::Config frontend;
    frontend.enable_mesh_objects = false;
    frontend.save_mesh_deltas = false;
    auto backend = backendConfig();
    if (variant == 1) {
      frontend.save_graph_mode = GraphSaveMode::NONE;
      frontend.save_mesh_deltas = false;
      backend.save_graph_mode = GraphSaveMode::BINARY;
      backend.save_mesh_mode = MeshSaveMode::BINARY;
      backend.save_deformation_graph = false;
    } else if (variant == 2) {
      frontend.save_graph_mode = GraphSaveMode::BINARY;
      frontend.save_mesh_deltas = false;
      backend.save_graph_mode = GraphSaveMode::NONE;
    }

    const auto graph = makeGraph();
    const auto state = std::make_shared<SharedModuleState>();
    const auto frontend_graph = graph->clone();
    frontend_graph->graph->setMesh(nullptr);
    GraphBuilder builder(frontend, context, frontend_graph, state, nullptr);
    BackendModule optimizer(backend, context, graph, state);
    const DataDirectory output(temp / std::to_string(variant));
    builder.save(&output);
    optimizer.save(&output);
    const auto front = output.path("frontend");
    const auto back = output.path("backend");
    EXPECT_EQ(std::filesystem::exists(front / "dsg.json"), variant == 0);
    EXPECT_FALSE(std::filesystem::exists(front / "dsg_with_mesh.json"));
    EXPECT_EQ(std::filesystem::exists(front / "dsg.sparkdsg"), variant == 2);
    EXPECT_FALSE(std::filesystem::exists(front / "mesh.ply"));
    EXPECT_EQ(std::filesystem::exists(back / "dsg.json"), variant == 0);
    EXPECT_EQ(std::filesystem::exists(back / "dsg_with_mesh.json"), variant == 0);
    EXPECT_EQ(std::filesystem::exists(back / "dsg.sparkdsg"), variant == 1);
    EXPECT_EQ(std::filesystem::exists(back / "deformation_graph.json"), variant != 1);
    EXPECT_TRUE(std::filesystem::exists(back / "pgmo_status.csv"));
    EXPECT_TRUE(std::filesystem::exists(back / "loop_closures.csv"));
    spark_dsg::Mesh mesh;
    kimera_pgmo::ReadMesh((back / "mesh.ply").string(), mesh, mesh);
    ASSERT_EQ(mesh.numVertices(), 3u);
    EXPECT_EQ(mesh.points, graph->graph->mesh()->points);
    EXPECT_EQ(mesh.faces, (spark_dsg::Mesh::Faces{{0, 1, 2}}));
    EXPECT_EQ(mesh.labels, (spark_dsg::Mesh::Labels{4, 5, 6}));
    EXPECT_EQ(mesh.stamps, (spark_dsg::Mesh::Timestamps{10, 20, 30}));
    std::ifstream ply(back / "mesh.ply");
    std::string line;
    std::getline(ply, line);
    std::getline(ply, line);
    EXPECT_EQ(line,
              variant == 1 ? "format binary_little_endian 1.0" : "format ascii 1.0");
  }

  EXPECT_TRUE(std::filesystem::exists(context->logs.path() / "hydra.log"));
}

TEST(SceneGraphSaving, PipelineTimingPolicyChangesWhenReusingContextBeforeInput) {
  const auto temp = utils::TempDirectory::system_default("hydra-timing-exports-", true);
  RunContext::Config run;
  run.log_path = temp / "run";
  run.log_to_file = true;
  const auto context = std::make_shared<RunContext>(run);
  for (const auto variant : {0, 1, 2}) {
    GraphBuilder::Config frontend;
    frontend.enable_mesh_objects = false;
    frontend.save_mesh_deltas = false;
    frontend.save_graph_mode = GraphSaveMode::NONE;
    frontend.save_mesh_deltas = false;
    HydraPipeline::Config config;
    config.frontend = frontend;
    config.backend = backendConfig();
    config.save_raw_timing = variant == 1;
    HydraPipeline pipeline(config, context);
    pipeline.init();
    timing::ElapsedTimeRecorder::instance().record(
        "export_test", 1, std::chrono::milliseconds(2));
    const DataDirectory output(temp / std::to_string(variant));
    pipeline.save(&output);
    EXPECT_EQ(std::filesystem::exists(output.path() / "timing"), variant == 1);
    EXPECT_TRUE(std::filesystem::exists(output.path() / "timing_stats.csv"));
    EXPECT_TRUE(std::filesystem::exists(output.path("backend") / "dsg.json"));
    EXPECT_FALSE(std::filesystem::exists(output.path("frontend") / "dsg.json"));
  }

  EXPECT_TRUE(std::filesystem::exists(context->logs.path() / "hydra.log"));
}

}  // namespace hydra
