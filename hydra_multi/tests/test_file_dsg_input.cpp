#include <gtest/gtest.h>
#include <hydra/common/shared_dsg_info.h>
#include <hydra/utils/mesh_delta_io.h>
#include <hydra/utils/temp_path.h>
#include <hydra_multi/input/file_dsg_input.h>
#include <hydra_multi/interface/interface_state.h>

#include <filesystem>

namespace hydra_multi {
TEST(FileDsgInput, LoadsOriginalMeshGeometry) {
  for (const bool legacy : {false, true}) {
    SCOPED_TRACE(legacy);
    auto directory = hydra::utils::TempDirectory::system_default("fusion-mesh-", true);
    hydra::SharedDsgInfo dsg(hydra::SharedDsgInfo::Config{});
    auto mesh = std::make_shared<spark_dsg::Mesh>(true, true, true, true);
    mesh->resizeVertices(3);
    mesh->setPos(0, {1, 2, 3});
    mesh->setPos(1, {2, 2, 3});
    mesh->setPos(2, {1, 3, 3});
    mesh->faces = {{0, 1, 2}};
    for (size_t i = 0; i < 3; ++i) {
      mesh->setTimestamp(i, 42);
      mesh->setFirstSeenTimestamp(i, 40);
      mesh->setLabel(i, 7);
      mesh->setColor(i, spark_dsg::Color(10, 20, 30));
    }

    const auto graph_path =
        directory.path / (legacy ? "dsg_with_mesh.json" : "dsg.json");
    if (legacy) {
      dsg.graph->setMesh(mesh);
      dsg.graph->save(graph_path);
    } else {
      dsg.graph->save(graph_path, false);
      kimera_pgmo::MeshDelta delta(kimera_pgmo::MeshDelta::TrackingInfo{},
                                   {true, true, true, true});
      delta.timestamp_ns = 42;
      for (size_t i = 0; i < 3; ++i) {
        kimera_pgmo::traits::VertexData traits;
        traits.color = {10, 20, 30, 255};
        traits.label = 7;
        traits.stamp = 42;
        traits.first_seen_stamp = 40;
        delta.addVertex(mesh->pos(i), traits);
      }

      delta.addFace({0, 1, 2});
      hydra::MeshDeltaLog log(directory.path);
      log.append(delta);
      log.save(directory.path / "mesh_deltas.bin");
    }

    auto state = std::make_shared<UnitInterfaceState>();
    FileDsgInput input(FileDsgInput::Config{graph_path.string()}, state, "test", 0);
    input.init();
    ASSERT_NE(state->dsg_->mesh(), nullptr);
    ASSERT_EQ(state->mesh_data_->mesh->numVertices(), 3u);
    ASSERT_EQ(state->mesh_data_->mesh->numFaces(), 1u);
    ASSERT_EQ(state->mesh_data_->original.size(), 3u);
    for (size_t i = 0; i < 3; ++i) {
      EXPECT_TRUE(state->mesh_data_->original[i].pos.isApprox(mesh->pos(i)));
      EXPECT_EQ(state->mesh_data_->original[i].stamp_ns, 42u);
      EXPECT_EQ(state->mesh_data_->mesh->label(i), 7u);
    }

    EXPECT_EQ(state->mesh_data_->mesh, state->dsg_->mesh());
  }
}

}  // namespace hydra_multi
