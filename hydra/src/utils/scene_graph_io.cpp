#include "hydra/utils/scene_graph_io.h"

#include <kimera_pgmo/utils/mesh_io.h>

#include "hydra/utils/pgmo_mesh_traits.h"  // IWYU pragma: keep

namespace hydra {

void saveSceneGraph(const spark_dsg::SceneGraph& graph,
                    const std::filesystem::path& directory,
                    GraphSaveMode graph_mode,
                    MeshSaveMode mesh_mode) {
  switch (graph_mode) {
    case GraphSaveMode::NONE:
      break;
    case GraphSaveMode::JSON:
      graph.save(directory / "dsg.json", false);
      break;
    case GraphSaveMode::BINARY:
      graph.save(directory / "dsg.sparkdsg", false);
      break;
    case GraphSaveMode::JSON_WITH_MESH:
      graph.save(directory / "dsg_with_mesh.json");
      break;
    case GraphSaveMode::BINARY_WITH_MESH:
      graph.save(directory / "dsg_with_mesh.sparkdsg");
      break;
    case GraphSaveMode::JSON_BOTH:
      graph.save(directory / "dsg.json", false);
      graph.save(directory / "dsg_with_mesh.json");
      break;
  }

  const auto mesh = graph.mesh();
  if (mesh_mode == MeshSaveMode::NONE || !mesh || mesh->empty()) {
    return;
  }

  kimera_pgmo::WriteMesh(
      directory / "mesh.ply", *mesh, *mesh, mesh_mode == MeshSaveMode::BINARY);
}

}  // namespace hydra
