#pragma once

#include <spark_dsg/scene_graph.h>

#include <filesystem>

namespace hydra {

enum class GraphSaveMode {
  NONE,
  JSON,
  BINARY,
  JSON_WITH_MESH,
  BINARY_WITH_MESH,
  JSON_BOTH
};

enum class MeshSaveMode { NONE, ASCII, BINARY };

//! Save a graph and optional separate mesh; the caller holds the graph lock.
void saveSceneGraph(const spark_dsg::SceneGraph& graph,
                    const std::filesystem::path& directory,
                    GraphSaveMode graph_mode,
                    MeshSaveMode mesh_mode);

}  // namespace hydra
