#pragma once

#include <kimera_pgmo/mesh_delta.h>
#include <spark_dsg/mesh.h>

#include <filesystem>
#include <istream>
#include <ostream>

namespace hydra {

void writeMeshDelta(std::ostream& output, const kimera_pgmo::MeshDelta& delta);
kimera_pgmo::MeshDelta::Ptr readMeshDelta(std::istream& input);
spark_dsg::Mesh::Ptr loadMeshDeltaLog(const std::filesystem::path& path);

// Record ordered deltas on disk without retaining them in frontend memory.
class MeshDeltaLog {
 public:
  //! Start a separate recording in an existing run directory.
  explicit MeshDeltaLog(const std::filesystem::path& directory);
  ~MeshDeltaLog();
  void append(const kimera_pgmo::MeshDelta& delta);
  void save(const std::filesystem::path& path) const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace hydra
