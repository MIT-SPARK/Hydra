#include <gtest/gtest.h>
#include <hydra/utils/mesh_delta_io.h>
#include <hydra/utils/pgmo_mesh_traits.h>
#include <hydra/utils/temp_path.h>

#include <fstream>
#include <sstream>

namespace hydra {
namespace {

kimera_pgmo::MeshDelta delta(const kimera_pgmo::MeshDelta::TrackingInfo& info =
                                 kimera_pgmo::MeshDelta::TrackingInfo::with_remap(1,
                                                                                  0,
                                                                                  0)) {
  kimera_pgmo::MeshDelta result(info, {true, true, true, true});
  result.timestamp_ns = 42;
  kimera_pgmo::traits::VertexData traits;
  traits.color = {10, 20, 30, 255};
  traits.stamp = 42;
  traits.first_seen_stamp = 40;
  traits.label = 7;
  result.addVertex({1, 2, 3}, traits);
  result.addVertex({2, 2, 3}, traits);
  result.addVertex({1, 3, 3}, traits);
  result.addFace({0, 1, 2});
  return result;
}

}  // namespace

TEST(MeshDeltaIo, PreservesOriginalMeshFields) {
  const auto source = delta();
  std::stringstream stream;
  writeMeshDelta(stream, source);
  const auto restored = readMeshDelta(stream);
  ASSERT_NE(restored, nullptr);
  spark_dsg::Mesh expected(true, true, true, true);
  spark_dsg::Mesh actual(true, true, true, true);
  kimera_pgmo::MeshOffsetInfo expected_offsets;
  kimera_pgmo::MeshOffsetInfo actual_offsets;
  source.updateMesh(expected, expected_offsets);
  restored->updateMesh(actual, actual_offsets);
  ASSERT_EQ(actual.numVertices(), 3u);
  EXPECT_EQ(actual, expected);
  EXPECT_EQ(restored->timestamp_ns, 42u);
  EXPECT_EQ(readMeshDelta(stream), nullptr);
}

TEST(MeshDeltaIo, PreservesEmptyMeshFields) {
  const kimera_pgmo::traits::VertexProperties fields{true, true, true, true};
  const kimera_pgmo::MeshDelta source({}, fields);
  std::stringstream stream;
  writeMeshDelta(stream, source);
  const auto restored = readMeshDelta(stream);
  ASSERT_NE(restored, nullptr);
  EXPECT_EQ(restored->getNumVertices(), 0u);
  EXPECT_EQ(restored->vertex_properties(), fields);
}

TEST(MeshDeltaIo, RejectsTruncatedStream) {
  std::stringstream output;
  writeMeshDelta(output, delta());
  auto bytes = output.str();
  bytes.pop_back();
  std::stringstream truncated(bytes);
  EXPECT_THROW(readMeshDelta(truncated), std::runtime_error);
}

TEST(MeshDeltaIo, FailedSaveAllowsRetryAndAppend) {
  auto directory = utils::TempDirectory::system_default("mesh-log-", true);
  const auto source = directory.path / "source.bin";
  MeshDeltaLog log(directory.path);
  log.append(delta());
  log.save(source);
  const auto missing = directory.path / "missing";
  EXPECT_THROW(log.save(missing / "copy.bin"), std::runtime_error);
  EXPECT_FALSE(std::filesystem::exists(missing));
  const auto copy = directory.path / "copy.bin";
  log.save(copy);
  EXPECT_EQ(loadMeshDeltaLog(copy)->numVertices(), 3u);
  auto next = delta(kimera_pgmo::MeshDelta::TrackingInfo::with_remap(
      2, 3, 1, {{0, 0}, {1, 1}, {2, 2}}));
  next.timestamp_ns = 43;
  log.append(next);
  log.save(copy);
  log.save(source);
  EXPECT_EQ(*loadMeshDeltaLog(copy), *loadMeshDeltaLog(source));
}

}  // namespace hydra
