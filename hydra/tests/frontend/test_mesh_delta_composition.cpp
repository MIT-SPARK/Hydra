#include <gtest/gtest.h>
#include <hydra/active_window/active_window_output.h>
#include <hydra/frontend/delta_mesh_compression.h>
#include <hydra/frontend/mesh_compression.h>
#include <hydra/frontend/mesh_delta_composition.h>

#include <stdexcept>

namespace hydra {
namespace {

void checkSequence(MeshCompressor& compressor) {
  auto data = std::make_shared<InputData>(nullptr);
  data->timestamp_ns = 1;
  ActiveWindowOutput input(data);
  input.setMap(std::make_shared<VolumetricMap>(VolumetricMap::Config{}));
  for (size_t i = 0; i < 65534; ++i) {
    compressor.update(input, nullptr);
  }

  EXPECT_EQ(compressor.update(input, nullptr)->info.sequence_number, 65535u);
  EXPECT_EQ(compressor.update(input, nullptr)->info.sequence_number, 1u);
}

}  // namespace

TEST(MeshDeltaComposition, PreservesEmptyMeshFields) {
  const kimera_pgmo::traits::VertexProperties fields{true, true, true, true};
  const auto first = std::make_shared<kimera_pgmo::MeshDelta>(
      kimera_pgmo::MeshDelta::TrackingInfo::with_remap(1, 0, 0), fields);
  const auto second = std::make_shared<kimera_pgmo::MeshDelta>(
      kimera_pgmo::MeshDelta::TrackingInfo::with_remap(2, 0, 0), fields);
  const auto result = composeMeshDeltas({first, second}, 1);
  EXPECT_EQ(result->getNumVertices(), 0u);
  EXPECT_EQ(result->vertex_properties(), fields);
}

TEST(MeshDeltaComposition, RejectsDifferentMeshFields) {
  const auto first = std::make_shared<kimera_pgmo::MeshDelta>(
      kimera_pgmo::MeshDelta::TrackingInfo::with_remap(1, 0, 0),
      kimera_pgmo::traits::VertexProperties{true, true, true, true});
  const auto second = std::make_shared<kimera_pgmo::MeshDelta>(
      kimera_pgmo::MeshDelta::TrackingInfo::with_remap(2, 0, 0));
  EXPECT_THROW(composeMeshDeltas({first, second}, 1), std::invalid_argument);
}

TEST(MeshCompression, SequenceRolloverSkipsZero) {
  MeshCompression compressor(MeshCompression::Config{});
  checkSequence(compressor);
}

TEST(DeltaMeshCompression, SequenceRolloverSkipsZero) {
  DeltaMeshCompression compressor(DeltaMeshCompression::Config{});
  checkSequence(compressor);
}

}  // namespace hydra
