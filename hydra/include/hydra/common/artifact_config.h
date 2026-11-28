#pragma once

namespace hydra {

//! Final artifact exports; defaults preserve the regular pipeline's output.
struct ArtifactConfig {
  bool frontend_graph = true;
  bool frontend_mesh = true;
  bool graph_with_mesh = true;
  bool binary_graph = false;
  bool separate_mesh = true;
  bool binary_mesh = false;
  bool deformation_graph = true;
  bool raw_timing = true;
};

void declare_config(ArtifactConfig& config);

}  // namespace hydra
