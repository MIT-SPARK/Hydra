#pragma once

#include <spark_dsg/mesh.h>

namespace hydra {

class ObjectGeometrySampler {
 public:
  struct Config {
    bool enabled = false;
    //! Voxel side length in metres.
    double resolution = 0.05;
  };

  explicit ObjectGeometrySampler(const Config& config);
  bool enabled() const { return config_.enabled; }

  //! Sample face-free geometry at voxel centroids, keeping first-vertex fields.
  void apply(spark_dsg::Mesh& mesh) const;

 private:
  const Config config_;
};

void declare_config(ObjectGeometrySampler::Config& config);

}  // namespace hydra
