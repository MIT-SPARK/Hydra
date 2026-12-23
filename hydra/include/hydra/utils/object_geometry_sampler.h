#pragma once

#include <spark_dsg/mesh.h>

namespace hydra {

class ObjectGeometrySampler {
 public:
  struct Config {
    //! Voxel side length in metres; zero disables sampling.
    double resolution = 0.0;
  };

  explicit ObjectGeometrySampler(const Config& config);

  //! Sample face-free geometry at voxel centroids, keeping first-vertex fields.
  void apply(spark_dsg::Mesh& mesh) const;

 private:
  const Config config_;
};

void declare_config(ObjectGeometrySampler::Config& config);

}  // namespace hydra
