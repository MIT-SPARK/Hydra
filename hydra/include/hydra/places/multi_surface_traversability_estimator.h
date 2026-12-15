#pragma once

#include "hydra/places/traversability_estimator.h"

namespace hydra::places {

//! Estimate support and clearance without collapsing vertically overlapping floors.
class MultiSurfaceTraversabilityEstimator : public TraversabilityEstimator {
 public:
  struct Config : TraversabilityEstimator::Config {
    float min_weight = 0.1f;
    float clearance_m = 1.2f;
    //! Minimum height above support checked for clearance [m].
    float clearance_start_m = 0.2f;
    float clearance_radius_m = 0.0f;
    float min_clearance_fraction = 0.5f;
  };

  MultiSurfaceTraversabilityEstimator(const Config& config,
                                      const RobotConfig& /* robot */);

  void updateTraversability(const ActiveWindowOutput& msg,
                            TraversabilityLayer& layer) override;

  const Config config;

 private:
  std::unique_ptr<TsdfLayer> tsdf_;
  std::vector<Point> clearance_offsets_;

  std::optional<bool> checkClearance(const Point& surface) const;
  void updateTsdf(const ActiveWindowOutput& msg);
  void refreshSurfaces(TraversabilityLayer& layer) const;
  void extractSurfaces(TraversabilityLayer& layer) const;
};

void declare_config(MultiSurfaceTraversabilityEstimator::Config& config);

}  // namespace hydra::places
