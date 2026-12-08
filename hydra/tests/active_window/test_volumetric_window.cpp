#include <gtest/gtest.h>

#include "hydra/active_window/volumetric_window.h"

namespace hydra {

TEST(VolumetricWindow, SpatialBoundsEntirelyInsideAreAccepted) {
  SpatialWindowChecker window(SpatialWindowChecker::Config{2.0});
  auto pose = Eigen::Isometry3d::Identity();
  pose.translation().x() = 10;
  EXPECT_EQ(window.classifyBounds(0, pose, {9.5, -0.5, -0.5}, {10.5, 0.5, 0.5}),
            std::optional<bool>(true));
}

TEST(VolumetricWindow, SpatialBoundsEntirelyOutsideAreRejected) {
  SpatialWindowChecker window(SpatialWindowChecker::Config{2.0});
  auto pose = Eigen::Isometry3d::Identity();
  pose.translation().x() = 10;
  EXPECT_EQ(window.classifyBounds(0, pose, {13, -0.5, -0.5}, {14, 0.5, 0.5}),
            std::optional<bool>(false));
}

TEST(VolumetricWindow, CrossingSpatialBoundsRequireIndividualChecks) {
  SpatialWindowChecker window(SpatialWindowChecker::Config{2.0});
  auto pose = Eigen::Isometry3d::Identity();
  pose.translation().x() = 10;
  const Eigen::Vector3d lower(11, -1, -1);
  const Eigen::Vector3d upper(12, 1, 1);
  EXPECT_TRUE(window.inBounds(0, pose, 0, lower));
  EXPECT_FALSE(window.inBounds(0, pose, 0, upper));
  EXPECT_FALSE(window.classifyBounds(0, pose, lower, upper).has_value());
}

TEST(VolumetricWindow, SpatialBoundaryIsIncluded) {
  SpatialWindowChecker window(SpatialWindowChecker::Config{2.0});
  const auto pose = Eigen::Isometry3d::Identity();
  EXPECT_EQ(window.classifyBounds(0, pose, {2, 0, 0}, {2, 0, 0}),
            std::optional<bool>(true));
}

TEST(VolumetricWindow, TemporalBoundsRequireIndividualObservationTimes) {
  TemporalWindowChecker window(TemporalWindowChecker::Config{});
  EXPECT_FALSE(window
                   .classifyBounds(10'000'000'000,
                                   Eigen::Isometry3d::Identity(),
                                   {-0.5, -0.5, -0.5},
                                   {0.5, 0.5, 0.5})
                   .has_value());
}

}  // namespace hydra
