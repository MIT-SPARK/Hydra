#include <gtest/gtest.h>

#include "hydra/active_window/volumetric_window.h"

namespace hydra {

TEST(VolumetricWindow, SpatialBoundClassificationCorrect) {
  SpatialWindowChecker window(SpatialWindowChecker::Config{2.0});
  auto pose = Eigen::Isometry3d::Identity();
  pose.translation().x() = 10;

  // inside window
  EXPECT_EQ(window.classifyBounds(0, pose, {9.5, -0.5, -0.5}, {10.5, 0.5, 0.5}),
            VolumetricWindow::State::ALL_IN);

  // outside window
  EXPECT_EQ(window.classifyBounds(0, pose, {13, -0.5, -0.5}, {14, 0.5, 0.5}),
            VolumetricWindow::State::ALL_OUT);

  // split boundary is mixed
  const Eigen::Vector3d lower(11, -1, -1);
  const Eigen::Vector3d upper(12, 1, 1);
  EXPECT_TRUE(window.inBounds(0, pose, 0, lower));
  EXPECT_FALSE(window.inBounds(0, pose, 0, upper));
  EXPECT_EQ(window.classifyBounds(0, pose, lower, upper),
            VolumetricWindow::State::MIXED);

  // exact boundary is included
  EXPECT_EQ(window.classifyBounds(0, pose, {12, 0, 0}, {12, 0, 0}),
            VolumetricWindow::State::ALL_IN);
}

TEST(VolumetricWindow, TemporalBoundClassificationCorrect) {
  TemporalWindowChecker window(TemporalWindowChecker::Config{});
  EXPECT_EQ(window.classifyBounds(
                10, Eigen::Isometry3d::Identity(), {-0.5, -0.5, -0.5}, {0.5, 0.5, 0.5}),
            VolumetricWindow::State::UNKOWN);
}

}  // namespace hydra
