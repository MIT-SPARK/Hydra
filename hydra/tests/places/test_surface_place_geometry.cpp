#include <gtest/gtest.h>

#include "hydra/places/2d_places/place_geometry.h"

namespace hydra {

TEST(SurfacePlaceGeometry, PreservesFailedFit) {
  spark_dsg::Place2dNodeAttributes attrs;
  const std::vector<Eigen::Vector3f> samples{
      {-0.75, -0.5, 0}, {0.75, -0.5, 0}, {0.75, 0.5, 0}, {-0.75, 0.5, 0}};
  ASSERT_TRUE(fitSurfacePlace(samples, 1, attrs));
  attrs.points = samples;
  const auto original = attrs.clone();
  EXPECT_FALSE(fitSurfacePlace({{0, 0, 0}, {1, 0, 0}, {2, 0, 0}}, 1, attrs));
  EXPECT_EQ(attrs, *original);
  EXPECT_FALSE(clipSurfacePlace({10, 10}, {11, 11}, 1, attrs));
  EXPECT_EQ(attrs, *original);
}

TEST(SurfacePlaceGeometry, KeepsClippedFootprint) {
  spark_dsg::Place2dNodeAttributes attrs;
  const std::vector<Eigen::Vector3f> samples{
      {-0.75, -0.5, 0}, {0.75, -0.5, 0}, {0.75, 0.5, 0}, {-0.75, 0.5, 0}};
  ASSERT_TRUE(fitSurfacePlace(samples, 1, attrs));
  attrs.points = samples;
  ASSERT_TRUE(clipSurfacePlace({0, 0}, {1, 1}, 1, attrs));
  EXPECT_EQ(attrs.points, samples);
  for (const auto& point : attrs.boundary) {
    EXPECT_GE(point.x(), 0);
    EXPECT_GE(point.y(), 0);
  }

  const auto boundary = attrs.boundary;
  std::vector<Eigen::Vector3f> points;
  for (const auto& point : boundary) {
    points.push_back(point.cast<float>());
  }

  ASSERT_TRUE(fitSurfacePlace(points, 1, attrs, false));
  EXPECT_EQ(attrs.points, samples);
  EXPECT_NEAR(surfacePlaceSize(attrs.boundary), 0.75, 1e-6);
}

}  // namespace hydra
