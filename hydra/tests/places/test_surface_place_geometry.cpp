#include <gtest/gtest.h>

#include <limits>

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

  EXPECT_NEAR(surfacePlaceSize(attrs.boundary), 0.75, 1e-6);
}

TEST(SurfacePlaceGeometry, RejectsInvalidEllipseScale) {
  spark_dsg::Place2dNodeAttributes attrs;
  const std::vector<Eigen::Vector3f> samples{
      {-0.75, -0.5, 0}, {0.75, -0.5, 0}, {0.75, 0.5, 0}, {-0.75, 0.5, 0}};
  ASSERT_TRUE(fitSurfacePlace(samples, 1, attrs));
  const auto original = attrs.clone();
  EXPECT_FALSE(fitSurfacePlace(samples, 0, attrs));
  EXPECT_FALSE(fitSurfacePlace(samples, -1, attrs));
  EXPECT_FALSE(fitSurfacePlace(samples, std::numeric_limits<double>::min(), attrs));
  EXPECT_EQ(attrs, *original);
}

TEST(SurfacePlaceGeometry, ConnectsCoincidentFootprints) {
  spark_dsg::Place2dNodeAttributes attrs;
  std::vector<Eigen::Vector3f> samples{
      {-1, -0.5, 0}, {1, -0.5, 0}, {1, 0.5, 0}, {-1, 0.5, 0}};
  for (auto& point : samples) {
    point = Eigen::AngleAxisf(0.4f, Eigen::Vector3f::UnitZ()) * point;
  }

  ASSERT_TRUE(fitSurfacePlace(samples, 1, attrs));
  spark_dsg::EdgeAttributes edge;
  EXPECT_TRUE(shouldAddPlaceConnection(attrs, attrs, 0, 0.5, edge));
  EXPECT_NEAR(edge.weight, std::sqrt(2.0), 1e-6);
}

}  // namespace hydra
