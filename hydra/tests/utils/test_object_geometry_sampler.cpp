#include <gtest/gtest.h>

#include <limits>

#include "hydra/utils/object_geometry_sampler.h"

namespace hydra {

TEST(ObjectGeometrySampler, ZeroResolutionPreservesGeometry) {
  ObjectGeometrySampler sampler({0.0});
  spark_dsg::Mesh mesh(false, false, false, false);
  mesh.points = {{0.01, 0.02, 0.03}, {0.03, 0.04, 0.05}};
  const auto original = mesh;
  sampler.apply(mesh);
  EXPECT_EQ(mesh, original);
}

TEST(ObjectGeometrySampler, AveragesCellsPreservingFields) {
  ObjectGeometrySampler sampler({0.1});
  spark_dsg::Mesh mesh(true, true, true, true);
  mesh.resizeVertices(3);
  mesh.setPos(0, {0.01, 0.02, 0.03});
  mesh.setPos(1, {0.03, 0.04, 0.05});
  mesh.setPos(2, {-0.01, 0.02, 0.03});
  for (size_t i = 0; i < 3; ++i) {
    mesh.setColor(i, spark_dsg::Color(i, 2, 3));
    mesh.setTimestamp(i, 10 + i);
    mesh.setFirstSeenTimestamp(i, 5 + i);
    mesh.setLabel(i, 20 + i);
  }

  sampler.apply(mesh);
  ASSERT_EQ(mesh.numVertices(), 2u);
  EXPECT_TRUE(mesh.pos(0).isApprox(Eigen::Vector3f(0.02, 0.03, 0.04)));
  EXPECT_TRUE(mesh.pos(1).isApprox(Eigen::Vector3f(-0.01, 0.02, 0.03)));
  EXPECT_EQ(mesh.color(0), spark_dsg::Color(0, 2, 3));
  EXPECT_EQ(mesh.color(1), spark_dsg::Color(2, 2, 3));
  EXPECT_EQ(mesh.timestamp(0), 10u);
  EXPECT_EQ(mesh.firstSeenTimestamp(0), 5u);
  EXPECT_EQ(mesh.label(0), 20u);
}

TEST(ObjectGeometrySampler, RejectsOverflowWithoutMutation) {
  ObjectGeometrySampler sampler({0.1});
  spark_dsg::Mesh mesh(false, false, false, false);
  mesh.points = {{0, 0, 0}, {std::numeric_limits<float>::max(), 0, 0}};
  const auto original = mesh;
  EXPECT_THROW(sampler.apply(mesh), std::invalid_argument);
  EXPECT_EQ(mesh, original);
}

}  // namespace hydra
