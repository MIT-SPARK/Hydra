#include <gtest/gtest.h>
#include <hydra/backend/dsg_updater.h>
#include <hydra/backend/updates/update_surface_places_functor.h>
#include <spark_dsg/node_attributes.h>

namespace hydra {

TEST(Update2dPlacesFunctor, UsesOptimizedMesh) {
  using namespace spark_dsg;
  auto output = std::make_shared<SharedDsgInfo>(SharedDsgInfo::Config{});
  SceneGraph::Ptr source = output->graph->empty_like();
  auto mesh = std::make_shared<Mesh>();
  mesh->resizeVertices(4);
  mesh->setPos(0, Mesh::Pos(0, 0, 2));
  mesh->setPos(1, Mesh::Pos(2, 0, 2));
  mesh->setPos(2, Mesh::Pos(2, 2, 2));
  mesh->setPos(3, Mesh::Pos(0, 2, 2));
  output->graph->setMesh(mesh);
  auto attrs = std::make_unique<Place2dNodeAttributes>();
  attrs->position = Eigen::Vector3d(10, 10, 0);
  attrs->mesh_connections = {0, 1, 2, 3};
  attrs->boundary_connections = {0, 1, 2, 3};
  attrs->boundary = std::vector<Eigen::Vector3d>(4, Eigen::Vector3d(10, 10, 0));
  attrs->is_active = true;
  source->emplaceNode(DsgLayers::MESH_PLACES, 0, std::move(attrs));
  DsgUpdater::Config config;
  config.enable_node_merging = false;
  config.correctors.emplace_back("surface_places", Update2dPlacesCorrector::Config{});
  config.update_functors.emplace_back("surface_places",
                                      Update2dPlacesFunctor::Config{});
  DsgUpdater updater(config, source, output);
  auto info = std::make_shared<UpdateInfo>();
  const auto update = updater.correctGraph(10, info);
  const auto& corrected =
      updater.correctedGraph().getNode(0).attributes<Place2dNodeAttributes>();
  EXPECT_TRUE(corrected.ellipse_centroid.isApprox(Eigen::Vector3d(1, 1, 2)));
  updater.reconcileGraph(update);
  const auto& result = output->graph->getNode(0).attributes<Place2dNodeAttributes>();
  EXPECT_TRUE(result.position.isApprox(Eigen::Vector3d(1, 1, 2)));
  ASSERT_EQ(result.boundary.size(), 4u);
  EXPECT_TRUE(result.boundary.front().isApprox(Eigen::Vector3d(0, 0, 2)));
  const auto& original = source->getNode(0).attributes<Place2dNodeAttributes>();
  EXPECT_TRUE(original.position.isApprox(Eigen::Vector3d(10, 10, 0)));
  EXPECT_TRUE(original.boundary.front().isApprox(Eigen::Vector3d(10, 10, 0)));
  EXPECT_FALSE(source->hasMesh());
}

}  // namespace hydra
