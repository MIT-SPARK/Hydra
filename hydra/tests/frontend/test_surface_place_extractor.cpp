#include <gtest/gtest.h>
#include <hydra/frontend/surface_place_extractor.h>
#include <hydra/places/2d_places/place_geometry.h>

#include <future>
#include <limits>
#include <mutex>
#include <opencv2/imgproc.hpp>
#include <stdexcept>

#include "frontend/surface_place_extractor_impl.h"

namespace hydra {
namespace {

using Points = std::vector<Eigen::Vector3f>;
using spark_dsg::NodeId;
using spark_dsg::Place2dNodeAttributes;

Points cells(int min_x, int max_x, int min_y, int max_y, float height = 0) {
  Points result;
  for (int x = min_x; x < max_x; ++x) {
    for (int y = min_y; y < max_y; ++y) {
      for (const float dx : {-0.02f, 0.02f}) {
        for (const float dy : {-0.02f, 0.02f}) {
          result.emplace_back(0.1f * x + 0.05f + dx, 0.1f * y + 0.05f + dy, height);
        }
      }
    }
  }

  return result;
}

SurfacePlaceExtractor::Config settings(double bound = 1) {
  SurfacePlaceExtractor::Config config;
  config.pure_final_place_size = bound;
  config.min_final_place_points = 3;
  config.place_overlap_threshold = 0;
  return config;
}

class TestSurfacePlaceExtractor : public SurfacePlaceExtractor {
 public:
  using SurfacePlaceExtractor::SurfacePlaceExtractor;

  void addSink(const Sink::Ptr& sink) { impl_->sinks.push_back(sink); }

  size_t tilesRebuilt() const { return impl_->tiles_rebuilt; }

  size_t cachedPlaces() const {
    size_t result = 0;
    for (const auto& [key, places] : impl_->place_footprints) {
      result += places.size();
    }

    return result;
  }

  bool stateEmpty() const {
    return impl_->active_tiles.empty() && impl_->block_tiles.empty() &&
           impl_->place_footprints.empty() && impl_->place_neighbors.empty() &&
           impl_->dirty_tiles.empty() && impl_->archived_tiles.empty();
  }

  size_t retainedVertices() const {
    size_t result = 0;
    for (const auto& [key, tile] : impl_->active_tiles) {
      result += tile.archived_samples.size();
      for (const auto& [index, samples] : tile.active_blocks) {
        result += samples.size();
      }
    }

    return result;
  }
};

struct Detector {
  explicit Detector(double bound = 1) : Detector(settings(bound)) {}

  explicit Detector(const SurfacePlaceExtractor::Config& config)
      : extractor(config, {1, 2}), dsg(SharedDsgInfo::Config{}) {}

  TestSurfacePlaceExtractor extractor;
  SharedDsgInfo dsg;
  uint64_t timestamp = 0;

  void step(const std::map<int, Points>& blocks,
            const std::vector<int>& archived = {},
            uint32_t label = 1) {
    auto data = std::make_shared<InputData>(nullptr);
    ++timestamp;
    data->timestamp_ns = timestamp;
    ActiveWindowOutput msg(data);
    VolumetricMap::Config config;
    config.voxel_size = 0.1;
    auto map = std::make_shared<VolumetricMap>(config);
    for (const auto& [index, points] : blocks) {
      auto& block = map->getMeshLayer().allocateBlock({index, 0, 0}, true);
      block.resizeVertices(points.size());
      for (size_t i = 0; i < points.size(); ++i) {
        block.setPos(i, points[i]);
        block.setLabel(i, label);
      }
    }

    msg.setMap(map);
    for (const auto index : archived) {
      msg.archived.emplace_back(index, 0, 0);
    }

    FrontendOutput output(timestamp, timestamp);
    extractor.call(msg, dsg, output, nullptr);
  }

  std::map<NodeId, Place2dNodeAttributes> places() const {
    std::map<NodeId, Place2dNodeAttributes> result;
    const auto layer = dsg.graph->findLayer(spark_dsg::DsgLayers::MESH_PLACES);
    if (layer) {
      for (const auto& node : layer->nodes()) {
        result.emplace(node.id, node.attributes<Place2dNodeAttributes>());
      }
    }

    return result;
  }
};

bool covers(const Place2dNodeAttributes& attrs, const Eigen::Vector3f& point) {
  if (std::abs(attrs.position.z() - point.z()) > 0.1) {
    return false;
  }

  std::vector<cv::Point2f> boundary;
  for (const auto& vertex : attrs.boundary) {
    boundary.emplace_back(vertex.x(), vertex.y());
  }

  return cv::pointPolygonTest(boundary, cv::Point2f(point.x(), point.y()), true) >=
         -1e-6;
}

void expectCoverage(const Detector& detector, const Points& points, double bound) {
  const auto places = detector.places();
  ASSERT_FALSE(places.empty());
  for (const auto& [id, attrs] : places) {
    EXPECT_LE(surfacePlaceSize(attrs.boundary), bound);
    EXPECT_FALSE(attrs.points.empty());
    EXPECT_TRUE(attrs.ellipse_matrix_compress.allFinite());
  }

  for (const auto& point : points) {
    bool found = false;
    for (const auto& [id, attrs] : places) {
      found = found || covers(attrs, point);
    }

    EXPECT_TRUE(found) << point.transpose();
  }
}

}  // namespace

TEST(SurfacePlaceExtractor, DefaultDetectsRoomFloor) {
  SurfacePlaceExtractor extractor(SurfacePlaceExtractor::Config{}, {1});
  SharedDsgInfo dsg(SharedDsgInfo::Config{});
  auto data = std::make_shared<InputData>(nullptr);
  data->timestamp_ns = 1;
  ActiveWindowOutput input(data);
  auto map = std::make_shared<VolumetricMap>(VolumetricMap::Config{});
  auto& block = map->getMeshLayer().allocateBlock({0, 0, 0}, true);
  const auto points = cells(0, 15, 0, 15);
  block.resizeVertices(points.size());
  for (size_t i = 0; i < points.size(); ++i) {
    block.setPos(i, points[i]);
    block.setLabel(i, 1);
  }

  input.setMap(map);
  FrontendOutput output(1, 1);
  extractor.call(input, dsg, output, nullptr);
  const auto layer = dsg.graph->findLayer(spark_dsg::DsgLayers::MESH_PLACES);
  ASSERT_NE(layer, nullptr);
  ASSERT_GT(layer->numNodes(), 0u);
  size_t support = 0;
  for (const auto& node : layer->nodes()) {
    const auto& attrs = node.attributes<Place2dNodeAttributes>();
    EXPECT_LE(surfacePlaceSize(attrs.boundary), 3.0);
    ASSERT_TRUE(attrs.num_support_points.has_value());
    support += *attrs.num_support_points;
    EXPECT_EQ(attrs.max_extent, 3.0);
  }

  EXPECT_EQ(support, points.size());
}

TEST(SurfacePlaceExtractor, ArchivesWithoutRefitting) {
  Detector detector;
  detector.step({{0, cells(0, 3, 0, 4)}});
  const auto initial = detector.places();
  ASSERT_EQ(initial.size(), 1u);
  const auto id = initial.begin()->first;
  auto& annotated = detector.dsg.graph->getNode(id).attributes<Place2dNodeAttributes>();
  annotated.semantic_feature = Eigen::Vector2f(1, 2);
  detector.step({}, {0});
  const auto archived = detector.places();
  ASSERT_EQ(archived.size(), 1u);
  EXPECT_FALSE(archived.at(id).is_active);
  EXPECT_TRUE(archived.at(id).semantic_feature.isApprox(Eigen::Vector2f(1, 2)));
  EXPECT_EQ(archived.at(id).boundary, initial.at(id).boundary);
  EXPECT_EQ(archived.at(id).points, initial.at(id).points);
  EXPECT_EQ(archived.at(id).num_support_points, initial.at(id).num_support_points);
  EXPECT_EQ(detector.extractor.tilesRebuilt(), 0u);
  EXPECT_EQ(detector.extractor.retainedVertices(), 0u);
}

TEST(SurfacePlaceExtractor, ConnectsAcrossTileSeams) {
  Detector detector;
  const auto points = cells(3, 11, 0, 5);
  detector.step({{0, points}});
  expectCoverage(detector, points, 1);
  const auto places = detector.places();
  ASSERT_EQ(places.size(), 2u);
  const auto first = places.begin();
  const auto second = std::next(first);
  ASSERT_TRUE(detector.dsg.graph->hasEdge(first->first, second->first));
  const auto& edge = *detector.dsg.graph->getEdge(first->first, second->first).info;
  EXPECT_TRUE(edge.weighted);
  EXPECT_GT(edge.weight, 0);
  EXPECT_FALSE(detector.dsg.graph->hasMesh());
}

TEST(SurfacePlaceExtractor, PreservesConcaveFloorCoverage) {
  for (const bool diagonal : {false, true}) {
    Detector detector(3);
    Points points;
    for (int x = 0; x < 8; ++x) {
      for (int y = 0; y < 8; ++y) {
        const bool occupied =
            diagonal ? std::abs(x - y) <= 1 : (x < 2 || x >= 6 || y < 2);
        if (occupied) {
          const auto square = cells(x, x + 1, y, y + 1);
          points.insert(points.end(), square.begin(), square.end());
        }
      }
    }

    detector.step({{0, points}});
    expectCoverage(detector, points, 3);
    if (!diagonal) {
      for (const auto& [id, attrs] : detector.places()) {
        EXPECT_FALSE(covers(attrs, {0.45, 0.45, 0}));
      }
    }
  }
}

TEST(SurfacePlaceExtractor, SeparatesHeightBands) {
  Detector detector;
  auto points = cells(0, 4, 0, 4, 0.01);
  const auto lower = cells(0, 4, 0, 4, -0.01);
  const auto upper = cells(0, 4, 0, 4, 2);
  points.insert(points.end(), lower.begin(), lower.end());
  points.insert(points.end(), upper.begin(), upper.end());
  detector.step({{0, points}});
  const auto places = detector.places();
  ASSERT_EQ(places.size(), 2u);
  EXPECT_FALSE(detector.dsg.graph->hasEdge(places.begin()->first,
                                           std::next(places.begin())->first));
  expectCoverage(detector, points, 1);
}

TEST(SurfacePlaceExtractor, TracksTileSupportLifecycle) {
  Detector detector;
  detector.step({{0, cells(0, 3, 0, 4)}, {1, cells(3, 6, 0, 4)}});
  const auto initial = detector.places();
  ASSERT_EQ(initial.size(), 1u);
  const auto id = initial.begin()->first;
  detector.step({}, {0});
  ASSERT_EQ(detector.places().size(), 1u);
  EXPECT_TRUE(detector.places().at(id).position.isApprox(initial.at(id).position));
  detector.step({{1, cells(3, 6, 0, 4)}}, {}, 2);
  ASSERT_EQ(detector.places().size(), 2u);
  EXPECT_LT(detector.places().at(id).position.x(), initial.at(id).position.x());
  detector.step({}, {1});
  EXPECT_EQ(detector.extractor.retainedVertices(), 0u);
  for (const auto& [node_id, attrs] : detector.places()) {
    EXPECT_FALSE(attrs.is_active);
    EXPECT_FALSE(attrs.points.empty());
  }

  detector.step({{0, cells(0, 3, 0, 4)}});
  EXPECT_TRUE(detector.places().count(id));
  EXPECT_GT(detector.places().size(), 2u);
}

TEST(SurfacePlaceExtractor, RetiresArchivedInterior) {
  Detector detector;
  detector.step(
      {{0, cells(0, 7, 0, 5)}, {1, cells(8, 14, 0, 5)}, {2, cells(15, 21, 0, 5)}});
  const auto places = detector.places();
  ASSERT_EQ(places.size(), 3u);
  ASSERT_EQ(detector.extractor.cachedPlaces(), 3u);
  const auto left = places.begin()->first;
  const auto middle = std::next(places.begin())->first;
  const auto right = std::next(places.begin(), 2)->first;
  ASSERT_TRUE(detector.dsg.graph->hasEdge(left, middle));
  ASSERT_TRUE(detector.dsg.graph->hasEdge(middle, right));
  ASSERT_FALSE(detector.dsg.graph->hasEdge(left, right));

  detector.step({}, {0});
  EXPECT_EQ(detector.extractor.cachedPlaces(), 3u);
  detector.step({}, {1});
  EXPECT_EQ(detector.extractor.cachedPlaces(), 2u);
  detector.step({}, {2});
  EXPECT_TRUE(detector.extractor.stateEmpty());
  EXPECT_EQ(detector.places().size(), 3u);
  EXPECT_TRUE(detector.dsg.graph->hasEdge(left, middle));
  EXPECT_TRUE(detector.dsg.graph->hasEdge(middle, right));
}

TEST(SurfacePlaceExtractor, RebuildsChangedTilesOnly) {
  Detector detector;
  std::map<int, Points> blocks;
  for (int i = 0; i < 30; ++i) {
    blocks.emplace(i, cells(20 * i, 20 * i + 3, 0, 3));
  }

  detector.step(blocks);
  const auto before = detector.places().size();
  ASSERT_GE(before, 30u);
  detector.step({{0, cells(0, 3, 0, 3)}});
  EXPECT_EQ(detector.extractor.tilesRebuilt(), 1u);
  EXPECT_EQ(detector.places().size(), before);
  detector.step({{0, {}}});
  EXPECT_EQ(detector.places().size(), before - 1);
  detector.step({});
  EXPECT_EQ(detector.extractor.tilesRebuilt(), 0u);
}

TEST(SurfacePlaceExtractor, PreservesThinSeamSupport) {
  Detector detector;
  const Points points{
      {0.701, 0.33, 0}, {0.721, 0.33, 0}, {0.721, 0.37, 0}, {0.701, 0.37, 0}};
  detector.step({{0, points}});
  expectCoverage(detector, points, 1);
  EXPECT_EQ(detector.places().size(), 2u);
}

TEST(SurfacePlaceExtractor, NegativeTilesRetainCoverage) {
  Detector detector;
  const auto points = cells(-11, -3, -5, 0);
  detector.step({{-1, points}});
  expectCoverage(detector, points, 1);
}

TEST(SurfacePlaceExtractor, ObservesAndArchivesOnce) {
  Detector detector;
  const auto points = cells(0, 3, 0, 4);
  detector.step({{0, points}}, {0});
  const auto places = detector.places();
  ASSERT_EQ(places.size(), 1u);
  EXPECT_FALSE(places.begin()->second.is_active);
  EXPECT_EQ(places.begin()->second.points.size(), points.size());
  EXPECT_EQ(detector.extractor.tilesRebuilt(), 1u);
  EXPECT_TRUE(detector.extractor.stateEmpty());
}

TEST(SurfacePlaceExtractor, PublishesAfterGraphUpdates) {
  Detector detector;
  size_t calls = 0;
  detector.extractor.addSink(SurfacePlaceExtractor::Sink::fromCallback(
      [&](uint64_t stamp, const spark_dsg::SceneGraph& graph) {
        ++calls;
        EXPECT_EQ(stamp, detector.timestamp);
        EXPECT_TRUE(graph.hasNode(1000));
        EXPECT_GT(graph.getLayer(spark_dsg::DsgLayers::MESH_PLACES).numNodes(), 0u);
        EXPECT_TRUE(std::async(std::launch::async, [&] {
                      std::unique_lock lock(detector.dsg.mutex, std::try_to_lock);
                      return lock.owns_lock();
                    }).get());
      }));
  detector.step({{0, cells(0, 3, 0, 4)}});
  EXPECT_EQ(calls, 0u);
  detector.dsg.graph->emplaceNode(spark_dsg::DsgLayers::PLACES,
                                  1000,
                                  std::make_unique<spark_dsg::PlaceNodeAttributes>());
  FrontendOutput output(detector.timestamp, detector.timestamp);
  detector.extractor.callPostUpdate(detector.dsg, output);
  EXPECT_EQ(calls, 1u);
}

TEST(SurfacePlaceExtractor, PreservesSupportOnInvalidInput) {
  Detector detector;
  detector.step({{0, cells(0, 3, 0, 4)}});
  const auto initial = detector.places();
  ASSERT_EQ(initial.size(), 1u);
  const auto retained = detector.extractor.retainedVertices();
  const Points invalid{{std::numeric_limits<float>::max(), 0, 0}};
  EXPECT_THROW(detector.step({{0, invalid}}), std::invalid_argument);
  detector.step({});
  EXPECT_EQ(detector.extractor.retainedVertices(), retained);
  EXPECT_EQ(detector.places().begin()->first, initial.begin()->first);
  EXPECT_EQ(detector.places().begin()->second.points, initial.begin()->second.points);
}

TEST(SurfacePlaceExtractor, ConnectsInflatedRotatedFootprints) {
  auto config = settings(std::sqrt(2.0) / 16);
  // The second footprint is 32 tiles away; the previous search checked only 31.
  config.connection_ellipse_scale_factor = 21;
  Detector detector(config);
  constexpr float min = 1.0f / 4096;
  constexpr float max = 1.0f / 16 - min;
  detector.step({{0, {{min, min, 0}, {max, min, 0}, {min, max, 0}}},
                 {1, {{2 + min, min, 0}, {2 + max, min, 0}, {2 + max, max, 0}}}});
  const auto places = detector.places();
  ASSERT_EQ(places.size(), 2u);
  const auto first = places.begin();
  const auto second = std::next(first);
  spark_dsg::EdgeAttributes edge;
  ASSERT_TRUE(shouldAddPlaceConnection(first->second, second->second, 0, 0.5, edge));
  EXPECT_TRUE(detector.dsg.graph->hasEdge(first->first, second->first));
}

}  // namespace hydra
