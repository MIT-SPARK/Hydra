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

  size_t regionsRebuilt() const { return impl_->regions_rebuilt; }

  size_t cachedPlaces() const { return impl_->regions.size(); }

  bool stateEmpty() const {
    return impl_->columns.empty() && impl_->block_columns.empty() &&
           impl_->cells.empty() && impl_->regions.empty() &&
           impl_->support_index.empty() && impl_->footprint_bins.empty() &&
           impl_->place_neighbors.empty();
  }

  size_t retainedVertices() const {
    size_t result = 0;
    for (const auto& [key, column] : impl_->columns) {
      result += column.archived_samples.size();
      for (const auto& [index, samples] : column.active_blocks) {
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
    EXPECT_LE(surfacePlaceSize(attrs.boundary), static_cast<float>(bound));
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
  EXPECT_EQ(detector.extractor.regionsRebuilt(), 0u);
  EXPECT_EQ(detector.extractor.retainedVertices(), 0u);
}

TEST(SurfacePlaceExtractor, ConnectsBoundedRegions) {
  Detector detector;
  const auto points = cells(3, 20, 0, 5);
  detector.step({{0, points}});
  expectCoverage(detector, points, 1);
  const auto places = detector.places();
  ASSERT_EQ(places.size(), 2u);
  const auto first = places.begin();
  const auto second = std::next(first);
  ASSERT_TRUE(detector.dsg.graph->hasEdge(first->first, second->first));
  const auto& edge = *detector.dsg.graph->getEdge(first->first, second->first).info;
  EXPECT_TRUE(edge.weighted);
  spark_dsg::EdgeAttributes expected;
  ASSERT_TRUE(
      shouldAddPlaceConnection(first->second, second->second, 0, 0.5, expected));
  EXPECT_DOUBLE_EQ(edge.weight, expected.weight);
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

TEST(SurfacePlaceExtractor, TracksRegionSupportLifecycle) {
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

TEST(SurfacePlaceExtractor, RepairsLocalRegions) {
  Detector detector;
  std::map<int, Points> blocks;
  for (int i = 0; i < 30; ++i) {
    blocks.emplace(i, cells(20 * i, 20 * i + 3, 0, 3));
  }

  detector.step(blocks);
  const auto before = detector.places().size();
  ASSERT_GE(before, 30u);
  detector.step({{0, cells(0, 3, 0, 3)}});
  EXPECT_EQ(detector.extractor.regionsRebuilt(), 1u);
  EXPECT_EQ(detector.places().size(), before);
  detector.step({{0, {}}});
  EXPECT_EQ(detector.places().size(), before - 1);
  detector.step({});
  EXPECT_EQ(detector.extractor.regionsRebuilt(), 0u);
}

TEST(SurfacePlaceExtractor, KeepsThinCellSupport) {
  Detector detector;
  const Points points{
      {0.701, 0.33, 0}, {0.721, 0.33, 0}, {0.721, 0.37, 0}, {0.701, 0.37, 0}};
  detector.step({{0, points}});
  expectCoverage(detector, points, 1);
  EXPECT_EQ(detector.places().size(), 1u);
}

TEST(SurfacePlaceExtractor, NegativeCoordinatesRetainCoverage) {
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

TEST(SurfacePlaceExtractor, ConnectsInflatedFootprints) {
  auto config = settings(0.1);
  config.connection_ellipse_scale_factor = 32;
  config.cell_size = 1.0 / 256;
  Detector detector(config);
  Points first;
  Points second;
  for (int x = 0; x < 16; ++x) {
    for (int y = 0; y < 16; ++y) {
      first.emplace_back((x + 0.5f) / 256, (y + 0.5f) / 256, 0);
      second.push_back(first.back() + Eigen::Vector3f(2, 0, 0));
    }
  }

  detector.step({{0, first}, {1, second}});
  const auto places = detector.places();
  ASSERT_EQ(places.size(), 2u);
  EXPECT_TRUE(detector.dsg.graph->hasEdge(places.begin()->first,
                                          std::next(places.begin())->first));
}

TEST(SurfacePlaceExtractor, GrowsSparseDiagonal) {
  auto config = settings(1);
  config.min_final_place_points = 10;
  Detector detector(config);
  Points points;
  for (int x = 0; x < 20; ++x) {
    for (int y = 0; y < 20; ++y) {
      if (std::abs(x - y) <= 1) {
        points.emplace_back(0.1f * x + 0.05f, 0.1f * y + 0.05f, 0);
      }
    }
  }

  detector.step({{0, points}});
  expectCoverage(detector, points, 1);
  const auto places = detector.places();
  ASSERT_GT(places.size(), 1u);
  std::set<NodeId> reached{places.begin()->first};
  std::vector<NodeId> frontier{places.begin()->first};
  while (!frontier.empty()) {
    const auto id = frontier.back();
    frontier.pop_back();
    for (const auto neighbor : detector.dsg.graph->getNode(id).siblings()) {
      if (reached.insert(neighbor).second) {
        frontier.push_back(neighbor);
      }
    }
  }

  EXPECT_EQ(reached.size(), places.size());
}

TEST(SurfacePlaceExtractor, ChecksShapeAfterGrowth) {
  auto config = settings();
  config.min_shape_coverage = 0.95;
  Detector detector(config);
  // Three cells form an L with insufficient hull coverage; the fourth fills it.
  const auto points = cells(0, 2, 0, 2);
  detector.step({{0, points}});
  const auto places = detector.places();
  ASSERT_EQ(places.size(), 1u);
  EXPECT_EQ(places.begin()->second.points.size(), points.size());
  expectCoverage(detector, points, 1);
}

TEST(SurfacePlaceExtractor, SplitsRemovedBridge) {
  Detector detector(3);
  detector.step(
      {{0, cells(0, 3, 0, 3)}, {1, cells(3, 6, 0, 3)}, {2, cells(6, 9, 0, 3)}});
  ASSERT_EQ(detector.places().size(), 1u);
  detector.step({{1, {}}});
  const auto places = detector.places();
  ASSERT_EQ(places.size(), 2u);
  EXPECT_FALSE(detector.dsg.graph->hasEdge(places.begin()->first,
                                           std::next(places.begin())->first));
  expectCoverage(detector, cells(0, 3, 0, 3), 3);
  expectCoverage(detector, cells(6, 9, 0, 3), 3);
}

TEST(SurfacePlaceExtractor, IncorporatesSparseSupport) {
  auto config = settings();
  config.min_final_place_points = 10;
  Detector detector(config);
  Points first;
  for (int x = 0; x < 9; ++x) {
    first.emplace_back(0.1f * x + 0.05f, 0.05f, 0);
  }

  const Points second{{0.95, 0.05, 0}};
  detector.step({{0, first}});
  ASSERT_TRUE(detector.places().empty());
  detector.step({{1, second}});
  ASSERT_EQ(detector.places().size(), 1u);
  EXPECT_EQ(detector.places().begin()->second.points.size(), 10u);
  expectCoverage(detector, first, 1);
  expectCoverage(detector, second, 1);
}

TEST(SurfacePlaceExtractor, ArchivesOneHeightBand) {
  Detector detector;
  const auto lower = cells(0, 4, 0, 4);
  const auto upper = cells(0, 4, 0, 4, 2);
  detector.step({{0, lower}, {1, upper}});
  detector.step({}, {0});
  EXPECT_EQ(detector.extractor.retainedVertices(), upper.size());
  detector.step({{1, upper}});
  const auto places = detector.places();
  ASSERT_EQ(places.size(), 2u);
  for (const auto& [id, attrs] : places) {
    EXPECT_EQ(attrs.is_active, attrs.position.z() > 1);
    EXPECT_EQ(attrs.points.size(), upper.size());
  }
}

TEST(SurfacePlaceExtractor, TranslatesBoundedRegions) {
  Detector detector;
  auto points = cells(0, 10, 0, 10);
  for (auto& point : points) {
    point += Eigen::Vector3f(100.3, 200.7, 0);
  }

  detector.step({{0, points}});
  ASSERT_EQ(detector.places().size(), 1u);
  expectCoverage(detector, points, 1);
}

TEST(SurfacePlaceExtractor, FitsSingleCell) {
  Detector detector(0.1);
  const auto points = cells(0, 1, 0, 1);
  detector.step({{0, points}});
  ASSERT_EQ(detector.places().size(), 1u);
  expectCoverage(detector, points, 0.1);
}

TEST(SurfacePlaceExtractor, ReleasesRejectedArchive) {
  auto config = settings();
  config.min_final_place_points = 10;
  Detector detector(config);
  Points archived;
  for (int x = 0; x < 9; ++x) {
    archived.emplace_back(0.1f * x + 0.05f, 0.05f, 0);
  }

  detector.step({{0, archived}, {1, {{0.95f, 0.05f, 0}}}});
  ASSERT_EQ(detector.places().size(), 1u);
  detector.step({}, {0});
  detector.step({{1, {}}});
  EXPECT_TRUE(detector.places().empty());
  EXPECT_EQ(detector.extractor.retainedVertices(), 0u);
  EXPECT_TRUE(detector.extractor.stateEmpty());
}

TEST(SurfacePlaceExtractor, UpdatesWeightedCentroid) {
  Detector detector;
  Points dense;
  for (int i = 2; i < 10; ++i) {
    dense.emplace_back(0.01f * i, 0.05f, 0.001f * i);
  }

  detector.step({{0, dense}, {1, {{0.15f, 0.05f, 0.015f}, {0.25f, 0.05f, 0.025f}}}});
  auto places = detector.places();
  ASSERT_EQ(places.size(), 1u);
  const auto id = places.begin()->first;
  EXPECT_TRUE(
      places.at(id).position.isApprox(Eigen::Vector3d(0.084, 0.05, 0.0084), 1e-6));
  EXPECT_EQ(places.at(id).num_support_points, 10u);
  detector.step({{0, {{0.05f, 0.05f, 0.005f}}}});
  places = detector.places();
  ASSERT_EQ(places.size(), 1u);
  ASSERT_TRUE(places.count(id));
  EXPECT_TRUE(
      places.at(id).position.isApprox(Eigen::Vector3d(0.15, 0.05, 0.015), 1e-6));
  EXPECT_EQ(places.at(id).num_support_points, 3u);
}

}  // namespace hydra
