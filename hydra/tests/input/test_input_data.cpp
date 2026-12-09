#include <gtest/gtest.h>

#include <memory>

#include "hydra/input/camera.h"
#include "hydra/input/input_data.h"

namespace hydra {

TEST(InputData, FinalizeTransformsProvidedVerticesAcrossAllRows) {
  Camera::Config camera;
  camera.width = 128;
  camera.height = 129;
  camera.fx = 64;
  camera.fy = 64;
  camera.cx = 64;
  camera.cy = 64;
  camera.min_range = 0.1f;
  camera.max_range = 5;
  camera.extrinsics = ParamSensorExtrinsics::Config{};
  InputData input(std::make_shared<Camera>(camera, "camera"));
  cv::Mat storage(129, 130, CV_32FC3, cv::Scalar(-10, -20, -30));
  input.vertex_map = storage(cv::Rect(1, 0, 128, 129));
  input.points_in_world_frame = false;
  input.world_T_body.translation() = Eigen::Vector3d(1, 2, 3);
  input.world_T_body.linear() << 0, -1, 0, 1, 0, 0, 0, 0, 1;
  for (int row = 0; row < input.vertex_map.rows; ++row) {
    for (int col = 0; col < input.vertex_map.cols; ++col) {
      input.vertex_map.at<InputData::VertexType>(row, col) = {
          0.01f * col, 0.01f * row, 1.0f};
    }
  }

  ASSERT_TRUE(input.finalize(true, false));
  EXPECT_TRUE(input.points_in_world_frame);
  for (int row = 0; row < input.vertex_map.rows; ++row) {
    EXPECT_EQ(storage.at<InputData::VertexType>(row, 0), (cv::Vec3f{-10, -20, -30}));
    EXPECT_EQ(storage.at<InputData::VertexType>(row, 129), (cv::Vec3f{-10, -20, -30}));
    for (int col = 0; col < input.vertex_map.cols; ++col) {
      const auto actual = input.vertex_map.at<InputData::VertexType>(row, col);
      EXPECT_NEAR(actual[0], 1.0f - 0.01f * row, 1.0e-5f);
      EXPECT_NEAR(actual[1], 2.0f + 0.01f * col, 1.0e-5f);
      EXPECT_FLOAT_EQ(actual[2], 4.0f);
    }
  }
}

}  // namespace hydra
