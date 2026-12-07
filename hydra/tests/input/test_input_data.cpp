/* -----------------------------------------------------------------------------
 * Copyright 2022 Massachusetts Institute of Technology.
 * All Rights Reserved
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 *  1. Redistributions of source code must retain the above copyright notice,
 *     this list of conditions and the following disclaimer.
 *
 *  2. Redistributions in binary form must reproduce the above copyright notice,
 *     this list of conditions and the following disclaimer in the documentation
 *     and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 *
 * Research was sponsored by the United States Air Force Research Laboratory and
 * the United States Air Force Artificial Intelligence Accelerator and was
 * accomplished under Cooperative Agreement Number FA8750-19-2-1000. The views
 * and conclusions contained in this document are those of the authors and should
 * not be interpreted as representing the official policies, either expressed or
 * implied, of the United States Air Force or the U.S. Government. The U.S.
 * Government is authorized to reproduce and distribute reprints for Government
 * purposes notwithstanding any copyright notation herein.
 * -------------------------------------------------------------------------- */
#include <gtest/gtest.h>

#include <memory>

#include "hydra/input/camera.h"
#include "hydra/input/input_data.h"

namespace hydra {
namespace {

InputData cameraInput() {
  Camera::Config config;
  config.width = 3;
  config.height = 2;
  config.fx = 1;
  config.fy = 1;
  config.min_range = 0.1;
  config.max_range = 10;
  config.cx = 1;
  config.cy = 0.5;
  config.extrinsics = IdentitySensorExtrinsics::Config();
  InputData data(std::make_shared<Camera>(config, "camera"));
  data.timestamp_ns = 1;
  data.world_T_body.setIdentity();
  data.depth_image = cv::Mat(2, 3, CV_32FC1, cv::Scalar(1));
  return data;
}

}  // namespace

TEST(InputData, FinalizePreservesSignedInstanceIds) {
  auto data = cameraInput();
  data.instance_image = (cv::Mat_<int32_t>(2, 3) << -32768, -1, 0, 1, 14, 32767);
  ASSERT_TRUE(data.finalize(false, false));
  EXPECT_EQ(data.instance_image.type(), InputData::InstanceMatType);
  EXPECT_EQ(data.instance_image.at<int16_t>(0, 0), -32768);
  EXPECT_EQ(data.instance_image.at<int16_t>(0, 1), -1);
  EXPECT_EQ(data.instance_image.at<int16_t>(0, 2), 0);
  EXPECT_EQ(data.instance_image.at<int16_t>(1, 0), 1);
  EXPECT_EQ(data.instance_image.at<int16_t>(1, 1), 14);
  EXPECT_EQ(data.instance_image.at<int16_t>(1, 2), 32767);
}

TEST(InputData, FinalizeRejectsInstanceOverflowWithoutChangingIds) {
  auto data = cameraInput();
  data.instance_image = (cv::Mat_<int32_t>(2, 3) << 0, 0, 32768, 1, 40000, 40001);
  EXPECT_FALSE(data.finalize(false, false));
  ASSERT_EQ(data.instance_image.type(), CV_32SC1);
  EXPECT_EQ(data.instance_image.at<int32_t>(1, 2), 40001);

  data.instance_image = cv::Mat(2, 3, CV_32SC1, cv::Scalar(14));
  ASSERT_TRUE(data.finalize(false, false));
  EXPECT_EQ(data.instance_image.at<int16_t>(0, 0), 14);
}

TEST(InputData, FinalizeRejectsInstanceUnderflow) {
  auto data = cameraInput();
  data.instance_image = cv::Mat(2, 3, CV_32SC1, cv::Scalar(-32769));
  EXPECT_FALSE(data.finalize(false, false));
  ASSERT_EQ(data.instance_image.type(), CV_32SC1);
  EXPECT_EQ(data.instance_image.at<int32_t>(0, 0), -32769);
}

TEST(InputData, FinalizeRejectsNonintegerInstanceImages) {
  auto data = cameraInput();
  data.instance_image = cv::Mat(2, 3, CV_32FC1, cv::Scalar(1.5));
  EXPECT_FALSE(data.finalize(false, false));
}

TEST(InputData, FinalizeRejectsMultichannelInstanceImages) {
  auto data = cameraInput();
  data.instance_image = cv::Mat(2, 3, CV_16SC2, cv::Scalar(1, 2));
  EXPECT_FALSE(data.finalize(false, false));
}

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
