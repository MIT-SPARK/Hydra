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

#include <limits>
#include <opencv2/core.hpp>

#include "hydra/input/camera.h"
#include "hydra/input/image_adapters.h"
#include "hydra/input/sensor_input_packet.h"

namespace hydra {
namespace {

std::shared_ptr<Camera> makeCamera(int width = 5, float fx = 1, float cx = 2) {
  Camera::Config config;
  config.width = width;
  config.height = 3;
  config.fx = fx;
  config.fy = 1;
  config.cx = cx;
  config.cy = 1;
  config.min_range = 0.1;
  config.max_range = 10;
  config.extrinsics = IdentitySensorExtrinsics::Config();
  return std::make_shared<Camera>(config, "output");
}

}  // namespace

TEST(DepthImageRectifier, TransformsMetricDepthAndKeepsNearestSurface) {
  InputData data(makeCamera(5, 0.1));
  data.depth_image = cv::Mat::zeros(3, 3, CV_16UC1);
  data.depth_image.at<uint16_t>(1, 0) = 4000;
  data.depth_image.at<uint16_t>(1, 2) = 2000;
  const auto original = data.depth_image;
  DepthImageRectifier::Config config;
  config.intrinsics << 1, 0, 1, 0, 1, 1, 0, 0, 1;
  config.color_T_depth.translation().z() = 1;
  DepthImageRectifier(config).update(data);
  ASSERT_EQ(data.depth_image.type(), CV_32FC1);
  EXPECT_EQ(cv::countNonZero(data.depth_image), 1);
  EXPECT_FLOAT_EQ(data.depth_image.at<float>(1, 2), 3);
  EXPECT_EQ(original.at<uint16_t>(1, 0), 4000);
}

TEST(DepthImageRectifier, RejectsPointsBehindOutputCameraOrOutsideImage) {
  InputData data(makeCamera());
  data.depth_image = cv::Mat::zeros(3, 4, CV_32FC1);
  data.depth_image.at<float>(1, 0) = 1;
  data.depth_image.at<float>(1, 1) = 2;
  data.depth_image.at<float>(1, 2) = 0.5;
  data.depth_image.at<float>(1, 3) = 2;
  DepthImageRectifier::Config config;
  config.intrinsics << 1, 0, 1, 0, 1, 1, 0, 0, 1;
  config.color_T_depth.translation().z() = -1;
  DepthImageRectifier(config).update(data);
  EXPECT_EQ(cv::countNonZero(data.depth_image), 1);
  EXPECT_FLOAT_EQ(data.depth_image.at<float>(1, 2), 1);
}

TEST(DepthImageRectifier, UndistortsRaysAndExcludesInvalidDepth) {
  InputData data(makeCamera(9, 8));
  data.depth_image = cv::Mat::zeros(3, 9, CV_32FC1);
  data.depth_image.at<float>(1, 7) = 2;
  data.depth_image.at<float>(0, 0) = std::numeric_limits<float>::quiet_NaN();
  data.depth_image.at<float>(0, 1) = std::numeric_limits<float>::infinity();
  data.depth_image.at<float>(0, 2) = -1;
  DepthImageRectifier::Config config;
  config.intrinsics << 8, 0, 2, 0, 1, 1, 0, 0, 1;
  config.distortion = {1, 0, 0, 0};
  config.color_T_depth.translation().z() = 1;
  DepthImageRectifier(config).update(data);
  EXPECT_EQ(cv::countNonZero(data.depth_image), 1);
  EXPECT_FLOAT_EQ(data.depth_image.at<float>(1, 5), 3);
}

TEST(DepthImageRectifier, AcceptsCalibrationsStoredAtFloatPrecision) {
  InputData data(makeCamera());
  data.depth_image = cv::Mat::zeros(3, 3, CV_32FC1);
  data.depth_image.at<float>(1, 1) = 2;
  DepthImageRectifier::Config config;
  config.intrinsics << 1, 0, 1, 0, 1, 1, 0, 0, 1;
  config.color_T_depth.linear() = Eigen::AngleAxisd(0.4, Eigen::Vector3d::UnitY())
                                      .toRotationMatrix()
                                      .cast<float>()
                                      .cast<double>();
  DepthImageRectifier(config).update(data);
  EXPECT_EQ(cv::countNonZero(data.depth_image), 1);
  EXPECT_NEAR(data.depth_image.at<float>(1, 2), 2 * std::cos(0.4), 1.0e-6);
}

TEST(ImageUndistorter, UsesLinearColorAndNearestCategoricalSampling) {
  InputData data(makeCamera(5, 2));
  data.color_image = cv::Mat::zeros(3, 5, CV_8UC3);
  data.label_image = cv::Mat::zeros(3, 5, CV_32SC1);
  data.instance_image = cv::Mat::zeros(3, 5, CV_16SC1);
  for (int col = 0; col < 5; ++col) {
    data.color_image.at<cv::Vec3b>(1, col) = cv::Vec3b(40 * col, 0, 0);
    data.label_image.at<int32_t>(1, col) = col * 10;
    data.instance_image.at<int16_t>(1, col) = col;
  }

  ImageUndistorter::Config config;
  config.intrinsics << 2, 0, 2, 0, 1, 1, 0, 0, 1;
  config.distortion = {1, 0, 0, 0};
  ImageUndistorter(config).update(data);
  EXPECT_EQ(data.color_image.at<cv::Vec3b>(1, 3)[0], 130);
  EXPECT_EQ(data.label_image.at<int32_t>(1, 3), 30);
  EXPECT_EQ(data.instance_image.at<int16_t>(1, 3), 3);
  EXPECT_EQ(data.label_image.at<int32_t>(1, 4), 0);
}

TEST(ImageUndistorter, RemapsRegisteredDepthWithoutInterpolatingSurfaces) {
  InputData data(makeCamera(5, 2));
  data.depth_image = cv::Mat::zeros(3, 5, CV_32FC1);
  data.depth_image.at<float>(1, 3) = 2;
  ImageUndistorter::Config config;
  config.intrinsics << 2, 0, 2, 0, 1, 1, 0, 0, 1;
  config.distortion = {1, 0, 0, 0};
  config.remap_depth = true;
  ImageUndistorter(config).update(data);
  EXPECT_EQ(cv::countNonZero(data.depth_image), 1);
  EXPECT_FLOAT_EQ(data.depth_image.at<float>(1, 3), 2);
}

TEST(ImageUndistorter, RejectsMismatchedSourceFieldsWithoutChangingImages) {
  InputData data(makeCamera(5, 2));
  data.color_image = cv::Mat(3, 5, CV_8UC3, cv::Scalar(120, 0, 0));
  data.label_image = cv::Mat::ones(3, 3, CV_32SC1);
  ImageUndistorter::Config config;
  config.intrinsics << 2, 0, 2, 0, 1, 1, 0, 0, 1;
  config.distortion = {1, 0, 0, 0};
  const ImageUndistorter adapter(config);
  EXPECT_THROW(adapter.update(data), std::invalid_argument);
  EXPECT_EQ(data.color_image.at<cv::Vec3b>(1, 4)[0], 120);
  EXPECT_EQ(data.label_image.size(), cv::Size(3, 3));
}

TEST(ImageAdapters, RectifiesBeforeFinalizationAndUsesEachOutputCalibration) {
  ImageInputPacket packet(1);
  packet.depth = cv::Mat::ones(3, 3, CV_32FC1);
  packet.color = cv::Mat::ones(3, 5, CV_8UC3);
  InputData data(makeCamera());
  data.world_T_body.setIdentity();
  ASSERT_TRUE(packet.fillInputData(data));
  EXPECT_FALSE(data.finalize(false, false));
  DepthImageRectifier::Config config;
  config.intrinsics << 1, 0, 1, 0, 1, 1, 0, 0, 1;
  config.color_T_depth.translation().z() = 1;
  const DepthImageRectifier adapter(config);
  adapter.update(data);
  EXPECT_TRUE(data.finalize(false, false));
  EXPECT_EQ(data.vertex_map.size(), cv::Size(5, 3));
  EXPECT_THROW(adapter.update(data), std::invalid_argument);

  InputData second(makeCamera(7, 1, 3));
  second.depth_image = packet.depth;
  adapter.update(second);
  EXPECT_EQ(second.depth_image.size(), cv::Size(7, 3));
  EXPECT_FLOAT_EQ(second.depth_image.at<float>(1, 3), 2);
}

}  // namespace hydra
