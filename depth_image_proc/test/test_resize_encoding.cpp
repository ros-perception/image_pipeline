// Copyright 2026 Open Source Robotics Foundation, Inc.
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the copyright holder nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <thread>

#include <image_transport/camera_common.hpp>
#include <image_transport/image_transport.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "depth_image_proc/point_cloud_xyzi.hpp"
#include "depth_image_proc/point_cloud_xyzrgb.hpp"
#include "depth_image_proc/point_cloud_xyzrgb_radial.hpp"

using namespace std::chrono_literals;
namespace enc = sensor_msgs::image_encodings;

namespace
{

struct Xyzrgb
{
  using Node = depth_image_proc::PointCloudXyzrgbNode;
  static constexpr char kNamespace[] = "/resize_encoding_xyzrgb";
  static constexpr char kDepthTopic[] = "/depth_registered/image_rect";
  static constexpr char kImageTopic[] = "/rgb/image_rect_color";
};

struct XyzrgbRadial
{
  using Node = depth_image_proc::PointCloudXyzrgbRadialNode;
  static constexpr char kNamespace[] = "/resize_encoding_xyzrgb_radial";
  static constexpr char kDepthTopic[] = "/depth/image_raw";
  static constexpr char kImageTopic[] = "/rgb/image_raw";
};

struct Xyzi
{
  using Node = depth_image_proc::PointCloudXyziNode;
  static constexpr char kNamespace[] = "/resize_encoding_xyzi";
  static constexpr char kDepthTopic[] = "/depth/image_rect";
  static constexpr char kImageTopic[] = "/intensity/image_rect";
};

sensor_msgs::msg::Image makeImage(const std::string & encoding, uint32_t width, uint32_t height)
{
  sensor_msgs::msg::Image msg;
  msg.header.frame_id = "camera";
  msg.encoding = encoding;
  msg.width = width;
  msg.height = height;
  msg.step = width * enc::numChannels(encoding) * enc::bitDepth(encoding) / 8;
  msg.data.assign(static_cast<size_t>(msg.step) * height, 1);
  return msg;
}

sensor_msgs::msg::CameraInfo makeCameraInfo(uint32_t width, uint32_t height)
{
  const double cx = width / 2.0;
  const double cy = height / 2.0;
  sensor_msgs::msg::CameraInfo info;
  info.header.frame_id = "camera";
  info.width = width;
  info.height = height;
  info.distortion_model = "plumb_bob";
  info.d.assign(5, 0.0);
  info.k = {100.0, 0.0, cx, 0.0, 100.0, cy, 0.0, 0.0, 1.0};
  info.r = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
  info.p = {100.0, 0.0, cx, 0.0, 0.0, 100.0, cy, 0.0, 0.0, 0.0, 1.0, 0.0};
  return info;
}

}  // namespace

template<typename T>
class ResizeEncodingTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    const std::string ns = T::kNamespace;
    const std::string image_topic = ns + T::kImageTopic;
    rclcpp::NodeOptions options;
    options.arguments({"--ros-args", "-r", "__ns:=" + ns});
    node_ = std::make_shared<typename T::Node>(options);
    helper_ = rclcpp::Node::make_shared("resize_encoding_helper");

    // Both nodes spin in this thread, so an exception from the callback fails one test only.
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(node_);
    executor_->add_node(helper_);

    cloud_sub_ = helper_->create_subscription<sensor_msgs::msg::PointCloud2>(
      ns + "/points", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr) {++clouds_;});
    image_transport::ImageTransport transport{*helper_};
    depth_pub_ = transport.advertise(ns + T::kDepthTopic, 1);
    image_pub_ = transport.advertiseCamera(image_topic, 1);

    // The nodes subscribe once the cloud has a subscriber. Wait for all three inputs.
    const std::string info_topic = image_transport::getCameraInfoTopic(image_topic);
    const auto ready = [&]() {
        return depth_pub_.getNumSubscribers() > 0 && helper_->count_subscribers(image_topic) > 0 &&
               helper_->count_subscribers(info_topic) > 0;
      };
    const auto deadline = std::chrono::steady_clock::now() + 10s;
    while (!ready() && std::chrono::steady_clock::now() < deadline) {
      spinFor(20ms);
    }
    ASSERT_TRUE(ready()) << "The node did not subscribe to its inputs in time.";
  }

  void TearDown() override
  {
    executor_.reset();
    cloud_sub_.reset();
    depth_pub_.shutdown();
    image_pub_.shutdown();
    node_.reset();
    helper_.reset();
    rclcpp::shutdown();
  }

  void spinFor(std::chrono::milliseconds duration)
  {
    const auto end = std::chrono::steady_clock::now() + duration;
    while (std::chrono::steady_clock::now() < end) {
      executor_->spin_some();
      std::this_thread::sleep_for(5ms);
    }
  }

  void publish(
    uint32_t depth_width, uint32_t depth_height,
    const std::string & encoding, uint32_t width, uint32_t height)
  {
    auto depth = makeImage(enc::TYPE_16UC1, depth_width, depth_height);
    auto image = makeImage(encoding, width, height);
    auto info = makeCameraInfo(width, height);
    depth.header.stamp = image.header.stamp = info.header.stamp = helper_->now();
    depth_pub_.publish(depth);
    image_pub_.publish(image, info);
    spinFor(50ms);
  }

  // The node still makes a cloud from an image that has to be resized.
  void expectCloudFromValidImage()
  {
    clouds_ = 0;
    const auto deadline = std::chrono::steady_clock::now() + 10s;
    while (clouds_ == 0 && std::chrono::steady_clock::now() < deadline) {
      ASSERT_NO_THROW(publish(8, 4, enc::RGB8, 16, 8));
    }
    EXPECT_GT(clouds_, 0);
  }

  int clouds_ = 0;
  std::shared_ptr<rclcpp::Node> node_;
  std::shared_ptr<rclcpp::Node> helper_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  image_transport::Publisher depth_pub_;
  image_transport::CameraPublisher image_pub_;
};

using NodeTypes = ::testing::Types<Xyzrgb, XyzrgbRadial, Xyzi>;
TYPED_TEST_SUITE(ResizeEncodingTest, NodeTypes);

// cv_bridge throws a cv_bridge::Exception for an encoding that has no color.
TYPED_TEST(ResizeEncodingTest, EncodingWithoutColorIsSkipped)
{
  for (int i = 0; i < 5; ++i) {
    ASSERT_NO_THROW(this->publish(8, 4, enc::TYPE_16UC1, 16, 8));
  }
  EXPECT_EQ(this->clouds_, 0);
  this->expectCloudFromValidImage();
}

// OpenCV throws a cv::Exception when it converts YUV 4:2:2 with an odd width to RGB.
// PointCloudXyziNode converts to mono8, which works, so don't check the number of clouds.
TYPED_TEST(ResizeEncodingTest, OddWidthYuv422DoesNotThrow)
{
  for (int i = 0; i < 5; ++i) {
    ASSERT_NO_THROW(this->publish(7, 5, "yuv422", 14, 10)) << "resized to an odd width";
    ASSERT_NO_THROW(this->publish(7, 5, "yuv422", 7, 5)) << "same size as the depth image";
  }
  this->expectCloudFromValidImage();
}

// The image has fewer rows than the crop for the depth image's aspect ratio needs.
TYPED_TEST(ResizeEncodingTest, IncompatibleAspectRatioIsSkipped)
{
  for (int i = 0; i < 5; ++i) {
    ASSERT_NO_THROW(this->publish(8, 4, enc::MONO8, 16, 4));
  }
  EXPECT_EQ(this->clouds_, 0);
  this->expectCloudFromValidImage();
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
