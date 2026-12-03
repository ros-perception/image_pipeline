// Copyright (c) 2008, Willow Garage, Inc.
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

#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <string>

#include "depth_image_proc/visibility.h"
#include "image_geometry/pinhole_camera_model.hpp"

#include <depth_image_proc/point_cloud_xyz.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <image_proc/utils.hpp>
#include <image_transport/image_transport.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <depth_image_proc/conversions.hpp>

#include <sensor_msgs/point_cloud2_iterator.hpp>

namespace depth_image_proc
{

PointCloudXyzNode::PointCloudXyzNode(const rclcpp::NodeOptions & options)
: Node("PointCloudXyzNode", options)
{
  // TransportHints does not actually declare the parameter
  this->declare_parameter<std::string>("depth_image_transport", "raw");

  // Read parameters
  queue_size_ = this->declare_parameter<int>("queue_size", 5);

  // values used for invalid points for pcd conversion
  invalid_depth_ = this->declare_parameter<double>("invalid_depth", 0.0);

  // Upper bound on depth image pixel count; guards against oversized
  // width/height that would overflow internal size computations.
  // 100 MP is well above any realistic sensor.
  max_pixels_ = this->declare_parameter<int64_t>("max_pixels", 100LL * 1000LL * 1000LL);

  rcl_interfaces::msg::ParameterDescriptor decimation_descriptor;
  decimation_descriptor.description = "Stride in pixels when sampling the depth image";
  decimation_descriptor.read_only = true;
  decimation_descriptor.integer_range.resize(1);
  auto & range = decimation_descriptor.integer_range.front();
  range.from_value = 1;
  range.to_value = std::numeric_limits<uint32_t>::max();
  range.step = 1;
  decimation_x_ = static_cast<uint32_t>(
    this->declare_parameter<int64_t>("decimation_x", 1, decimation_descriptor));
  decimation_y_ = static_cast<uint32_t>(
    this->declare_parameter<int64_t>("decimation_y", 1, decimation_descriptor));

  // Create publisher with connect callback
  rclcpp::PublisherOptions pub_options;
  pub_options.event_callbacks.matched_callback =
    [this](rclcpp::MatchedInfo & s)
    {
      std::lock_guard<std::mutex> lock(connect_mutex_);
      if (s.current_count == 0) {
        sub_depth_.shutdown();
      } else if (!sub_depth_) {
        // For compressed topics to remap appropriately, we need to pass a
        // fully expanded and remapped topic name to image_transport
        auto node_base = this->get_node_base_interface();
        std::string topic = node_base->resolve_topic_or_service_name("image_rect", false);

        // Get transport hints
        image_transport::TransportHints depth_hints(*this,
          "raw", "depth_image_transport");

        // Create subscriber with QoS matched to subscribed topic publisher
        auto qos_profile = image_proc::getQosProfile(this, topic);
        qos_profile.keep_last(queue_size_);

        sub_depth_ = image_transport::create_camera_subscription(
          *this,
          topic,
          [this](
            const Image::ConstSharedPtr & depth_msg,
            const CameraInfo::ConstSharedPtr & info_msg) {depthCb(depth_msg, info_msg);},
          depth_hints.getTransport(),
          qos_profile);
      }
    };

  // Allow overriding QoS settings (history, depth, reliability)
  pub_options.qos_overriding_options = rclcpp::QosOverridingOptions::with_default_policies();
  pub_point_cloud_ =
    create_publisher<PointCloud2>("points", rclcpp::SystemDefaultsQoS(), pub_options);
}

void PointCloudXyzNode::depthCb(
  const Image::ConstSharedPtr & depth_msg,
  const CameraInfo::ConstSharedPtr & info_msg)
{
  // Reject unreasonable or inconsistent dimensions before allocating the
  // output cloud. Without this guard, oversized width/height can overflow
  // internal size computations and produce a PointCloud2 buffer that is
  // smaller than the iterator loop in convertDepth() will write.
  const uint64_t num_pixels =
    static_cast<uint64_t>(depth_msg->height) * static_cast<uint64_t>(depth_msg->width);
  if (num_pixels == 0 || num_pixels > static_cast<uint64_t>(max_pixels_)) {
    RCLCPP_ERROR(
      get_logger(),
      "Depth image dimensions are unreasonable (width=%u, height=%u); skipping.",
      depth_msg->width, depth_msg->height);
    return;
  }

  size_t bytes_per_pixel = 0;
  if (depth_msg->encoding == enc::TYPE_16UC1 || depth_msg->encoding == enc::MONO16) {
    bytes_per_pixel = sizeof(uint16_t);
  } else if (depth_msg->encoding == enc::TYPE_32FC1) {
    bytes_per_pixel = sizeof(float);
  } else {
    RCLCPP_ERROR(
      get_logger(), "Depth image has unsupported encoding [%s]", depth_msg->encoding.c_str());
    return;
  }

  const size_t expected_bytes = static_cast<size_t>(num_pixels) * bytes_per_pixel;
  if (depth_msg->data.size() < expected_bytes ||
    depth_msg->step < static_cast<uint32_t>(depth_msg->width * bytes_per_pixel))
  {
    RCLCPP_ERROR(
      get_logger(),
      "Depth image buffer is inconsistent with declared dimensions "
      "(width=%u, height=%u, step=%u, data size=%zu, expected >=%zu); skipping.",
      depth_msg->width, depth_msg->height, depth_msg->step,
      depth_msg->data.size(), expected_bytes);
    return;
  }

  auto cloud_msg = std::make_unique<PointCloud2>();
  cloud_msg->header = depth_msg->header;
  cloud_msg->height = 1 + (depth_msg->height - 1) / decimation_y_;
  cloud_msg->width = 1 + (depth_msg->width - 1) / decimation_x_;
  cloud_msg->is_dense = false;
  cloud_msg->is_bigendian = false;

  sensor_msgs::PointCloud2Modifier pcd_modifier(*cloud_msg);
  pcd_modifier.setPointCloud2FieldsByString(1, "xyz");

  // Cross-check that the modifier actually allocated enough storage for
  // height*width points. If not (e.g. arithmetic overflow), bail out.
  const size_t expected_cloud_bytes =
    static_cast<size_t>(cloud_msg->width) * cloud_msg->height * cloud_msg->point_step;
  if (cloud_msg->data.size() < expected_cloud_bytes) {
    RCLCPP_ERROR(
      get_logger(),
      "PointCloud2 storage (%zu bytes) is smaller than required (%zu); skipping.",
      cloud_msg->data.size(), expected_cloud_bytes);
    return;
  }

  // Update camera model
  model_.fromCameraInfo(info_msg);

  // Convert Depth Image to Pointcloud
  if (depth_msg->encoding == enc::TYPE_16UC1 || depth_msg->encoding == enc::MONO16) {
    convertDepth<uint16_t>(
      depth_msg, *cloud_msg, model_, invalid_depth_, decimation_x_, decimation_y_);
  } else if (depth_msg->encoding == enc::TYPE_32FC1) {
    convertDepth<float>(
      depth_msg, *cloud_msg, model_, invalid_depth_, decimation_x_, decimation_y_);
  }

  pub_point_cloud_->publish(std::move(cloud_msg));
}

}  // namespace depth_image_proc

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
RCLCPP_COMPONENTS_REGISTER_NODE(depth_image_proc::PointCloudXyzNode)
