// Copyright (c) 2022, CHRISLab, Christopher Newport University
// Copyright (c) 2014, JSK Lab.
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

#include "image_rotate/image_flip.hpp"

#include <numbers>
#include <array>
#include <vector>
#include <string>
#include <memory>
#include <opencv2/core/core.hpp>

namespace image_rotate
{

namespace
{

using Mat3 = std::array<std::array<double, 3>, 3>;

Mat3 multiply(const Mat3 & a, const Mat3 & b)
{
  Mat3 c{};
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      for (int k = 0; k < 3; ++k) {
        c[i][j] += a[i][k] * b[k][j];
      }
    }
  }
  return c;
}

Mat3 transpose(const Mat3 & a)
{
  Mat3 t{};
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      t[i][j] = a[j][i];
    }
  }
  return t;
}

/// Camera info of an image rotated by steps x 90 degrees counter-clockwise.
/**
 * pixel_map maps the pixels of the image to the pixels of the rotated image, and rotation the
 * camera frame to the rotated frame (the inverse of the published transform), so that
 * K' = pixel_map * K * rotation^T.
 */
sensor_msgs::msg::CameraInfo rotateCameraInfo(
  const sensor_msgs::msg::CameraInfo & info, int steps)
{
  sensor_msgs::msg::CameraInfo out = info;
  steps = ((steps % 4) + 4) % 4;
  if (steps == 0) {
    return out;
  }

  // Full resolution size, the one of the calibration
  const double w = info.width;
  const double h = info.height;
  Mat3 pixel_map;
  Mat3 rotation;
  if (steps == 1) {  // x' = y, y' = w - 1 - x
    pixel_map = {{{0, 1, 0}, {-1, 0, w - 1}, {0, 0, 1}}};
    rotation = {{{0, 1, 0}, {-1, 0, 0}, {0, 0, 1}}};
  } else if (steps == 2) {  // x' = w - 1 - x, y' = h - 1 - y
    pixel_map = {{{-1, 0, w - 1}, {0, -1, h - 1}, {0, 0, 1}}};
    rotation = {{{-1, 0, 0}, {0, -1, 0}, {0, 0, 1}}};
  } else {  // x' = h - 1 - y, y' = x
    pixel_map = {{{0, -1, h - 1}, {1, 0, 0}, {0, 0, 1}}};
    rotation = {{{0, -1, 0}, {1, 0, 0}, {0, 0, 1}}};
  }
  const Mat3 rotation_t = transpose(rotation);

  Mat3 k, r, p3;
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      k[i][j] = info.k[3 * i + j];
      r[i][j] = info.r[3 * i + j];
      p3[i][j] = info.p[4 * i + j];
    }
  }
  k = multiply(multiply(pixel_map, k), rotation_t);
  r = multiply(multiply(rotation, r), rotation_t);
  p3 = multiply(multiply(pixel_map, p3), rotation_t);
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      out.k[3 * i + j] = k[i][j];
      out.r[3 * i + j] = r[i][j];
      out.p[4 * i + j] = p3[i][j];
    }
    // Last column of P (stereo baseline): only the pixel map applies
    out.p[4 * i + 3] = 0.0;
    for (int j = 0; j < 3; ++j) {
      out.p[4 * i + 3] += pixel_map[i][j] * info.p[4 * j + 3];
    }
  }

  // Tangential distortion (p1, p2): (p2, p1) rotates like (x, y). Radial terms do not change.
  if ((info.distortion_model == "plumb_bob" || info.distortion_model == "rational_polynomial") &&
    info.d.size() >= 4)
  {
    const double p1 = info.d[2];
    const double p2 = info.d[3];
    out.d[3] = rotation[0][0] * p2 + rotation[0][1] * p1;
    out.d[2] = rotation[1][0] * p2 + rotation[1][1] * p1;
  }

  // Size, binning and region of interest
  const auto & roi = info.roi;
  if (steps == 2) {
    if (roi.width > 0 && roi.height > 0) {
      out.roi.x_offset = info.width - (roi.x_offset + roi.width);
      out.roi.y_offset = info.height - (roi.y_offset + roi.height);
    }
  } else {
    out.width = info.height;
    out.height = info.width;
    out.binning_x = info.binning_y;
    out.binning_y = info.binning_x;
    out.roi.width = roi.height;
    out.roi.height = roi.width;
    if (roi.width > 0 && roi.height > 0) {
      if (steps == 1) {
        out.roi.x_offset = roi.y_offset;
        out.roi.y_offset = info.width - (roi.x_offset + roi.width);
      } else {
        out.roi.x_offset = info.height - (roi.y_offset + roi.height);
        out.roi.y_offset = roi.x_offset;
      }
    }
  }
  return out;
}

}  // namespace

ImageFlipNode::ImageFlipNode(rclcpp::NodeOptions options)
: Node("ImageFlipNode", options)
{
  config_.output_frame_id = this->declare_parameter("output_frame_id", std::string(""));
  config_.rotation_steps = this->declare_parameter("rotation_steps", 2);
  config_.use_camera_info = this->declare_parameter("use_camera_info", true);

  // TransportHints does not actually declare the parameter
  this->declare_parameter<std::string>("image_transport", "raw");

  auto reconfigureCallback =
    [this](std::vector<rclcpp::Parameter> parameters) -> rcl_interfaces::msg::SetParametersResult
    {
      auto result = rcl_interfaces::msg::SetParametersResult();
      result.successful = true;
      for (auto parameter : parameters) {
        if (parameter.get_name() == "output_frame_id") {
          config_.output_frame_id = parameter.as_string();
          RCLCPP_INFO(get_logger(), "Reset output_frame_id '%s'", config_.output_frame_id.c_str());
        } else if (parameter.get_name() == "rotation_steps") {
          config_.rotation_steps = parameter.as_int();
          angle_ = config_.rotation_steps * std::numbers::pi / 2.0;
          RCLCPP_INFO(get_logger(), "Reset rotation_steps as '%d'", config_.rotation_steps);
          transform_.transform.rotation =
            tf2::toMsg(tf2::Quaternion(tf2::Vector3(0.0, 0.0, 1.0), angle_));
          tf_unpublished_ = true;
        }
      }
      return result;
    };
  on_set_parameters_callback_handle_ = this->add_on_set_parameters_callback(reconfigureCallback);
  onInit();
  angle_ = config_.rotation_steps * std::numbers::pi / 2.0;
  transform_.transform.translation.x = 0;
  transform_.transform.translation.y = 0;
  transform_.transform.translation.z = 0;
  transform_.transform.rotation = tf2::toMsg(tf2::Quaternion(tf2::Vector3(0.0, 0.0, 1.0), angle_));
}

const std::string ImageFlipNode::frameWithDefault(
  const std::string & frame,
  const std::string & image_frame)
{
  if (frame.empty()) {
    return image_frame;
  }
  return frame;
}

void ImageFlipNode::imageCallbackWithInfo(
  const sensor_msgs::msg::Image::ConstSharedPtr & msg,
  const sensor_msgs::msg::CameraInfo::ConstSharedPtr & cam_info)
{
  std::string frame = cam_info->header.frame_id;
  if (frame.empty()) {
    frame = msg->header.frame_id;
  }
  do_work(msg, cam_info, frame);
}

void ImageFlipNode::imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr & msg)
{
  do_work(msg, nullptr, msg->header.frame_id);
}

void ImageFlipNode::do_work(
  const sensor_msgs::msg::Image::ConstSharedPtr & msg,
  const sensor_msgs::msg::CameraInfo::ConstSharedPtr & cam_info,
  const std::string input_frame_from_msg)
{
  // Transform the image.
  try {
    // Convert the image into something opencv can handle.
    cv::Mat in_image = cv_bridge::toCvShare(msg, msg->encoding)->image;
    cv::Mat out_image;

    // based on https://stackoverflow.com/questions/15043152/rotate-opencv-matrix-by-90-180-270-degrees
    if (config_.rotation_steps == 1) {
      transpose(in_image, out_image);
      flip(out_image, out_image, 0);  // transpose+flip(0)=CCW
    } else if (config_.rotation_steps == 2) {
      flip(in_image, out_image, -1);  // flip(-1)=180
    } else if (config_.rotation_steps == 3) {
      transpose(in_image, out_image);
      flip(out_image, out_image, 1);  // transpose+flip(1)=CW
    } else if (config_.rotation_steps == 0) {
      // Simple pass through
      out_image = in_image;
    } else {  // if not 0,1,2,3:
      RCLCPP_WARN(get_logger(), "Unknown rotation_steps %d", config_.rotation_steps);
      out_image = in_image;
    }


    // Publish the image.
    sensor_msgs::msg::Image::SharedPtr out_img =
      cv_bridge::CvImage(msg->header, msg->encoding, out_image).toImageMsg();
    out_img->header.frame_id = transform_.child_frame_id;

    if (cam_pub_) {
      auto out_info = std::make_shared<sensor_msgs::msg::CameraInfo>(
        rotateCameraInfo(*cam_info, config_.rotation_steps));
      out_info->header.frame_id = out_img->header.frame_id;
      if (out_info->width == 0 || out_info->height == 0) {
        // Not calibrated: at least give the size of the rotated image
        out_info->height = out_img->height;
        out_info->width = out_img->width;
      }
      cam_pub_.publish(out_img, out_info);
    } else {
      img_pub_.publish(out_img);
    }

    // Publish the transform.
    if (tf_pub_ && (tf_unpublished_ || transform_.header.frame_id != input_frame_from_msg)) {
      // Update the transform
      transform_.header.frame_id = input_frame_from_msg;
      transform_.child_frame_id = frameWithDefault(
        config_.output_frame_id,
        input_frame_from_msg + "_rotated");
      transform_.header.stamp = msg->header.stamp;
      RCLCPP_WARN(
        get_logger(), "Publish static transform for rotated image from %s!",
        input_frame_from_msg.c_str());
      tf_pub_->sendTransform(transform_);
      tf_unpublished_ = false;
    }
  } catch (cv::Exception & e) {
    RCUTILS_LOG_ERROR(
      "Image processing error: %s %s %s %i",
      e.err.c_str(), e.func.c_str(), e.file.c_str(), e.line);
  }

  prev_stamp_ = tf2_ros::fromMsg(msg->header.stamp);
}

void ImageFlipNode::onInit()
{
  angle_ = 0;
  prev_stamp_ = tf2::get_now();
  rclcpp::Clock::SharedPtr clock = this->get_clock();
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(clock);
  tf_sub_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  // Create publisher with connect callback
  rclcpp::PublisherOptions pub_options;
  pub_options.event_callbacks.matched_callback =
    [this](rclcpp::MatchedInfo &)
    {
      if (img_pub_ && img_pub_.getNumSubscribers() == 0) {
        RCLCPP_DEBUG(get_logger(), "Unsubscribing from image topic.");
        img_sub_.shutdown();
        cam_sub_.shutdown();
      } else if (cam_pub_ && cam_pub_.getNumSubscribers() == 0) {
        RCLCPP_DEBUG(get_logger(), "Unsubscribing from image topic.");
        img_sub_.shutdown();
        cam_sub_.shutdown();
      } else {
        // For compressed topics to remap appropriately, we need to pass a
        // fully expanded and remapped topic name to image_transport
        auto node_base = this->get_node_base_interface();
        std::string topic_name = node_base->resolve_topic_or_service_name("image", false);
        RCLCPP_INFO(get_logger(), "Subscribing to %s topic.", topic_name.c_str());

        // Check that remapping appears to be correct
        auto topics = this->get_topic_names_and_types();
        if (topics.find(topic_name) == topics.end()) {
          RCLCPP_WARN(
            get_logger(),
            "Topic %s is not connected! Typical command-line usage:\n"
            "\t$ ros2 run image_rotate image_flip --ros-args -r image:=<image topic>",
            topic_name.c_str());
        }

        // This will check image_transport parameter to get proper transport
        image_transport::TransportHints transport_hint(*this,
          "raw");

        if (config_.use_camera_info) {
          auto custom_qos = rclcpp::SystemDefaultsQoS();
          custom_qos.keep_last(3);
          cam_sub_ = image_transport::create_camera_subscription(
            *this,
            topic_name,
            [this](
              const sensor_msgs::msg::Image::ConstSharedPtr & msg,
              const sensor_msgs::msg::CameraInfo::ConstSharedPtr & cam_info) {
              imageCallbackWithInfo(msg, cam_info);
            },
            transport_hint.getTransport(),
            custom_qos);
        } else {
          auto custom_qos = rclcpp::SystemDefaultsQoS();
          custom_qos.keep_last(3);
          img_sub_ = image_transport::create_subscription(
            *this,
            topic_name,
            [this](const sensor_msgs::msg::Image::ConstSharedPtr & msg) {imageCallback(msg);},
            transport_hint.getTransport(),
            custom_qos);
        }
      }
    };

  // For compressed topics to remap appropriately, we need to pass a
  // fully expanded and remapped topic name to image_transport
  auto node_base = this->get_node_base_interface();
  std::string topic = node_base->resolve_topic_or_service_name("rotated/image", false);

  auto custom_qos = rclcpp::SystemDefaultsQoS();
  if (config_.use_camera_info) {
    cam_pub_ = image_transport::create_camera_publisher(*this,
        topic, custom_qos, pub_options);
  } else {
    img_pub_ = image_transport::create_publisher(*this, topic,
        custom_qos, pub_options);
  }

  tf_pub_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(*this);
  tf_unpublished_ = true;
}
}  // namespace image_rotate

// Register the component with class_loader.
#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(image_rotate::ImageFlipNode)
