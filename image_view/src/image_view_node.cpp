/*********************************************************************
* Software License Agreement (BSD License)
*
*  Copyright (c) 2008, Willow Garage, Inc.
*  All rights reserved.
*
*  Redistribution and use in source and binary forms, with or without
*  modification, are permitted provided that the following conditions
*  are met:
*
*   * Redistributions of source code must retain the above copyright
*     notice, this list of conditions and the following disclaimer.
*   * Redistributions in binary form must reproduce the above
*     copyright notice, this list of conditions and the following
*     disclaimer in the documentation and/or other materials provided
*     with the distribution.
*   * Neither the name of the Willow Garage nor the names of its
*     contributors may be used to endorse or promote products derived
*     from this software without specific prior written permission.
*
*  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
*  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
*  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
*  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
*  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
*  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
*  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
*  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
*  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
*  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
*  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
*  POSSIBILITY OF SUCH DAMAGE.
*********************************************************************/

// Copyright 2019, Joshua Whitley
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "cv_bridge/cv_bridge.hpp"

#include "image_view/image_view_node.hpp"

#include <opencv2/highgui/highgui.hpp>

#include <rclcpp/rclcpp.hpp>
#include <image_transport/image_transport.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <std_msgs/msg/header.hpp>

#include "utils.hpp"

namespace image_view
{

namespace
{

bool isNumber(const rclcpp::ParameterValue & value)
{
  return value.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE ||
         value.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER;
}

double toDouble(const rclcpp::ParameterValue & value)
{
  if (value.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
    return static_cast<double>(value.get<int64_t>());
  }
  return value.get<double>();
}

}  // namespace

ImageViewNode::ImageViewNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("image_view_node", options)
{
  // TransportHints does not actually declare the parameter
  this->declare_parameter<std::string>("image_transport", "raw");
  image_transport::TransportHints hints{*this};
  RCLCPP_INFO(this->get_logger(), "Using transport \"%s\"", hints.getTransport().c_str());

  // For compressed topics to remap appropriately, we need to pass a
  // fully expanded and remapped topic name to image_transport
  auto node_base = this->get_node_base_interface();
  std::string topic = node_base->resolve_topic_or_service_name("image", false);

  pub_ = this->create_publisher<sensor_msgs::msg::Image>("output", 1);
  sub_ = image_transport::create_subscription(
    *this, topic,
    [this](const sensor_msgs::msg::Image::ConstSharedPtr & msg) {imageCb(msg);},
    hints.getTransport(), rclcpp::SensorDataQoS());

  auto topics = this->get_topic_names_and_types();

  if (topics.find(topic) == topics.end()) {
    RCLCPP_WARN(
      this->get_logger(), "Topic 'image' has not been remapped! "
      "Typical command-line usage:\n"
      "\t$ ros2 run image_view image_view --ros-args -p image:=<image topic> "
      "[-p image_transport:=<transport>]");
  }

  // Default window name is the resolved topic name
  window_name_ = this->declare_parameter("window_name", topic);
  g_gui = this->declare_parameter("gui", true);  // gui/no_gui mode
  autosize_ = this->declare_parameter("autosize", false);
  window_height_ = this->declare_parameter("height", -1);
  window_width_ = this->declare_parameter("width", -1);
  filename_format_ =
    this->declare_parameter("filename_format", std::string("frame{:04}.jpg"));

  rcl_interfaces::msg::ParameterDescriptor colormap_paramDescriptor;
  colormap_paramDescriptor.name = "colormap";
  colormap_paramDescriptor.type = rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER;
  colormap_paramDescriptor.description =
    "ColorMap -1 = NO_COLORMAP, 0 = AUTUMN, 1 = BONE, 2 = JET, 3 = WINTER, 4 = RAINBOW, 5 = OCEAN"
    "6 = SUMMER, 7 = SPRING, 8 = COOL, 9 = HSV, 10 = PINK, 11 = HOT";
  colormap_paramDescriptor.set__integer_range(
    {rcl_interfaces::msg::IntegerRange()
      .set__from_value(-1)
      .set__to_value(11)
      .set__step(1)});
  colormap_ = this->declare_parameter<int>(
    colormap_paramDescriptor.name, -1, colormap_paramDescriptor);

  // Accept both integers and doubles, e.g. max_image_value:=5 or max_image_value:=5.5
  rcl_interfaces::msg::ParameterDescriptor min_image_value_paramDescriptor;
  min_image_value_paramDescriptor.name = "min_image_value";
  min_image_value_paramDescriptor.description = "Minimum image value for scaling depth/float image";
  min_image_value_paramDescriptor.dynamic_typing = true;
  min_image_value_ = toDouble(
    this->declare_parameter(
      min_image_value_paramDescriptor.name, rclcpp::ParameterValue(0.0),
      min_image_value_paramDescriptor));

  rcl_interfaces::msg::ParameterDescriptor max_image_value_paramDescriptor;
  max_image_value_paramDescriptor.name = "max_image_value";
  max_image_value_paramDescriptor.description = "Maximum image value for scaling depth/float image";
  max_image_value_paramDescriptor.dynamic_typing = true;
  max_image_value_ = toDouble(
    this->declare_parameter(
      max_image_value_paramDescriptor.name, rclcpp::ParameterValue(0.0),
      max_image_value_paramDescriptor));

  if (g_gui) {
    window_thread_ = std::thread(&ImageViewNode::windowThread, this);
  }

  on_set_parameters_callback_handle_ = this->add_on_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> & parameters) {
      return paramCallback(parameters);
    });
}

ImageViewNode::~ImageViewNode()
{
  {
    std::lock_guard<std::mutex> lock(image_mutex_);
    stop_window_thread_ = true;
  }
  new_data_available_.notify_all();

  if (window_thread_.joinable()) {
    window_thread_.join();
  }
}

void ImageViewNode::imageCb(const sensor_msgs::msg::Image::ConstSharedPtr & msg)
{
  // We want to scale floating point images so that they display nicely
  bool do_dynamic_scaling = (msg->encoding.find("F") != std::string::npos);

  // Convert to OpenCV native BGR color
  try {
    cv_bridge::CvtColorForDisplayOptions options;
    options.do_dynamic_scaling = do_dynamic_scaling;

    {
      std::lock_guard<std::mutex> lock(param_mutex_);
      options.colormap = colormap_;

      // Set min/max value for scaling to visualize depth/float image.
      if (min_image_value_ == max_image_value_) {
        // Not specified by rosparam, then set default value.
        // Because of current sensor limitation, we use 10m as default of max range of depth
        // with consistency to the configuration in rqt_image_view.
        options.min_image_value = 0;

        if (msg->encoding == "32FC1") {
          options.max_image_value = 10;  // 10 [m]
        } else if (msg->encoding == "16UC1") {
          options.max_image_value = 10 * 1000;  // 10 * 1000 [mm]
        }
      } else {
        options.min_image_value = min_image_value_;
        options.max_image_value = max_image_value_;
      }
    }

    std::string encoding = msg->encoding.empty() ? "bgr8" : msg->encoding;

    // OpenCV uses BGR colour channel order
    if (encoding.find("rgb8") != std::string::npos) {
      encoding = "bgr8";
    }

    // May want to view raw bayer data
    if (encoding.find("bayer") != std::string::npos) {
      encoding = "mono8";
    }

    // Add a special rule for YUV format
    if (encoding.find("yuv") != std::string::npos) {
      encoding = "bgr8";
    }

    // Convert outside the lock: the conversion can be slow and can throw
    cv_bridge::CvImageConstPtr image =
      cv_bridge::cvtColorForDisplay(cv_bridge::toCvShare(msg), encoding, options);

    {
      std::lock_guard<std::mutex> lock(image_mutex_);
      queued_image_ = std::move(image);
    }
    new_data_available_.notify_one();
  } catch (cv_bridge::Exception & e) {
    RCLCPP_ERROR_EXPRESSION(
      this->get_logger(), (static_cast<int>(this->now().seconds()) % 30 == 0),
      "Unable to convert '%s' image for display: '%s'",
      msg->encoding.c_str(), e.what());
  }

  if (pub_->get_subscription_count() > 0) {
    pub_->publish(*msg);
  }
}

void ImageViewNode::mouseCb(int event, int /* x */, int /* y */, int /* flags */, void * param)
{
  ImageViewNode * this_ = reinterpret_cast<ImageViewNode *>(param);

  if (event == cv::EVENT_LBUTTONDOWN) {
    RCLCPP_WARN_ONCE(
      this_->get_logger(),
      "Left-clicking no longer saves images. Right-click instead.");
    return;
  }

  if (event != cv::EVENT_RBUTTONDOWN) {
    return;
  }

  // Keep the CvImage (and the message it may share its data with) alive while writing
  cv_bridge::CvImageConstPtr image;
  {
    std::lock_guard<std::mutex> lock(this_->image_mutex_);
    image = this_->shown_image_;
  }

  if (!image) {
    RCLCPP_WARN(this_->get_logger(), "Couldn't save image, no data!");
    return;
  }

  const std::string filename = string_format(this_->filename_format_, this_->count_);

  if (cv::imwrite(filename, image->image)) {
    RCLCPP_INFO(this_->get_logger(), "Saved image %s", filename.c_str());
    this_->count_++;
  } else {
    /// @todo Show full path, ask if user has permission to write there
    RCLCPP_ERROR(this_->get_logger(), "Failed to save image.");
  }
}

void ImageViewNode::windowThread()
{
  int flags = autosize_ ?
    (cv::WINDOW_AUTOSIZE | cv::WINDOW_KEEPRATIO | cv::WINDOW_GUI_EXPANDED) : 0;
  cv::namedWindow(window_name_, flags);
  cv::setMouseCallback(window_name_, &ImageViewNode::mouseCb, this);

  if (!autosize_ && window_width_ > -1 && window_height_ > -1) {
    cv::resizeWindow(window_name_, window_width_, window_height_);
  }

  while (rclcpp::ok() && !stop_window_thread_) {
    cv_bridge::CvImageConstPtr image;
    {
      std::unique_lock<std::mutex> lock(image_mutex_);
      // Wake up as soon as a new image is queued or the node is destroyed. The timeout
      // keeps checking rclcpp::ok() and the window state while no images arrive.
      new_data_available_.wait_for(
        lock, std::chrono::milliseconds(100),
        [this] {return queued_image_ != nullptr || stop_window_thread_;});
      image = std::move(queued_image_);
    }

    if (stop_window_thread_) {
      break;
    }

    // Check after waiting, so that an image arriving after the user closed the
    // window does not make imshow() re-create it
    if (cv::getWindowProperty(window_name_, 1) < 0) {
      break;
    }

    // Render without holding the lock, so imageCb() and mouseCb() never wait for it
    if (image) {
      cv::imshow(window_name_, image->image);
      std::lock_guard<std::mutex> lock(image_mutex_);
      shown_image_ = std::move(image);
    }
    cv::waitKey(1);
  }

  cv::destroyAllWindows();

  // Closing the window shuts the node down, but being destroyed
  // (e.g. unloaded from a component container) must not
  if (!stop_window_thread_ && rclcpp::ok()) {
    rclcpp::shutdown();
  }
}

rcl_interfaces::msg::SetParametersResult
ImageViewNode::paramCallback(const std::vector<rclcpp::Parameter> & parameters)
{
  auto result = rcl_interfaces::msg::SetParametersResult();
  result.successful = true;

  for (const auto & parameter : parameters) {
    if (parameter.get_name() == "colormap") {
      std::lock_guard<std::mutex> lock(param_mutex_);
      colormap_ = parameter.as_int();
      break;
    } else if (parameter.get_name().ends_with("_image_value")) {  // min_ or max_
      if (!isNumber(parameter.get_parameter_value())) {
        result.successful = false;
        result.reason = parameter.get_name() + " must be a number";
        break;
      }
      std::lock_guard<std::mutex> lock(param_mutex_);
      double & value =
        parameter.get_name() == "min_image_value" ? min_image_value_ : max_image_value_;
      value = toDouble(parameter.get_parameter_value());
      break;
    }
  }

  return result;
}

}  // namespace image_view

RCLCPP_COMPONENTS_REGISTER_NODE(image_view::ImageViewNode)
