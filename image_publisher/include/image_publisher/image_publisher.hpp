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

#ifndef IMAGE_PUBLISHER__IMAGE_PUBLISHER_HPP_
#define IMAGE_PUBLISHER__IMAGE_PUBLISHER_HPP_

#include <string>

#include <image_transport/image_transport.hpp>
#include <opencv2/highgui/highgui.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>

namespace image_publisher
{

/// Node that publishes an image file, a video file or a camera device as a ROS image topic.
/**
 * The image is published on ``image_raw`` with image_transport, together with a
 * ``camera_info`` message, at the rate given by the ``publish_rate`` parameter.
 *
 * The node is registered as the ``image_publisher::ImagePublisher`` component.
 */
class ImagePublisher : public rclcpp::Node
{
public:
  /// Create the node and start publishing.
  /**
   * \param options The options of the node.
   * \param filename The default value of the ``filename`` parameter: the path of an image or
   *   a video file, or the number of a camera device. A value given as parameter override
   *   in \p options takes precedence.
   */
  ImagePublisher(
    const rclcpp::NodeOptions & options,
    const std::string & filename = "");

protected:
  /// Open ``filename``, apply the flip and field of view parameters and start publishing.
  void onInit();
  /// Read the next frame if needed, and publish the image and the camera info.
  void doWork();
  /// Restart the publishing timer and load the camera info from ``camera_info_url``.
  void reconfigureCallback();

private:
  image_transport::CameraPublisher pub_;

  cv::VideoCapture cap_;
  cv::Mat image_;
  rclcpp::TimerBase::SharedPtr timer_;

  rclcpp::Node::OnSetParametersCallbackHandle::SharedPtr on_set_parameters_callback_handle_;

  std::string filename_;
  double field_of_view_;
  bool flip_horizontal_;
  bool flip_vertical_;
  bool image_flipped_;
  bool retry_;  // If enabled will retry loading image from the filename_
  int timeout_;  // Time after which retrying starts

  std::string frame_id_;
  double publish_rate_;
  std::string camera_info_url_;
  bool flip_image_;
  int flip_value_;
  sensor_msgs::msg::CameraInfo camera_info_;
  sensor_msgs::msg::CameraInfo default_camera_info_;  // Generated from the image
};

}  // namespace image_publisher

#endif  // IMAGE_PUBLISHER__IMAGE_PUBLISHER_HPP_
