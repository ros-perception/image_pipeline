// Copyright 2008, 2019 Willow Garage, Inc., Andreas Klintberg, Joshua Whitley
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

#ifndef IMAGE_PROC__PROCESSOR_HPP_
#define IMAGE_PROC__PROCESSOR_HPP_

#include <string>

#include "image_geometry/pinhole_camera_model.hpp"

#include <sensor_msgs/msg/image.hpp>
#include <opencv2/core/core.hpp>

namespace image_proc
{

/// The images computed by Processor::process(). Only the requested ones are filled.
struct ImageSet
{
  /// Encoding of #color and #rect_color: ``bgr8``, ``rgb8`` or ``mono8``.
  std::string color_encoding;
  cv::Mat mono;        ///< Monochrome, unrectified.
  cv::Mat rect;        ///< Monochrome, rectified.
  cv::Mat color;       ///< Color, unrectified.
  cv::Mat rect_color;  ///< Color, rectified.
};

/// Debayers and rectifies a raw image in a single call, without any ROS communication.
/**
 * This is the library used by ``stereo_image_proc`` to process each camera of a stereo pair.
 * Supported raw encodings are ``mono8``, ``bgr8``, ``rgb8`` and the 8-bit Bayer encodings.
 */
class Processor
{
public:
  Processor()
  : interpolation_(cv::INTER_LINEAR)
  {
  }

  /// OpenCV interpolation used for rectification (``cv::INTER_LINEAR`` by default).
  int interpolation_;

  /// Flags to select the images to compute in process().
  enum
  {
    MONO       = 1 << 0,
    RECT       = 1 << 1,
    COLOR      = 1 << 2,
    RECT_COLOR = 1 << 3,
    ALL = MONO | RECT | COLOR | RECT_COLOR
  };

  /// Compute the images selected by \p flags from \p raw_image.
  /**
   * \param raw_image The raw image from the camera.
   * \param model The camera model, used for rectification. It must be initialized from the
   *   camera info of \p raw_image when RECT or RECT_COLOR is requested.
   * \param output The computed images.
   * \param flags A combination of MONO, RECT, COLOR and RECT_COLOR.
   * \return false if the encoding of \p raw_image is not supported.
   */
  [[nodiscard]] bool process(
    const sensor_msgs::msg::Image::ConstSharedPtr & raw_image,
    const image_geometry::PinholeCameraModel & model,
    ImageSet & output, int flags = ALL) const;
};

}  // namespace image_proc

#endif  // IMAGE_PROC__PROCESSOR_HPP_
