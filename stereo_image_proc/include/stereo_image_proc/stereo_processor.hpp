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

#ifndef STEREO_IMAGE_PROC__STEREO_PROCESSOR_HPP_
#define STEREO_IMAGE_PROC__STEREO_PROCESSOR_HPP_

#include <string>

#include "image_geometry/stereo_camera_model.hpp"

#include <image_proc/processor.hpp>
#include <sensor_msgs/msg/point_cloud.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <stereo_msgs/msg/disparity_image.hpp>

namespace stereo_image_proc
{

/**
 * \brief Project a stereo_msgs/DisparityImage disparity image to 3d points.
 *
 * DisparityImage disparities are already adjusted for the x-offset between the principal
 * points: d = x_l - x_r - (cx_l - cx_r). The model's reprojection matrix expects the raw
 * x_l - x_r and subtracts (cx_l - cx_r) itself (in Q(3,3)), so it is applied here without
 * that term, giving Z = fT/d as DisparityImage specifies.
 *
 * Pixels with the image's minimal disparity get Z = image_geometry::StereoCameraModel::MISSING_Z,
 * as with image_geometry::StereoCameraModel::projectDisparityImageTo3d(..., true).
 */
void projectAdjustedDisparityImageTo3d(
  const image_geometry::StereoCameraModel & model,
  const cv::Mat & disparity,
  cv::Mat & point_cloud);

/// The images, disparity image and point clouds computed by StereoProcessor::process().
struct StereoImageSet
{
  /// Images of the left camera.
  image_proc::ImageSet left;
  /// Images of the right camera.
  image_proc::ImageSet right;
  /// Disparity image, in the frame of the left camera.
  stereo_msgs::msg::DisparityImage disparity;
  /// Point cloud, as the deprecated sensor_msgs::msg::PointCloud.
  sensor_msgs::msg::PointCloud points;
  /// Point cloud.
  sensor_msgs::msg::PointCloud2 points2;
};

/// Computes disparity images and point clouds from stereo images, with OpenCV.
///
/// The disparity is computed with block matching (cv::StereoBM) or semi-global
/// block matching (cv::StereoSGBM). The parameters of both matchers are kept, and
/// setStereoType() selects the one used. Used by DisparityNode.
class StereoProcessor
{
public:
  StereoProcessor()
  {
    block_matcher_ = cv::StereoBM::create();
    sg_block_matcher_ = cv::StereoSGBM::create(1, 1, 10);
  }

  /// Stereo matching algorithm.
  enum StereoType
  {
    BM,  ///< Block matching.
    SGBM  ///< Semi-global block matching.
  };

  /// Flags selecting the outputs computed by process().
  enum
  {
    LEFT_MONO        = 1 << 0,
    LEFT_RECT        = 1 << 1,
    LEFT_COLOR       = 1 << 2,
    LEFT_RECT_COLOR  = 1 << 3,
    RIGHT_MONO       = 1 << 4,
    RIGHT_RECT       = 1 << 5,
    RIGHT_COLOR      = 1 << 6,
    RIGHT_RECT_COLOR = 1 << 7,
    DISPARITY        = 1 << 8,
    POINT_CLOUD      = 1 << 9,
    POINT_CLOUD2     = 1 << 10,
    LEFT_ALL = LEFT_MONO | LEFT_RECT | LEFT_COLOR | LEFT_RECT_COLOR,
    RIGHT_ALL = RIGHT_MONO | RIGHT_RECT | RIGHT_COLOR | RIGHT_RECT_COLOR,
    STEREO_ALL = DISPARITY | POINT_CLOUD | POINT_CLOUD2,
    ALL = LEFT_ALL | RIGHT_ALL | STEREO_ALL
  };

  /// Matching algorithm used.
  inline StereoType getStereoType() const
  {
    return current_stereo_algorithm_;
  }

  /// Select the matching algorithm.
  inline void setStereoType(StereoType type)
  {
    current_stereo_algorithm_ = type;
  }

  /// Interpolation used for the rectification, a cv::InterpolationFlags.
  inline int getInterpolation() const
  {
    return mono_processor_.interpolation_;
  }

  /// Set the interpolation used for the rectification, a cv::InterpolationFlags.
  inline void setInterpolation(int interp)
  {
    mono_processor_.interpolation_ = interp;
  }

  /// Bound on the normalized pixel values.
  inline int getPreFilterCap() const
  {
    if (current_stereo_algorithm_ == BM) {
      return block_matcher_->getPreFilterCap();
    }
    return sg_block_matcher_->getPreFilterCap();
  }

  /// Set the bound on the normalized pixel values, from 1 to 63.
  inline void setPreFilterCap(int param)
  {
    block_matcher_->setPreFilterCap(param);
    sg_block_matcher_->setPreFilterCap(param);
  }

  /// Side of the matching window, in pixels.
  inline int getCorrelationWindowSize() const
  {
    if (current_stereo_algorithm_ == BM) {
      return block_matcher_->getBlockSize();
    }
    return sg_block_matcher_->getBlockSize();
  }

  /// Set the side of the matching window, in pixels. Must be odd.
  inline void setCorrelationWindowSize(int param)
  {
    block_matcher_->setBlockSize(param);
    sg_block_matcher_->setBlockSize(param);
  }

  /// Smallest disparity searched, in pixels.
  inline int getMinDisparity() const
  {
    if (current_stereo_algorithm_ == BM) {
      return block_matcher_->getMinDisparity();
    }
    return sg_block_matcher_->getMinDisparity();
  }

  /// Set the smallest disparity searched, in pixels.
  inline void setMinDisparity(int param)
  {
    block_matcher_->setMinDisparity(param);
    sg_block_matcher_->setMinDisparity(param);
  }

  /// Number of disparities searched, in pixels.
  inline int getDisparityRange() const
  {
    if (current_stereo_algorithm_ == BM) {
      return block_matcher_->getNumDisparities();
    }
    return sg_block_matcher_->getNumDisparities();
  }

  /// Set the number of disparities searched, in pixels. Must be a multiple of 16.
  inline void setDisparityRange(int param)
  {
    block_matcher_->setNumDisparities(param);
    sg_block_matcher_->setNumDisparities(param);
  }

  /// Margin, in percent, by which the best match must beat the second best.
  inline float getUniquenessRatio() const
  {
    if (current_stereo_algorithm_ == BM) {
      return block_matcher_->getUniquenessRatio();
    }
    return sg_block_matcher_->getUniquenessRatio();
  }

  /// Set the margin, in percent, by which the best match must beat the second best.
  inline void setUniquenessRatio(float param)
  {
    block_matcher_->setUniquenessRatio(param);
    sg_block_matcher_->setUniquenessRatio(param);
  }

  /// Largest size, in pixels, of the regions removed as speckles.
  inline int getSpeckleSize() const
  {
    if (current_stereo_algorithm_ == BM) {
      return block_matcher_->getSpeckleWindowSize();
    }
    return sg_block_matcher_->getSpeckleWindowSize();
  }

  /// Set the largest size, in pixels, of the regions removed as speckles.
  inline void setSpeckleSize(int param)
  {
    block_matcher_->setSpeckleWindowSize(param);
    sg_block_matcher_->setSpeckleWindowSize(param);
  }

  /// Largest disparity difference between neighbors of the same region.
  inline int getSpeckleRange() const
  {
    if (current_stereo_algorithm_ == BM) {
      return block_matcher_->getSpeckleRange();
    }
    return sg_block_matcher_->getSpeckleRange();
  }

  /// Set the largest disparity difference between neighbors of the same region.
  inline void setSpeckleRange(int param)
  {
    block_matcher_->setSpeckleRange(param);
    sg_block_matcher_->setSpeckleRange(param);
  }

  /// Size of the normalization window, in pixels. Block matching only.
  inline int getPreFilterSize() const
  {
    return block_matcher_->getPreFilterSize();
  }

  /// Set the size of the normalization window, in pixels. Must be odd. Block matching only.
  inline void setPreFilterSize(int param)
  {
    block_matcher_->setPreFilterSize(param);
  }

  /// Minimum texture of the matching window. Block matching only.
  inline int getTextureThreshold() const
  {
    return block_matcher_->getTextureThreshold();
  }

  /// Set the minimum texture of the matching window. Block matching only.
  inline void setTextureThreshold(int param)
  {
    block_matcher_->setTextureThreshold(param);
  }

  /// Mode of the semi-global block matcher, a cv::StereoSGBM mode.
  inline int getSgbmMode() const
  {
    return sg_block_matcher_->getMode();
  }

  /// Set the mode of the semi-global block matcher, a cv::StereoSGBM mode.
  inline void setSgbmMode(int param)
  {
    sg_block_matcher_->setMode(param);
  }

  /// Penalty for a disparity change of 1 between neighbors. SGBM only.
  inline int getP1() const
  {
    return sg_block_matcher_->getP1();
  }

  /// Set the penalty for a disparity change of 1 between neighbors. SGBM only.
  inline void setP1(int param)
  {
    sg_block_matcher_->setP1(param);
  }

  /// Penalty for a disparity change of more than 1 between neighbors. SGBM only.
  inline int getP2() const
  {
    return sg_block_matcher_->getP2();
  }

  /// Set the penalty for a disparity change of more than 1 between neighbors. SGBM only.
  inline void setP2(int param)
  {
    sg_block_matcher_->setP2(param);
  }

  /// Maximum difference in the left-right disparity check, in pixels. SGBM only.
  inline int getDisp12MaxDiff() const
  {
    return sg_block_matcher_->getDisp12MaxDiff();
  }

  /// Set the maximum difference in the left-right disparity check, in pixels.
  /// 0 disables it. SGBM only.
  inline void setDisp12MaxDiff(int param)
  {
    sg_block_matcher_->setDisp12MaxDiff(param);
  }

  /// Rectify and debayer the raw images, and compute the disparity image and the point clouds.
  ///
  /// @param left_raw Raw left image.
  /// @param right_raw Raw right image.
  /// @param model Stereo camera model, from the camera infos of both cameras.
  /// @param output The computed images, disparity image and point clouds.
  /// @param flags Outputs to compute, a combination of the flags above.
  /// @return False if the images could not be processed.
  [[nodiscard]] bool process(
    const sensor_msgs::msg::Image::ConstSharedPtr & left_raw,
    const sensor_msgs::msg::Image::ConstSharedPtr & right_raw,
    const image_geometry::StereoCameraModel & model,
    StereoImageSet & output,
    int flags) const;

  /// Compute the disparity image from rectified images.
  ///
  /// @param left_rect Rectified left image, mono8.
  /// @param right_rect Rectified right image, mono8.
  /// @param model Stereo camera model, from the camera infos of both cameras.
  /// @param disparity The disparity image, as 32-bit floats.
  void processDisparity(
    const cv::Mat & left_rect,
    const cv::Mat & right_rect,
    const image_geometry::StereoCameraModel & model,
    stereo_msgs::msg::DisparityImage & disparity) const;

  /// Compute a sensor_msgs::msg::PointCloud from a disparity image.
  ///
  /// @param disparity Disparity image.
  /// @param color Rectified left image, for the color of the points.
  /// @param encoding Encoding of color.
  /// @param model Stereo camera model.
  /// @param points The point cloud.
  void processPoints(
    const stereo_msgs::msg::DisparityImage & disparity,
    const cv::Mat & color,
    const std::string & encoding,
    const image_geometry::StereoCameraModel & model,
    sensor_msgs::msg::PointCloud & points) const;

  /// Compute a sensor_msgs::msg::PointCloud2 from a disparity image.
  ///
  /// @param disparity Disparity image.
  /// @param color Rectified left image, for the color of the points.
  /// @param encoding Encoding of color.
  /// @param model Stereo camera model.
  /// @param points The point cloud.
  void processPoints2(
    const stereo_msgs::msg::DisparityImage & disparity,
    const cv::Mat & color,
    const std::string & encoding,
    const image_geometry::StereoCameraModel & model,
    sensor_msgs::msg::PointCloud2 & points) const;

private:
  image_proc::Processor mono_processor_;

  /// Scratch buffer for 16-bit signed disparity image
  mutable cv::Mat_<int16_t> disparity16_;
  /// Contains scratch buffers for block matching.
  mutable cv::Ptr<cv::StereoBM> block_matcher_;
  mutable cv::Ptr<cv::StereoSGBM> sg_block_matcher_;
  StereoType current_stereo_algorithm_;
  /// Scratch buffer for dense point cloud.
  mutable cv::Mat_<cv::Vec3f> dense_points_;
};

}  // namespace stereo_image_proc

#endif  // STEREO_IMAGE_PROC__STEREO_PROCESSOR_HPP_
