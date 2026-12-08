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

#ifndef DEPTH_IMAGE_PROC__DEPTH_TRAITS_HPP_
#define DEPTH_IMAGE_PROC__DEPTH_TRAITS_HPP_

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace depth_image_proc
{

/// Encapsulate differences between processing float and uint16_t depths.
template<typename T>
struct DepthTraits {};

/// Depths in millimeters, as 16UC1 images, where 0 is an invalid depth.
template<>
struct DepthTraits<uint16_t>
{
  /// Return true if the depth is valid, not 0.
  [[nodiscard]] static constexpr bool valid(uint16_t depth) {return depth != 0;}
  /// Convert a depth in millimeters to meters.
  static constexpr float toMeters(uint16_t depth) {return depth * 0.001f;}
  /// Convert a depth in meters to millimeters, rounded.
  static constexpr uint16_t fromMeters(float depth) {return (depth * 1000.0f) + 0.5f;}
  /// Fill a buffer with invalid depths. Does nothing, as new buffers are already zero-filled.
  static inline void initializeBuffer(std::vector<uint8_t> & buffer) {(void) buffer;}
};

/// Depths in meters, as 32FC1 images, where NaN and infinite values are invalid depths.
template<>
struct DepthTraits<float>
{
  /// Return true if the depth is valid, finite.
  /// Not constexpr: std::isfinite only becomes constexpr in C++23 (P0533).
  [[nodiscard]] static inline bool valid(float depth) {return std::isfinite(depth);}
  /// Return the depth, already in meters.
  static constexpr float toMeters(float depth) {return depth;}
  /// Return the depth, already in meters.
  static constexpr float fromMeters(float depth) {return depth;}

  /// Fill a buffer of floats with NaN, the invalid depth.
  static inline void initializeBuffer(std::vector<uint8_t> & buffer)
  {
    float * start = reinterpret_cast<float *>(&buffer[0]);
    float * end = reinterpret_cast<float *>(&buffer[0] + buffer.size());
    std::fill(start, end, std::numeric_limits<float>::quiet_NaN());
  }
};

}  // namespace depth_image_proc

#endif  // DEPTH_IMAGE_PROC__DEPTH_TRAITS_HPP_
