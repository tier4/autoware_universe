// Copyright 2026 TIER IV, Inc.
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

#ifndef AUTOWARE__TENSORRT_E2E__PREPROCESS__CAMERA_VIEW_GEOMETRY_HPP_
#define AUTOWARE__TENSORRT_E2E__PREPROCESS__CAMERA_VIEW_GEOMETRY_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace autoware::tensorrt_e2e::camera_view
{

/**
 * @brief The native-pixel box `[x0, y0, x1, y1]` of a centred crop with horizontal field of view `hfov_deg` and the
 *        view's aspect, kept inside the image: OnePlanner `camera_cache.crop_box`, rounded as numpy rounds (half to
 *        even). `k` is the row-major 3x3 intrinsic matrix of the rectified native image.
 */
inline std::array<int64_t, 4> crop_box(
  const std::array<double, 9> & k, const int64_t native_width, const int64_t native_height, const double hfov_deg,
  const int64_t view_width, const int64_t view_height)
{
  const double fx = k[0], cx = k[2], cy = k[5];
  const double width = 2.0 * fx * std::tan(hfov_deg * M_PI / 180.0 / 2.0);
  const double height = width * static_cast<double>(view_height) / static_cast<double>(view_width);
  const auto round_even = [](const double v) { return static_cast<int64_t>(std::nearbyint(v)); };
  const int64_t x0 = round_even(std::min(std::max(cx - width / 2.0, 0.0), static_cast<double>(native_width) - width));
  const int64_t y0 =
    round_even(std::min(std::max(cy - height / 2.0, 0.0), static_cast<double>(native_height) - height));
  return {x0, y0, x0 + round_even(width), y0 + round_even(height)};
}

/// @brief The pinhole matrix of native box `box` resized to the view: OnePlanner `camera_cache.view_intrinsic`.
inline std::array<double, 9> view_intrinsic(
  const std::array<double, 9> & k, const std::array<int64_t, 4> & box, const int64_t view_width,
  const int64_t view_height)
{
  const double sx = static_cast<double>(view_width) / static_cast<double>(box[2] - box[0]);
  const double sy = static_cast<double>(view_height) / static_cast<double>(box[3] - box[1]);
  auto out = k;
  out[0] *= sx;
  out[4] *= sy;
  out[2] = (out[2] - static_cast<double>(box[0])) * sx;
  out[5] = (out[5] - static_cast<double>(box[1])) * sy;
  return out;
}

}  // namespace autoware::tensorrt_e2e::camera_view

#endif  // AUTOWARE__TENSORRT_E2E__PREPROCESS__CAMERA_VIEW_GEOMETRY_HPP_
