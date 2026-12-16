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

#ifndef AUTOWARE__TENSORRT_E2E__PREPROCESS__CAMERA_VIEW_RESAMPLE_HPP_
#define AUTOWARE__TENSORRT_E2E__PREPROCESS__CAMERA_VIEW_RESAMPLE_HPP_

#include <cuda_runtime_api.h>

#include <cstdint>

namespace autoware::tensorrt_e2e
{

/**
 * @brief How a training view was made from its camera image (OnePlanner `camera_cache.py`).
 *
 * The camera ResWorld models trained on views downscaled ~5x from the 2880x1860 images: the full views by
 * swscale's bilinear filter (a triangle as wide as the scale factor, i.e. antialiased), the front crop by OpenCV's
 * INTER_AREA (a box). A plain bilinear tap pair at that factor aliases, and the network never saw that.
 */
enum class ViewFilter : int32_t { kTriangle = 0, kArea = 1 };

struct ViewResample
{
  //! Source image (BGR8, packed rows of `src_pitch` bytes) and its size.
  const uint8_t * src{nullptr};
  int32_t src_width{0};
  int32_t src_height{0};
  int32_t src_pitch{0};
  //! The box of the source the view shows, in source pixels: [x0, x1) x [y0, y1).
  float x0{0.0f};
  float y0{0.0f};
  float x1{0.0f};
  float y1{0.0f};
  ViewFilter filter{ViewFilter::kTriangle};
  /**
   * The training views were cut from RECTIFIED images (the T4 converter undistorts every camera: plumb_bob
   * K, D -> P, R = identity; the dataset's intrinsics are P). With `rectify`, `src` is the camera's raw image and the
   * box and filter work in rectified pixels: every tap is located in the raw image through the distortion model
   * (cv2.initUndistortRectifyMap's) and sampled bilinearly. `raw_scale` maps native raw pixels to `src` pixels
   * (a reduced JPEG decode).
   */
  bool rectify{false};
  float p_fx{0.0f}, p_fy{0.0f}, p_cx{0.0f}, p_cy{0.0f};  //!< rectified camera (camera_info P), native pixels
  float k_fx{0.0f}, k_fy{0.0f}, k_cx{0.0f}, k_cy{0.0f};  //!< raw camera (camera_info K), native pixels
  float k1{0.0f}, k2{0.0f}, p1{0.0f}, p2{0.0f}, k3{0.0f};  //!< plumb_bob
  float raw_scale_x{1.0f}, raw_scale_y{1.0f};
  int32_t native_width{0}, native_height{0};  //!< the rectified image's size (= the raw camera's)
};

/**
 * @brief Resample one view into `out` (`[3, out_height, out_width]` float RGB, 0..255, the graph normalises).
 *
 * Pixel `i` of either image covers [i, i + 1); an output pixel's footprint in the source is its box scaled by
 * the view's box. kTriangle weights each source pixel by `max(0, 1 - |c_src - c_out| / s)` with `s` the scale
 * (at least 1), kArea by the overlap of the two footprints; both are normalised.
 */
cudaError_t launch_camera_view_resample(
  const ViewResample & view, float * out, int32_t out_width, int32_t out_height, cudaStream_t stream);

}  // namespace autoware::tensorrt_e2e

#endif  // AUTOWARE__TENSORRT_E2E__PREPROCESS__CAMERA_VIEW_RESAMPLE_HPP_
