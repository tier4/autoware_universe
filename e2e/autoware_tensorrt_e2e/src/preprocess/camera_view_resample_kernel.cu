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

#include "autoware/tensorrt_e2e/preprocess/camera_view_resample.hpp"

namespace autoware::tensorrt_e2e
{

namespace
{

//! The source pixels output pixel `i` reads along one axis and the weight of each, by the view's filter.
struct Taps
{
  int32_t first;
  int32_t last;  // inclusive
};

__device__ inline Taps axis_taps(
  const int32_t i, const float origin, const float scale, const int32_t size, const ViewFilter filter)
{
  const float start = origin + static_cast<float>(i) * scale;
  const float end = start + scale;
  if (filter == ViewFilter::kArea) {
    return {max(0, static_cast<int32_t>(floorf(start))), min(size - 1, static_cast<int32_t>(ceilf(end)) - 1)};
  }
  const float centre = 0.5f * (start + end);
  const float support = fmaxf(scale, 1.0f);
  return {
    max(0, static_cast<int32_t>(floorf(centre - support))),
    min(size - 1, static_cast<int32_t>(ceilf(centre + support)))};
}

__device__ inline float axis_weight(
  const int32_t src, const int32_t i, const float origin, const float scale, const ViewFilter filter)
{
  const float start = origin + static_cast<float>(i) * scale;
  const float end = start + scale;
  if (filter == ViewFilter::kArea) {
    return fmaxf(0.0f, fminf(end, static_cast<float>(src + 1)) - fmaxf(start, static_cast<float>(src)));
  }
  const float centre = 0.5f * (start + end);
  const float support = fmaxf(scale, 1.0f);
  return fmaxf(0.0f, 1.0f - fabsf(static_cast<float>(src) + 0.5f - centre) / support);
}

//! One source pixel's BGR: the image's own, or (rectify) the raw image bilinearly at the rectified pixel's raw
//! location, as cv2.remap(INTER_LINEAR) over initUndistortRectifyMap(K, D, I, P) would give it.
__device__ inline void source_bgr(const ViewResample & view, const int32_t sx, const int32_t sy, float & b, float & g, float & r)
{
  if (!view.rectify) {
    const uint8_t * p = view.src + static_cast<size_t>(sy) * view.src_pitch + static_cast<size_t>(sx) * 3;
    b = p[0];
    g = p[1];
    r = p[2];
    return;
  }
  // Rectified pixel centre (native pixels; the box and filter live in this image) -> normalised -> distorted.
  const float x = (static_cast<float>(sx) - view.p_cx) / view.p_fx;
  const float y = (static_cast<float>(sy) - view.p_cy) / view.p_fy;
  const float r2 = x * x + y * y;
  const float radial = 1.0f + r2 * (view.k1 + r2 * (view.k2 + r2 * view.k3));
  const float xd = x * radial + 2.0f * view.p1 * x * y + view.p2 * (r2 + 2.0f * x * x);
  const float yd = y * radial + view.p1 * (r2 + 2.0f * y * y) + 2.0f * view.p2 * x * y;
  const float u = (view.k_fx * xd + view.k_cx) * view.raw_scale_x;
  const float v = (view.k_fy * yd + view.k_cy) * view.raw_scale_y;
  b = g = r = 0.0f;
  const int32_t u0 = static_cast<int32_t>(floorf(u)), v0 = static_cast<int32_t>(floorf(v));
  const float fu = u - static_cast<float>(u0), fv = v - static_cast<float>(v0);
  for (int32_t dv = 0; dv < 2; ++dv) {
    const int32_t vv = v0 + dv;
    if (vv < 0 || vv >= view.src_height) continue;  // outside the raw image: black, as remap's constant border
    const float wv = dv ? fv : 1.0f - fv;
    for (int32_t du = 0; du < 2; ++du) {
      const int32_t uu = u0 + du;
      if (uu < 0 || uu >= view.src_width) continue;
      const float w = wv * (du ? fu : 1.0f - fu);
      const uint8_t * p = view.src + static_cast<size_t>(vv) * view.src_pitch + static_cast<size_t>(uu) * 3;
      b += w * p[0];
      g += w * p[1];
      r += w * p[2];
    }
  }
}

__global__ void camera_view_resample_kernel(
  const ViewResample view, float * __restrict__ out, const int32_t out_width, const int32_t out_height)
{
  const int32_t x = blockIdx.x * blockDim.x + threadIdx.x;
  const int32_t y = blockIdx.y * blockDim.y + threadIdx.y;
  if (x >= out_width || y >= out_height) {
    return;
  }
  const float scale_x = (view.x1 - view.x0) / static_cast<float>(out_width);
  const float scale_y = (view.y1 - view.y0) / static_cast<float>(out_height);
  // The taps live in the image the box refers to: the rectified one (native size), else the source itself.
  const Taps tx = axis_taps(x, view.x0, scale_x, view.rectify ? view.native_width : view.src_width, view.filter);
  const Taps ty = axis_taps(y, view.y0, scale_y, view.rectify ? view.native_height : view.src_height, view.filter);
  float b = 0.0f, g = 0.0f, r = 0.0f, total = 0.0f;
  for (int32_t sy = ty.first; sy <= ty.last; ++sy) {
    const float wy = axis_weight(sy, y, view.y0, scale_y, view.filter);
    if (wy <= 0.0f) continue;
    for (int32_t sx = tx.first; sx <= tx.last; ++sx) {
      const float w = wy * axis_weight(sx, x, view.x0, scale_x, view.filter);
      if (w <= 0.0f) continue;
      float pb, pg, pr;
      source_bgr(view, sx, sy, pb, pg, pr);
      if (view.rectify) {
        // The converter stored the rectified image as 8-bit: round each pixel as it did.
        pb = rintf(pb);
        pg = rintf(pg);
        pr = rintf(pr);
      }
      b += w * pb;
      g += w * pg;
      r += w * pr;
      total += w;
    }
  }
  const float inv = total > 0.0f ? 1.0f / total : 0.0f;
  const size_t plane = static_cast<size_t>(out_width) * out_height;
  const size_t at = static_cast<size_t>(y) * out_width + x;
  // The views were stored as 8-bit images: round as they were.
  out[at] = rintf(r * inv);
  out[plane + at] = rintf(g * inv);
  out[2 * plane + at] = rintf(b * inv);
}

}  // namespace

cudaError_t launch_camera_view_resample(
  const ViewResample & view, float * out, const int32_t out_width, const int32_t out_height,
  cudaStream_t stream)
{
  const dim3 block(16, 16);
  const dim3 grid((out_width + block.x - 1) / block.x, (out_height + block.y - 1) / block.y);
  camera_view_resample_kernel<<<grid, block, 0, stream>>>(view, out, out_width, out_height);
  return cudaGetLastError();
}

}  // namespace autoware::tensorrt_e2e
