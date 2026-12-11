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

// camera_preprocess_standalone <golden.bin>: the camera BEV provider's view geometry and resampling against the
// training cache's (OnePlanner camera_cache.py) on one real frame (preproc_golden.py). Needs a GPU.
// Pass: every box and view intrinsic matches the cache's, and each resampled view is within one grey level (mean)
// of the same filter applied in Python to the same native image.

#include "autoware/tensorrt_e2e/preprocess/camera_view_geometry.hpp"
#include "autoware/tensorrt_e2e/preprocess/camera_view_resample.hpp"

#include <cuda_runtime_api.h>

#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <vector>

using autoware::tensorrt_e2e::ViewFilter;
using autoware::tensorrt_e2e::ViewResample;
namespace cv_geo = autoware::tensorrt_e2e::camera_view;

int main(int argc, char ** argv)
{
  if (argc != 2) {
    std::fprintf(stderr, "usage: %s <golden.bin>\n", argv[0]);
    return 2;
  }
  std::ifstream in(argv[1], std::ios::binary);
  char magic[8];
  in.read(magic, 8);
  if (!in || std::memcmp(magic, "PREGOLD1", 8) != 0) return 2;
  int64_t h[6];
  in.read(reinterpret_cast<char *>(h), sizeof(h));
  const int64_t views = h[0], height = h[1], width = h[2], cameras = h[3], nh = h[4], nw = h[5];
  const size_t native_bytes = static_cast<size_t>(nh * nw * 3);
  std::vector<uint8_t *> d_native(cameras);
  for (int64_t c = 0; c < cameras; ++c) {
    std::vector<uint8_t> buf(native_bytes);
    in.read(reinterpret_cast<char *>(buf.data()), native_bytes);
    cudaMalloc(&d_native[c], native_bytes);
    cudaMemcpy(d_native[c], buf.data(), native_bytes, cudaMemcpyHostToDevice);
  }
  const size_t plane = static_cast<size_t>(3 * height * width);
  float * d_out = nullptr;
  cudaMalloc(&d_out, plane * sizeof(float));
  std::vector<float> out(plane), direct(plane), cache(plane);
  int failed = 0;
  for (int64_t v = 0; v < views; ++v) {
    int64_t meta[5];
    double k_native[9], k_view[9], hfov;
    in.read(reinterpret_cast<char *>(meta), sizeof(meta));
    in.read(reinterpret_cast<char *>(k_native), sizeof(k_native));
    in.read(reinterpret_cast<char *>(k_view), sizeof(k_view));
    in.read(reinterpret_cast<char *>(&hfov), sizeof(hfov));
    in.read(reinterpret_cast<char *>(direct.data()), plane * sizeof(float));
    in.read(reinterpret_cast<char *>(cache.data()), plane * sizeof(float));
    if (!in) return 2;
    std::array<double, 9> k{};
    std::copy(k_native, k_native + 9, k.begin());
    const auto box = hfov > 0.0 ? cv_geo::crop_box(k, nw, nh, hfov, width, height) : std::array<int64_t, 4>{0, 0, nw, nh};
    const auto kv = cv_geo::view_intrinsic(k, box, width, height);
    bool box_ok = true;
    for (int i = 0; i < 4; ++i) box_ok = box_ok && box[i] == meta[1 + i];
    double k_err = 0.0;
    for (int i = 0; i < 9; ++i) k_err = std::max(k_err, std::abs(kv[i] - k_view[i]));
    ViewResample r;
    r.src = d_native[meta[0]];
    r.src_width = static_cast<int32_t>(nw);
    r.src_height = static_cast<int32_t>(nh);
    r.src_pitch = static_cast<int32_t>(nw * 3);
    r.x0 = static_cast<float>(box[0]);
    r.y0 = static_cast<float>(box[1]);
    r.x1 = static_cast<float>(box[2]);
    r.y1 = static_cast<float>(box[3]);
    r.filter = hfov > 0.0 ? ViewFilter::kArea : ViewFilter::kTriangle;
    if (autoware::tensorrt_e2e::launch_camera_view_resample(r, d_out, static_cast<int32_t>(width), static_cast<int32_t>(height), nullptr) != cudaSuccess) return 3;
    cudaMemcpy(out.data(), d_out, plane * sizeof(float), cudaMemcpyDeviceToHost);
    double dd = 0.0, dmax = 0.0, dc = 0.0;
    for (size_t i = 0; i < plane; ++i) {
      const double e = std::abs(static_cast<double>(out[i]) - direct[i]);
      dd += e;
      dmax = std::max(dmax, e);
      dc += std::abs(static_cast<double>(out[i]) - cache[i]);
    }
    dd /= static_cast<double>(plane);
    dc /= static_cast<double>(plane);
    const bool ok = box_ok && k_err < 1e-9 && dd < 1.0;
    failed += ok ? 0 : 1;
    std::printf(
      "view %ld (%s): box %s [%ld %ld %ld %ld], K err %.2e, vs same filter in Python mean %.3f max %.1f, vs training "
      "cache mean %.2f %s\n",
      v, hfov > 0.0 ? "area" : "triangle", box_ok ? "ok" : "DIFFERS", box[0], box[1], box[2], box[3], k_err, dd, dmax,
      dc, ok ? "" : "FAIL");
  }
  return failed == 0 ? 0 : 1;
}
