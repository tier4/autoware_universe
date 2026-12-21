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

// camera_rectify_standalone <golden.bin>: the resample kernel reading a RAW (distorted) camera image against OpenCV's
// rectification (remap over initUndistortRectifyMap K, D -> P, as the T4 converter did) followed by the full view's
// resample (OnePlanner rect_golden.py, a real taxi frame). Needs a GPU. Pass: mean |diff| < 1 grey level.

#include "autoware/tensorrt_e2e/preprocess/camera_view_resample.hpp"

#include <cuda_runtime_api.h>

#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <vector>

using autoware::tensorrt_e2e::ViewFilter;
using autoware::tensorrt_e2e::ViewResample;

int main(int argc, char ** argv)
{
  if (argc != 2) {
    std::fprintf(stderr, "usage: %s <golden.bin>\n", argv[0]);
    return 2;
  }
  std::ifstream in(argv[1], std::ios::binary);
  char magic[8];
  in.read(magic, 8);
  if (!in || std::memcmp(magic, "RECTGOLD", 8) != 0) return 2;
  int64_t h[4];
  in.read(reinterpret_cast<char *>(h), sizeof(h));
  const int64_t height = h[0], width = h[1], nh = h[2], nw = h[3];
  std::vector<uint8_t> raw(static_cast<size_t>(nh * nw * 3));
  in.read(reinterpret_cast<char *>(raw.data()), raw.size());
  double k[9], d[5], p[9];
  in.read(reinterpret_cast<char *>(k), sizeof(k));
  in.read(reinterpret_cast<char *>(d), sizeof(d));
  in.read(reinterpret_cast<char *>(p), sizeof(p));
  const size_t plane = static_cast<size_t>(3 * height * width);
  std::vector<float> ref(plane), out(plane);
  in.read(reinterpret_cast<char *>(ref.data()), plane * sizeof(float));
  if (!in) return 2;
  uint8_t * d_raw = nullptr;
  float * d_out = nullptr;
  cudaMalloc(&d_raw, raw.size());
  cudaMalloc(&d_out, plane * sizeof(float));
  cudaMemcpy(d_raw, raw.data(), raw.size(), cudaMemcpyHostToDevice);
  ViewResample r;
  r.src = d_raw;
  r.src_width = static_cast<int32_t>(nw);
  r.src_height = static_cast<int32_t>(nh);
  r.src_pitch = static_cast<int32_t>(nw * 3);
  r.x0 = 0.0f;
  r.y0 = 0.0f;
  r.x1 = static_cast<float>(nw);
  r.y1 = static_cast<float>(nh);
  r.filter = ViewFilter::kTriangle;
  r.rectify = true;
  r.native_width = static_cast<int32_t>(nw);
  r.native_height = static_cast<int32_t>(nh);
  r.p_fx = static_cast<float>(p[0]);
  r.p_cx = static_cast<float>(p[2]);
  r.p_fy = static_cast<float>(p[4]);
  r.p_cy = static_cast<float>(p[5]);
  r.k_fx = static_cast<float>(k[0]);
  r.k_cx = static_cast<float>(k[2]);
  r.k_fy = static_cast<float>(k[4]);
  r.k_cy = static_cast<float>(k[5]);
  r.k1 = static_cast<float>(d[0]);
  r.k2 = static_cast<float>(d[1]);
  r.p1 = static_cast<float>(d[2]);
  r.p2 = static_cast<float>(d[3]);
  r.k3 = static_cast<float>(d[4]);
  if (autoware::tensorrt_e2e::launch_camera_view_resample(r, d_out, static_cast<int32_t>(width), static_cast<int32_t>(height), nullptr) != cudaSuccess) return 3;
  cudaMemcpy(out.data(), d_out, plane * sizeof(float), cudaMemcpyDeviceToHost);
  double mean = 0.0, mx = 0.0;
  for (size_t i = 0; i < plane; ++i) {
    const double e = std::abs(static_cast<double>(out[i]) - ref[i]);
    mean += e;
    mx = std::max(mx, e);
  }
  mean /= static_cast<double>(plane);
  std::printf("rectifying resample vs OpenCV remap + resample: mean %.3f, max %.1f grey levels %s\n", mean, mx, mean < 1.0 ? "" : "FAIL");
  return mean < 1.0 ? 0 : 1;
}
