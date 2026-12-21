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

// nav_map_standalone <map.navmap> <map.golden>: nav_map::sd_inputs against OnePlanner's sd_inputs on the cases
// export_nav_map.py --golden wrote. Exit 0 when every case agrees.

#include "autoware/tensorrt_e2e/nav_map.hpp"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

using autoware::tensorrt_e2e::nav_map::NavMap;
using autoware::tensorrt_e2e::nav_map::Pose2;

int main(int argc, char ** argv)
{
  if (argc != 3) {
    std::fprintf(stderr, "usage: %s <map.navmap> <map.golden>\n", argv[0]);
    return 2;
  }
  const auto t0 = std::chrono::steady_clock::now();
  const NavMap map = NavMap::load(argv[1]);
  const double load_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  std::ifstream in(argv[2], std::ios::binary);
  char magic[8];
  in.read(magic, 8);
  if (!in || std::memcmp(magic, "NAVGOLD1", 8) != 0) {
    std::fprintf(stderr, "not a golden file\n");
    return 2;
  }
  int64_t h[5];
  in.read(reinterpret_cast<char *>(h), sizeof(h));
  const int64_t cases = h[0], routes = h[1], points = h[2], dim = h[3], lanes = h[4];
  std::vector<float> route(routes * points * dim), lanes_ref(lanes * points * 5), route_ref(routes * points * 5);
  std::vector<float> lanes_out, route_out;
  int failed = 0;
  double worst_lane = 0.0, worst_route = 0.0, total_ms = 0.0;
  int64_t level_mismatch = 0;
  for (int64_t c = 0; c < cases; ++c) {
    double pose[4];
    in.read(reinterpret_cast<char *>(pose), sizeof(pose));
    in.read(reinterpret_cast<char *>(route.data()), route.size() * sizeof(float));
    in.read(reinterpret_cast<char *>(lanes_ref.data()), lanes_ref.size() * sizeof(float));
    in.read(reinterpret_cast<char *>(route_ref.data()), route_ref.size() * sizeof(float));
    if (!in) {
      std::fprintf(stderr, "golden truncated at case %ld\n", c);
      return 2;
    }
    const auto s = std::chrono::steady_clock::now();
    autoware::tensorrt_e2e::nav_map::sd_inputs(
      map, Pose2{pose[0], pose[1], pose[2], pose[3]}, route.data(), routes, points, dim, lanes, lanes_out, route_out);
    total_ms += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - s).count();
    double dl = 0.0, dr = 0.0;
    for (size_t i = 0; i < lanes_ref.size(); ++i) dl = std::max(dl, std::abs(double(lanes_out[i]) - lanes_ref[i]));
    for (size_t i = 0; i < route_ref.size(); ++i) {
      if (i % 5 == 4 && route_out[i] != route_ref[i]) ++level_mismatch;
      dr = std::max(dr, std::abs(double(route_out[i]) - route_ref[i]));
    }
    worst_lane = std::max(worst_lane, dl);
    worst_route = std::max(worst_route, dr);
    if (dl > 1e-3 || dr > 1e-3) {
      if (failed < 5) std::fprintf(stderr, "case %ld: lanes max %.4g, route max %.4g\n", c, dl, dr);
      ++failed;
    }
  }
  std::printf(
    "%ld cases: %d over 1e-3; worst lanes %.3g m, route %.3g m; level flags differing %ld; map load %.2f s, "
    "%.2f ms per call\n",
    cases, failed, worst_lane, worst_route, level_mismatch, load_s, total_ms / static_cast<double>(cases));
  return failed == 0 ? 0 : 1;
}
