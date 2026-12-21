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

#include "autoware/tensorrt_e2e/nav_map.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace autoware::tensorrt_e2e::nav_map
{

namespace
{
constexpr char MAGIC[8] = {'N', 'A', 'V', 'M', 'A', 'P', '0', '1'};

int64_t cell_key(const int64_t ix, const int64_t iy)
{
  return (ix << 32) ^ (iy & 0xffffffffLL);
}

template <typename T>
void read_into(std::ifstream & in, std::vector<T> & out, const size_t count, const std::string & path)
{
  out.resize(count);
  in.read(reinterpret_cast<char *>(out.data()), static_cast<std::streamsize>(count * sizeof(T)));
  if (!in) throw std::runtime_error("nav map " + path + ": truncated");
}

//! world -> ego of `pose` (`sd_map._to_ego`).
inline void to_ego(const Pose2 & p, const double wx, const double wy, double & ex, double & ey)
{
  const double dx = wx - p.x, dy = wy - p.y;
  ex = p.c * dx + p.s * dy;
  ey = -p.s * dx + p.c * dy;
}

//! ego -> world of `pose` (`sd_map._to_world`).
inline void to_world(const Pose2 & p, const double ex, const double ey, double & wx, double & wy)
{
  wx = p.x + p.c * ex - p.s * ey;
  wy = p.y + p.s * ex + p.c * ey;
}

//! `_with_steps`: one polyline of `points` (x, y) into rows of 5 (x, y, dx, dy, flag) at `out`.
void with_steps(
  const std::vector<double> & xy, const std::vector<uint8_t> & present, const int64_t points, const float flag_all,
  const std::vector<float> * flags, float * out)
{
  for (int64_t p = 0; p < points; ++p) {
    float * row = out + p * 5;
    row[0] = present[p] ? static_cast<float>(xy[2 * p]) : 0.0f;
    row[1] = present[p] ? static_cast<float>(xy[2 * p + 1]) : 0.0f;
    const bool both = p + 1 < points && present[p] && present[p + 1];
    row[2] = both ? static_cast<float>(xy[2 * (p + 1)] - xy[2 * p]) : 0.0f;
    row[3] = both ? static_cast<float>(xy[2 * (p + 1) + 1] - xy[2 * p + 1]) : 0.0f;
    row[4] = flags ? (*flags)[p] : flag_all;
  }
}

}  // namespace

NavMap NavMap::load(const std::string & path)
{
  std::ifstream in(path, std::ios::binary);
  if (!in) throw std::runtime_error("nav map " + path + ": cannot open");
  char magic[8];
  in.read(magic, 8);
  if (!in || std::memcmp(magic, MAGIC, 8) != 0) throw std::runtime_error("nav map " + path + ": not a NAVMAP01 file");
  int64_t header[3];
  in.read(reinterpret_cast<char *>(header), sizeof(header));
  if (!in || header[0] < 0 || header[1] < 2 || header[2] < 0) throw std::runtime_error("nav map " + path + ": bad header");
  NavMap map;
  const auto n = static_cast<size_t>(header[0]), m = static_cast<size_t>(header[2]);
  map.points_per_piece = header[1];
  read_into(in, map.pieces, n * map.points_per_piece * 2, path);
  read_into(in, map.piece_level, n, path);
  read_into(in, map.dense, m * 2, path);
  read_into(in, map.heading, m, path);
  read_into(in, map.dense_level, m, path);
  for (size_t i = 0; i < m; ++i) {
    const auto ix = static_cast<int64_t>(std::floor(map.dense[2 * i] / map.cell));
    const auto iy = static_cast<int64_t>(std::floor(map.dense[2 * i + 1] / map.cell));
    map.grid[cell_key(ix, iy)].push_back(static_cast<int32_t>(i));
  }
  return map;
}

void sd_inputs(
  const NavMap & map, const Pose2 & pose, const float * route_lanes, const int64_t routes, const int64_t points,
  const int64_t dim, const int64_t lanes, std::vector<float> & lanes_out, std::vector<float> & route_out)
{
  const int64_t pp = map.points_per_piece;
  if (pp != points) throw std::runtime_error("nav map pieces have " + std::to_string(pp) + " points, the lanes " + std::to_string(points));
  lanes_out.assign(static_cast<size_t>(lanes * points * 5), 0.0f);
  route_out.assign(static_cast<size_t>(routes * points * 5), 0.0f);

  // Lanes: the `lanes` pieces nearest by their middle point within SELECT_RADIUS_M, nearest first.
  std::vector<std::pair<double, int64_t>> near;
  const double r2 = SELECT_RADIUS_M * SELECT_RADIUS_M;
  for (size_t i = 0; i < map.num_pieces(); ++i) {
    const double * mid = &map.pieces[(i * pp + pp / 2) * 2];
    const double dx = mid[0] - pose.x, dy = mid[1] - pose.y;
    const double d2 = dx * dx + dy * dy;
    if (d2 < r2) near.emplace_back(d2, static_cast<int64_t>(i));
  }
  const size_t keep = std::min(near.size(), static_cast<size_t>(lanes));
  std::partial_sort(near.begin(), near.begin() + keep, near.end());
  std::vector<double> local(static_cast<size_t>(pp * 2));
  const std::vector<uint8_t> all(static_cast<size_t>(pp), 1);
  for (size_t k = 0; k < keep; ++k) {
    const int64_t i = near[k].second;
    for (int64_t p = 0; p < pp; ++p) {
      const double * w = &map.pieces[(i * pp + p) * 2];
      to_ego(pose, w[0], w[1], local[2 * p], local[2 * p + 1]);
    }
    with_steps(local, all, pp, map.piece_level[i] ? 1.0f : 0.0f, nullptr, &lanes_out[k * pp * 5]);
  }

  // Route: each present point moved onto the nearest road running its way.
  const double yaw = std::atan2(pose.s, pose.c);
  const double max_turn = SNAP_HEADING_DEG * M_PI / 180.0;
  const double snap2 = SNAP_RADIUS_M * SNAP_RADIUS_M;
  std::vector<double> snapped(static_cast<size_t>(points * 2));
  std::vector<uint8_t> present(static_cast<size_t>(points));
  std::vector<float> level(static_cast<size_t>(points));
  std::vector<std::pair<double, int32_t>> cand;
  for (int64_t r = 0; r < routes; ++r) {
    const float * seg = route_lanes + r * points * dim;
    for (int64_t p = 0; p < points; ++p) {
      const float * row = seg + p * dim;
      bool any = false;
      for (int64_t c = 0; c < std::min(dim, SEGMENT_GEOMETRY_DIM); ++c) any = any || row[c] != 0.0f;
      present[p] = any;
      snapped[2 * p] = static_cast<double>(row[0]);
      snapped[2 * p + 1] = static_cast<double>(row[1]);
      level[p] = 0.0f;
    }
    for (int64_t p = 0; p < points; ++p) {
      if (!present[p]) continue;
      const float * row = seg + p * dim;
      double sx = row[DELTA_X], sy = row[DELTA_Y];
      if (p == points - 1 && std::abs(sx) + std::abs(sy) <= 0.0) {
        // A segment's last point has no step; it runs the way its predecessor does.
        sx = seg[(p - 1) * dim + DELTA_X];
        sy = seg[(p - 1) * dim + DELTA_Y];
      }
      const double heading = std::atan2(sy, sx) + yaw;
      double wx, wy;
      to_world(pose, snapped[2 * p], snapped[2 * p + 1], wx, wy);
      cand.clear();
      const auto ix = static_cast<int64_t>(std::floor(wx / map.cell));
      const auto iy = static_cast<int64_t>(std::floor(wy / map.cell));
      for (int64_t gx = ix - 1; gx <= ix + 1; ++gx) {
        for (int64_t gy = iy - 1; gy <= iy + 1; ++gy) {
          const auto it = map.grid.find(cell_key(gx, gy));
          if (it == map.grid.end()) continue;
          for (const int32_t j : it->second) {
            const double dx = map.dense[2 * j] - wx, dy = map.dense[2 * j + 1] - wy;
            const double d2 = dx * dx + dy * dy;
            if (d2 < snap2) cand.emplace_back(d2, j);
          }
        }
      }
      if (cand.empty()) continue;  // no road near: the point stays, not lane-level
      const size_t k = std::min(cand.size(), static_cast<size_t>(SNAP_CANDIDATES));
      std::partial_sort(cand.begin(), cand.begin() + k, cand.end());
      int32_t chosen = cand[0].second;
      for (size_t q = 0; q < k; ++q) {
        double turn = std::fmod(map.heading[cand[q].second] - heading + M_PI / 2.0, M_PI);
        if (turn < 0.0) turn += M_PI;
        if (std::abs(turn - M_PI / 2.0) < max_turn) {
          chosen = cand[q].second;
          break;
        }
      }
      to_ego(pose, map.dense[2 * chosen], map.dense[2 * chosen + 1], snapped[2 * p], snapped[2 * p + 1]);
      level[p] = map.dense_level[chosen] ? 1.0f : 0.0f;
    }
    with_steps(snapped, present, points, 0.0f, &level, &route_out[r * points * 5]);
  }
}

void write_hd_slots(
  const std::vector<float> & sd, const int64_t rows, const int64_t points, const int64_t dim,
  const int64_t left_type_start, const int64_t right_type_start, std::vector<float> & out)
{
  out.assign(static_cast<size_t>(rows * points * dim), 0.0f);
  for (int64_t i = 0; i < rows * points; ++i) {
    const float * s = &sd[i * 5];
    float * o = &out[i * dim];
    for (int c = 0; c < 4; ++c) o[c] = s[c];
    o[left_type_start + 4] = s[4];
    o[right_type_start + 4] = s[4];
  }
}

void move_rows(
  std::vector<float> & values, const int64_t rows, const int64_t points, const int64_t dim, const double cos_rel,
  const double sin_rel, const double tx, const double ty,
  const std::vector<std::pair<int64_t, int64_t>> & vector_pairs)
{
  const int64_t geometry = std::min(dim, SEGMENT_GEOMETRY_DIM);
  for (int64_t i = 0; i < rows * points; ++i) {
    float * row = &values[i * dim];
    bool present = false;
    for (int64_t c = 0; c < geometry; ++c) present = present || row[c] != 0.0f;
    if (!present) continue;
    const double x = row[0], y = row[1];
    row[0] = static_cast<float>(cos_rel * x - sin_rel * y + tx);
    row[1] = static_cast<float>(sin_rel * x + cos_rel * y + ty);
    for (const auto & [a, b] : vector_pairs) {
      if (b >= dim) continue;
      const double vx = row[a], vy = row[b];
      row[a] = static_cast<float>(cos_rel * vx - sin_rel * vy);
      row[b] = static_cast<float>(sin_rel * vx + cos_rel * vy);
    }
  }
}

}  // namespace autoware::tensorrt_e2e::nav_map
