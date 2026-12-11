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

#ifndef AUTOWARE__TENSORRT_E2E__NAV_MAP_HPP_
#define AUTOWARE__TENSORRT_E2E__NAV_MAP_HPP_

#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

namespace autoware::tensorrt_e2e::nav_map
{

/**
 * @brief A navigation map in place of the HD map, as the planner was trained to read it
 *        (OnePlanner `oneplanner.data.sd_map`, `training.hd_map_free` + `training.sd_map_root`).
 *
 * The file (`.navmap`, written by OnePlanner's `export_nav_map.py` from the map area's npz) holds what
 * `SDMap.__init__` derives: the roads cut into directed pieces of 30 m with 20 points each and whether each is
 * lane-level (a Zenrin XD lane) or a road centreline (OSM), and the roads resampled every metre with their heading,
 * which the route snaps onto. Everything is in the HD map's local frame, double precision.
 */
struct NavMap
{
  int64_t points_per_piece{0};
  std::vector<double> pieces;  //!< [n, points_per_piece, 2]
  std::vector<uint8_t> piece_level;
  std::vector<double> dense;  //!< [m, 2]
  std::vector<double> heading;
  std::vector<uint8_t> dense_level;
  //! Dense points bucketed by `cell` metres, for the snap's radius query.
  double cell{20.0};
  std::unordered_map<int64_t, std::vector<int32_t>> grid;

  size_t num_pieces() const { return piece_level.size(); }
  size_t num_dense() const { return dense_level.size(); }
  /// @throws std::runtime_error when the file is missing or malformed.
  static NavMap load(const std::string & path);
};

//! A pose as the training code keeps it: x, y, cos(yaw), sin(yaw) in the map frame.
struct Pose2
{
  double x, y, c, s;
};

constexpr double SELECT_RADIUS_M = 150.0;
constexpr double SNAP_RADIUS_M = 20.0;
constexpr double SNAP_HEADING_DEG = 30.0;
constexpr int64_t SNAP_CANDIDATES = 32;
//! The lane tensors' layout (t4_e2e_devkit constants): x, y, dx, dy first; the geometry block is 8 wide.
constexpr int64_t SEGMENT_GEOMETRY_DIM = 8;
constexpr int64_t DELTA_X = 2;
constexpr int64_t DELTA_Y = 3;

/**
 * @brief `sd_inputs(sd, pose, route_lanes, rng=None)`: the roads near `pose` as `[lanes, P, 5]` and the route snapped
 *        onto them as `[routes, P, 5]`, both in `pose`'s ego frame: x, y, dx, dy, then 1 on a lane-level piece /
 *        a route point that landed on one.
 * @param route_lanes the HD route tensor `[routes, P, dim]` in `pose`'s ego frame (row-major, float32).
 */
void sd_inputs(
  const NavMap & map, const Pose2 & pose, const float * route_lanes, int64_t routes, int64_t points,
  int64_t dim, int64_t lanes, std::vector<float> & lanes_out, std::vector<float> & route_out);

/**
 * @brief Write navigation-map tensors into the planner's HD-map slots as `strip_hd_map` does
 *        (OnePlanner `conditioning_dropout.strip_hd_map`): `out` `[rows, P, dim]` is zeroed and gets
 *        `sd` `[rows, P, 5]`'s x, y, dx, dy and, in both line-type columns `left_type_start + 4` and
 *        `right_type_start + 4`, its lane-level flag.
 */
void write_hd_slots(
  const std::vector<float> & sd, int64_t rows, int64_t points, int64_t dim, int64_t left_type_start,
  int64_t right_type_start, std::vector<float> & out);

/**
 * @brief `reexpress_map` on one `[rows, P, dim]` lane tensor: present points (any of the first
 *        `min(dim, SEGMENT_GEOMETRY_DIM)` columns non-zero) moved by the rigid transform (`cos`, `sin`, `tx`, `ty`):
 *        x, y rotated and translated, the vector pairs `vector_pairs` rotated; padding stays zero.
 */
void move_rows(
  std::vector<float> & values, int64_t rows, int64_t points, int64_t dim, double cos_rel, double sin_rel,
  double tx, double ty, const std::vector<std::pair<int64_t, int64_t>> & vector_pairs);

}  // namespace autoware::tensorrt_e2e::nav_map

#endif  // AUTOWARE__TENSORRT_E2E__NAV_MAP_HPP_
