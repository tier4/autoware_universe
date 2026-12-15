// Copyright 2025 TIER IV, Inc.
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

#ifndef AUTOWARE__SPARSEDRIVE__UTILS_HPP_
#define AUTOWARE__SPARSEDRIVE__UTILS_HPP_

#include <Eigen/Geometry>

#include <array>
#include <chrono>
#include <cstdint>
#include <stdexcept>

namespace autoware::sparsedrive
{

/**
 * @brief Box record shared by the decoding of the detection head, the tracking and the ROS
 * conversion.
 *
 * The center is the box center, the velocity is expressed in the lidar frame. A box carries the
 * query it was decoded from and its track, -1 without one.
 */
struct Box3D
{
  int label{-1};
  float score{0.0f};
  float x{0.0f};
  float y{0.0f};
  float z{0.0f};
  float length{0.0f};
  float width{0.0f};
  float height{0.0f};
  float yaw{0.0f};
  float vel_x{0.0f};
  float vel_y{0.0f};
  std::int64_t track_id{-1};     // -1 when the box holds no track
  std::int64_t query_index{-1};  // query of the Sparse4D head the box was decoded from, else -1
};

/// Pose of the reference sensor frame of one model frame in the world frame, at the frame stamp.
/// The reference frame is the lidar frame of a lidar-triggered frame.
struct StampedEgoPose
{
  double stamp_seconds;
  Eigen::Isometry3d lidar_to_world;
};

/// BEV position in meters in the frame of the point cloud.
using BevPoint = std::array<float, 2>;

/// Wall time of consecutive laps in milliseconds.
class LapTimer
{
public:
  LapTimer() : start_(std::chrono::steady_clock::now()) {}

  /// Milliseconds since the last lap or the construction, which starts the next lap.
  double lap_ms()
  {
    const auto now = std::chrono::steady_clock::now();
    const std::chrono::duration<double, std::milli> elapsed = now - start_;
    start_ = now;
    return elapsed.count();
  }

private:
  std::chrono::steady_clock::time_point start_;
};

// cspell: ignore divup
template <typename T1, typename T2>
unsigned int divup(const T1 a, const T2 b)
{
  if (a == 0) {
    throw std::runtime_error("A dividend of divup isn't positive.");
  }
  if (b == 0) {
    throw std::runtime_error("A divisor of divup isn't positive.");
  }

  return (a + b - 1) / b;
}

}  // namespace autoware::sparsedrive

#endif  // AUTOWARE__SPARSEDRIVE__UTILS_HPP_
