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

#ifndef AUTOWARE__QCNET__HEADING_RESOLVER_HPP_
#define AUTOWARE__QCNET__HEADING_RESOLVER_HPP_

#include <autoware_perception_msgs/msg/tracked_object_kinematics.hpp>

#include <optional>

namespace autoware::qcnet
{
struct HeadingParams
{
  double min_speed{0.5};       // [m/s] slower velocities never decide the heading
  double flip_hold_time{0.3};  // [s] reverse motion must last this long to flip a SIGN_UNKNOWN axis
};

/**
 * Per-agent heading over time. The network predicts in the frame of the target's current heading,
 * so a heading that flips or wobbles from frame to frame rotates the whole prediction with it.
 *
 * - AVAILABLE: the tracker's orientation.
 * - SIGN_UNKNOWN: the direction along the tracker's axis closest to the previous heading; it is
 *   reversed only after the object has moved backwards along it faster than `min_speed` for
 *   `flip_hold_time`. The first observation takes the backwards direction when already moving so.
 * - UNAVAILABLE: the velocity direction when faster than `min_speed`, else the previous heading
 *   (the tracker's orientation for the first observation).
 */
class HeadingResolver
{
public:
  struct Result
  {
    double yaw{0.0};  // [rad] in the map frame
    /// The heading convention was reversed (a confirmed SIGN_UNKNOWN flip, or a tracker correction
    /// of an AVAILABLE orientation): the agent's buffered headings should be reversed too.
    bool reversed{false};
  };

  explicit HeadingResolver(const HeadingParams & params);

  Result update(
    const autoware_perception_msgs::msg::TrackedObjectKinematics & kinematics, double stamp);

private:
  HeadingParams params_;
  std::optional<double> yaw_;            // last resolved heading
  std::optional<double> reverse_since_;  // [s] start of the ongoing backwards motion
};
}  // namespace autoware::qcnet

#endif  // AUTOWARE__QCNET__HEADING_RESOLVER_HPP_
