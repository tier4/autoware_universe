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

#ifndef AUTOWARE__QCNET__CONVERSION_HPP_
#define AUTOWARE__QCNET__CONVERSION_HPP_

#include "autoware/qcnet/agent_history.hpp"

#include <autoware_perception_msgs/msg/tracked_object.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include <string>

namespace autoware::qcnet
{
/// Hex string of the object's UUID, used as the agent id.
std::string to_agent_id(const autoware_perception_msgs::msg::TrackedObject & object);

/// Agent type of a tracked object from its most likely classification.
AgentType to_agent_type(const autoware_perception_msgs::msg::TrackedObject & object);

/// Whether QCNet should predict an object with this most likely label. UNKNOWN, HAZARD,
/// OVER_DRIVABLE and UNDER_DRIVABLE objects are published without predicted paths.
bool is_predictable_label(uint8_t label);
bool is_predictable(const autoware_perception_msgs::msg::TrackedObject & object);

/**
 * Yaw [rad] of a tracked object in the map frame. When the orientation sign is unknown and the
 * object moves backwards, the heading is flipped; when the orientation is unavailable and the
 * object moves, the velocity direction is used.
 */
double to_yaw(const autoware_perception_msgs::msg::TrackedObjectKinematics & kinematics);

AgentObservation to_observation(
  const autoware_perception_msgs::msg::TrackedObject & object, double stamp);

/// Observation with a heading resolved elsewhere (see `HeadingResolver`).
AgentObservation to_observation(
  const autoware_perception_msgs::msg::TrackedObject & object, double stamp, double yaw);

AgentObservation to_observation(const nav_msgs::msg::Odometry & odometry);
}  // namespace autoware::qcnet

#endif  // AUTOWARE__QCNET__CONVERSION_HPP_
