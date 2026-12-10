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

#include "autoware/qcnet/conversion.hpp"

#include <autoware/object_recognition_utils/object_classification.hpp>
#include <autoware_utils/ros/uuid_helper.hpp>
#include <autoware_utils_geometry/geometry.hpp>
#include <rclcpp/time.hpp>

#include <cmath>
#include <string>

namespace autoware::qcnet
{
std::string to_agent_id(const autoware_perception_msgs::msg::TrackedObject & object)
{
  return autoware_utils::to_hex_string(object.object_id);
}

AgentType to_agent_type(const autoware_perception_msgs::msg::TrackedObject & object)
{
  return to_agent_type(object_recognition_utils::getHighestProbLabel(object.classification));
}

bool is_predictable_label(const uint8_t label)
{
  using autoware_perception_msgs::msg::ObjectClassification;
  switch (label) {
    case ObjectClassification::UNKNOWN:
    case ObjectClassification::HAZARD:
    case ObjectClassification::OVER_DRIVABLE:
    case ObjectClassification::UNDER_DRIVABLE:
      return false;
    default:
      return true;
  }
}

bool is_predictable(const autoware_perception_msgs::msg::TrackedObject & object)
{
  return is_predictable_label(object_recognition_utils::getHighestProbLabel(object.classification));
}

double to_yaw(const autoware_perception_msgs::msg::TrackedObjectKinematics & kinematics)
{
  using autoware_perception_msgs::msg::TrackedObjectKinematics;
  const auto & twist = kinematics.twist_with_covariance.twist.linear;
  double yaw = autoware_utils_geometry::get_rpy(kinematics.pose_with_covariance.pose.orientation).z;
  if (kinematics.orientation_availability == TrackedObjectKinematics::SIGN_UNKNOWN) {
    if (twist.x < 0.0) {
      yaw += M_PI;
    }
  } else if (kinematics.orientation_availability == TrackedObjectKinematics::UNAVAILABLE) {
    constexpr double kMovingSpeed = 0.1;  // [m/s]
    if (std::hypot(twist.x, twist.y) >= kMovingSpeed) {
      yaw += std::atan2(twist.y, twist.x);
    }
  }
  return yaw;
}

AgentObservation to_observation(
  const autoware_perception_msgs::msg::TrackedObject & object, const double stamp)
{
  return to_observation(object, stamp, to_yaw(object.kinematics));
}

AgentObservation to_observation(
  const autoware_perception_msgs::msg::TrackedObject & object, const double stamp, const double yaw)
{
  const auto & pose = object.kinematics.pose_with_covariance.pose;
  // The twist is in the object frame of the tracker's pose (not the resolved heading `yaw`).
  const auto & twist = object.kinematics.twist_with_covariance.twist.linear;
  const double pose_yaw = autoware_utils_geometry::get_rpy(pose.orientation).z;
  const double c = std::cos(pose_yaw);
  const double s = std::sin(pose_yaw);
  return AgentObservation{
    stamp,
    pose.position.x,
    pose.position.y,
    pose.position.z,
    yaw,
    c * twist.x - s * twist.y,
    s * twist.x + c * twist.y};
}

AgentObservation to_observation(const nav_msgs::msg::Odometry & odometry)
{
  const auto & pose = odometry.pose.pose;
  const double stamp = rclcpp::Time(odometry.header.stamp).seconds();
  return AgentObservation{
    stamp, pose.position.x, pose.position.y, pose.position.z,
    autoware_utils_geometry::get_rpy(pose.orientation).z};
}
}  // namespace autoware::qcnet
