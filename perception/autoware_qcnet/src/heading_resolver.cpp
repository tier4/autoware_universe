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

#include "autoware/qcnet/heading_resolver.hpp"

#include <autoware_utils_geometry/geometry.hpp>
#include <autoware_utils_math/normalization.hpp>

#include <cmath>

namespace autoware::qcnet
{
namespace
{
// A heading change beyond this [rad] between two observations cannot be a physical turn; it is a
// reversal of the heading convention.
constexpr double kReversalThreshold = 3.0 * M_PI / 4.0;

double angle_between(const double a, const double b)
{
  return std::abs(autoware_utils_math::normalize_radian(a - b));
}
}  // namespace

HeadingResolver::HeadingResolver(const HeadingParams & params) : params_(params)
{
}

HeadingResolver::Result HeadingResolver::update(
  const autoware_perception_msgs::msg::TrackedObjectKinematics & kinematics, const double stamp)
{
  using autoware_perception_msgs::msg::TrackedObjectKinematics;
  const double raw =
    autoware_utils_geometry::get_rpy(kinematics.pose_with_covariance.pose.orientation).z;
  const auto & twist = kinematics.twist_with_covariance.twist.linear;

  Result result;
  if (kinematics.orientation_availability == TrackedObjectKinematics::SIGN_UNKNOWN) {
    if (!yaw_) {
      result.yaw = twist.x < -params_.min_speed ? raw + M_PI : raw;
      reverse_since_.reset();
    } else {
      // The direction along the axis that continues the previous heading, and the object's speed
      // along it.
      const bool along = angle_between(raw, *yaw_) <= M_PI / 2.0;
      result.yaw = along ? raw : raw + M_PI;
      const double speed = along ? twist.x : -twist.x;
      if (speed < -params_.min_speed) {
        if (!reverse_since_ || stamp < *reverse_since_) {
          reverse_since_ = stamp;
        }
        if (stamp - *reverse_since_ >= params_.flip_hold_time) {
          result.yaw += M_PI;
          result.reversed = true;
          reverse_since_.reset();
        }
      } else {
        reverse_since_.reset();
      }
    }
  } else if (kinematics.orientation_availability == TrackedObjectKinematics::UNAVAILABLE) {
    reverse_since_.reset();
    if (std::hypot(twist.x, twist.y) >= params_.min_speed) {
      result.yaw = raw + std::atan2(twist.y, twist.x);
    } else {
      result.yaw = yaw_ ? *yaw_ : raw;
    }
  } else {
    reverse_since_.reset();
    result.yaw = raw;
    result.reversed = yaw_ && angle_between(raw, *yaw_) > kReversalThreshold;
  }

  result.yaw = autoware_utils_math::normalize_radian(result.yaw);
  yaw_ = result.yaw;
  return result;
}
}  // namespace autoware::qcnet
