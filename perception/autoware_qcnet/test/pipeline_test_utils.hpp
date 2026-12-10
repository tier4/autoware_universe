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

#ifndef PIPELINE_TEST_UTILS_HPP_
#define PIPELINE_TEST_UTILS_HPP_

#include <autoware_utils_geometry/geometry.hpp>
#include <rclcpp/time.hpp>

#include <autoware_perception_msgs/msg/tracked_objects.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include <lanelet2_core/LaneletMap.h>
#include <lanelet2_core/primitives/Lanelet.h>

#include <memory>
#include <vector>

namespace autoware::qcnet::test
{
using autoware_perception_msgs::msg::TrackedObject;
using autoware_perception_msgs::msg::TrackedObjects;
using nav_msgs::msg::Odometry;

/// One straight road lanelet from x = `x0` to `x1`.
inline lanelet::LaneletMapConstPtr straight_map(const double x0 = -50.0, const double x1 = 50.0)
{
  lanelet::Id id = 1;
  const auto pt = [&](double x, double y) { return lanelet::Point3d(id++, x, y, 0.0); };
  lanelet::LineString3d left(id++, {pt(x0, 2), pt(x1, 2)});
  lanelet::LineString3d right(id++, {pt(x0, -2), pt(x1, -2)});
  lanelet::Lanelet lanelet(id++, left, right, {{"subtype", "road"}});
  auto map = std::make_shared<lanelet::LaneletMap>();
  map->add(lanelet);
  return map;
}

inline TrackedObject object(
  const uint8_t uuid, const double x, const double y, const double yaw,
  const uint8_t label = autoware_perception_msgs::msg::ObjectClassification::CAR)
{
  TrackedObject obj;
  obj.object_id.uuid.fill(0);
  obj.object_id.uuid[0] = uuid;
  obj.kinematics.pose_with_covariance.pose.position.x = x;
  obj.kinematics.pose_with_covariance.pose.position.y = y;
  obj.kinematics.pose_with_covariance.pose.orientation =
    autoware_utils_geometry::create_quaternion_from_yaw(yaw);
  obj.kinematics.twist_with_covariance.twist.linear.x = 1.0;
  autoware_perception_msgs::msg::ObjectClassification c;
  c.label = label;
  c.probability = 1.0F;
  obj.classification = {c};
  return obj;
}

inline Odometry odometry(const double stamp, const double x)
{
  Odometry odom;
  odom.header.stamp = rclcpp::Time(static_cast<int64_t>(stamp * 1e9));
  odom.pose.pose.position.x = x;
  odom.pose.pose.orientation = autoware_utils_geometry::create_quaternion_from_yaw(0.0);
  return odom;
}

inline TrackedObjects frame(const double stamp, const std::vector<TrackedObject> & objects)
{
  TrackedObjects msg;
  msg.header.stamp = rclcpp::Time(static_cast<int64_t>(stamp * 1e9));
  msg.header.frame_id = "map";
  msg.objects = objects;
  return msg;
}
}  // namespace autoware::qcnet::test

#endif  // PIPELINE_TEST_UTILS_HPP_
