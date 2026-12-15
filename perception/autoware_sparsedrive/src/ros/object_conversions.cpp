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

#include "autoware/sparsedrive/ros/object_conversions.hpp"

#include <autoware/object_recognition_utils/object_classification.hpp>
#include <autoware/object_recognition_utils/object_recognition_utils.hpp>
#include <autoware_utils/geometry/geometry.hpp>
#include <rclcpp/duration.hpp>

#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <tf2/utils.h>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace autoware::sparsedrive
{

using Label = autoware_perception_msgs::msg::ObjectClassification;

void box3d_to_detected_object(
  const Box3D & box3d, const std::vector<std::uint8_t> & labels, const bool has_twist,
  autoware_perception_msgs::msg::DetectedObject & obj)
{
  obj.existence_probability = box3d.score;

  Label classification;
  classification.probability = 1.0F;
  if (box3d.label >= 0 && static_cast<std::size_t>(box3d.label) < labels.size()) {
    classification.label = labels[box3d.label];
  } else {
    classification.label = Label::UNKNOWN;
  }

  if (autoware::object_recognition_utils::isCarLikeVehicle(classification.label)) {
    obj.kinematics.orientation_availability =
      autoware_perception_msgs::msg::DetectedObjectKinematics::SIGN_UNKNOWN;
  }

  obj.classification.emplace_back(classification);

  const float yaw = box3d.yaw;
  obj.kinematics.pose_with_covariance.pose.position =
    autoware_utils::create_point(box3d.x, box3d.y, box3d.z);
  obj.kinematics.pose_with_covariance.pose.orientation =
    autoware_utils::create_quaternion_from_yaw(yaw);
  obj.shape.type = autoware_perception_msgs::msg::Shape::BOUNDING_BOX;
  obj.shape.dimensions =
    autoware_utils::create_translation(box3d.length, box3d.width, box3d.height);

  if (has_twist) {
    geometry_msgs::msg::Twist twist;
    twist.linear.x = std::cos(yaw) * box3d.vel_x + std::sin(yaw) * box3d.vel_y;
    twist.linear.y = -std::sin(yaw) * box3d.vel_x + std::cos(yaw) * box3d.vel_y;
    obj.kinematics.twist_with_covariance.twist = twist;
    obj.kinematics.has_twist = true;
  }
}

unique_identifier_msgs::msg::UUID track_uuid(
  const std::uint64_t session_id, const std::int64_t track_id)
{
  unique_identifier_msgs::msg::UUID uuid;
  const auto track = static_cast<std::uint64_t>(track_id);
  for (std::size_t byte = 0; byte < 8; ++byte) {
    const auto shift = 8 * byte;
    uuid.uuid[byte] = static_cast<std::uint8_t>(track >> shift);
    uuid.uuid[8 + byte] = static_cast<std::uint8_t>(session_id >> shift);
  }
  return uuid;
}

autoware_perception_msgs::msg::TrackedObject detected_object_to_tracked_object(
  const autoware_perception_msgs::msg::DetectedObject & detected_object,
  const unique_identifier_msgs::msg::UUID & object_id)
{
  autoware_perception_msgs::msg::TrackedObject tracked_object;
  tracked_object.object_id = object_id;
  tracked_object.existence_probability = detected_object.existence_probability;
  tracked_object.classification = detected_object.classification;
  tracked_object.kinematics.pose_with_covariance = detected_object.kinematics.pose_with_covariance;
  tracked_object.kinematics.twist_with_covariance =
    detected_object.kinematics.twist_with_covariance;
  tracked_object.kinematics.orientation_availability =
    detected_object.kinematics.orientation_availability;
  tracked_object.kinematics.is_stationary = false;
  tracked_object.shape = detected_object.shape;
  return tracked_object;
}

namespace
{

/// Yaw of the segment from one position to the next, or the given yaw for a standing step
double segment_yaw(const BevPoint & from, const BevPoint & to, const double standing_yaw)
{
  constexpr double min_step_length = 1e-3;
  const double dx = to[0] - from[0];
  const double dy = to[1] - from[1];
  return std::hypot(dx, dy) < min_step_length ? standing_yaw : std::atan2(dy, dx);
}

geometry_msgs::msg::Pose make_pose(const double x, const double y, const double z, const double yaw)
{
  geometry_msgs::msg::Pose pose;
  pose.position = autoware_utils::create_point(x, y, z);
  pose.orientation = autoware_utils::create_quaternion_from_yaw(yaw);
  return pose;
}

}  // namespace

autoware_perception_msgs::msg::PredictedObject tracked_object_to_predicted_object(
  const autoware_perception_msgs::msg::TrackedObject & tracked_object,
  const std::vector<motion::TrajectoryMode> & modes, const double step_seconds)
{
  autoware_perception_msgs::msg::PredictedObject predicted_object;
  predicted_object.object_id = tracked_object.object_id;
  predicted_object.existence_probability = tracked_object.existence_probability;
  predicted_object.classification = tracked_object.classification;
  predicted_object.shape = tracked_object.shape;
  auto & kinematics = predicted_object.kinematics;
  kinematics.initial_pose_with_covariance = tracked_object.kinematics.pose_with_covariance;
  kinematics.initial_twist_with_covariance = tracked_object.kinematics.twist_with_covariance;

  const auto & start_pose = tracked_object.kinematics.pose_with_covariance.pose;
  const double start_yaw = tf2::getYaw(start_pose.orientation);
  const BevPoint start{
    static_cast<float>(start_pose.position.x), static_cast<float>(start_pose.position.y)};
  kinematics.predicted_paths.reserve(modes.size());
  for (const auto & mode : modes) {
    autoware_perception_msgs::msg::PredictedPath path;
    path.confidence = mode.confidence;
    path.time_step = rclcpp::Duration::from_seconds(step_seconds);
    path.path.reserve(mode.positions.size() + 1);
    path.path.push_back(start_pose);
    double yaw = start_yaw;
    BevPoint previous = start;
    for (const auto & position : mode.positions) {
      yaw = segment_yaw(previous, position, yaw);
      path.path.push_back(make_pose(position[0], position[1], start_pose.position.z, yaw));
      previous = position;
    }
    kinematics.predicted_paths.push_back(std::move(path));
  }
  return predicted_object;
}

std::vector<std::uint8_t> object_labels(
  const std::vector<std::string> & class_names,
  const std::unordered_map<std::string, std::string> & class_mapping)
{
  static const std::unordered_map<std::string, std::uint8_t> label_by_name{
    {"UNKNOWN", Label::UNKNOWN},
    {"CAR", Label::CAR},
    {"TRUCK", Label::TRUCK},
    {"BUS", Label::BUS},
    {"TRAILER", Label::TRAILER},
    {"MOTORCYCLE", Label::MOTORCYCLE},
    {"BICYCLE", Label::BICYCLE},
    {"PEDESTRIAN", Label::PEDESTRIAN},
    {"ANIMAL", Label::ANIMAL},
    {"HAZARD", Label::HAZARD},
    {"OVER_DRIVABLE", Label::OVER_DRIVABLE},
    {"UNDER_DRIVABLE", Label::UNDER_DRIVABLE}};
  std::vector<std::uint8_t> labels;
  labels.reserve(class_names.size());
  for (const auto & class_name : class_names) {
    const auto mapped = class_mapping.find(class_name);
    if (mapped == class_mapping.end()) {
      throw std::runtime_error("class_mapping has no entry for class name '" + class_name + "'.");
    }
    const auto label = label_by_name.find(mapped->second);
    if (label == label_by_name.end()) {
      throw std::invalid_argument(
        "'" + mapped->second + "' of class '" + class_name +
        "' is not an ObjectClassification label.");
    }
    labels.push_back(label->second);
  }
  return labels;
}

}  // namespace autoware::sparsedrive
