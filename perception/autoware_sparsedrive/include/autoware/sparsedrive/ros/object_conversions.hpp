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

#ifndef AUTOWARE__SPARSEDRIVE__ROS__OBJECT_CONVERSIONS_HPP_
#define AUTOWARE__SPARSEDRIVE__ROS__OBJECT_CONVERSIONS_HPP_

#include "autoware/sparsedrive/motion/postprocess.hpp"
#include "autoware/sparsedrive/utils.hpp"

#include <autoware_perception_msgs/msg/detected_object.hpp>
#include <autoware_perception_msgs/msg/predicted_object.hpp>
#include <autoware_perception_msgs/msg/tracked_object.hpp>
#include <unique_identifier_msgs/msg/uuid.hpp>

#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

namespace autoware::sparsedrive
{
/**
 * @brief Convert a decoded detection box into a DetectedObject message.
 *
 * @param box3d Decoded detection box.
 * @param labels ObjectClassification label of every detection class, indexed by box label.
 * @param has_twist Whether to populate the object twist from box velocity.
 * @param obj Output object to fill.
 */
void box3d_to_detected_object(
  const Box3D & box3d, const std::vector<std::uint8_t> & labels, bool has_twist,
  autoware_perception_msgs::msg::DetectedObject & obj);

/**
 * @brief Identifier of a track of the Sparse4D head.
 *
 * @param session_id Identifier of the node session, the trailing 8 bytes.
 * @param track_id Track id within the session, the leading 8 bytes.
 * @return Identifier of the track.
 */
unique_identifier_msgs::msg::UUID track_uuid(std::uint64_t session_id, std::int64_t track_id);

/**
 * @brief Convert a detected object of a tracked instance into a TrackedObject message.
 *
 * @param detected_object Detected object of the instance.
 * @param object_id Identifier of the instance track.
 * @return Tracked object with the pose, twist, shape and classification of the detection.
 */
autoware_perception_msgs::msg::TrackedObject detected_object_to_tracked_object(
  const autoware_perception_msgs::msg::DetectedObject & detected_object,
  const unique_identifier_msgs::msg::UUID & object_id);

/**
 * @brief Convert a tracked instance and its predicted trajectories into a PredictedObject message.
 *
 * Every mode becomes a predicted path that starts at the current box pose, keeps the box height
 * and heads along its own motion.
 *
 * @param tracked_object Tracked object of the instance.
 * @param modes Trajectory modes of the instance, positions in the frame of the object pose.
 * @param step_seconds Time between two trajectory positions.
 * @return Predicted object with the tracked state and one path per mode.
 */
autoware_perception_msgs::msg::PredictedObject tracked_object_to_predicted_object(
  const autoware_perception_msgs::msg::TrackedObject & tracked_object,
  const std::vector<motion::TrajectoryMode> & modes, double step_seconds);

/**
 * @brief The ObjectClassification label every detection class is published with.
 *
 * @param class_names Detection class names, indexed by model output label.
 * @param class_mapping Class name to ObjectClassification label name, it may hold more classes.
 * @return One label per class name.
 * @throws std::runtime_error If a class name has no entry in the mapping.
 * @throws std::invalid_argument If a mapped value is not an ObjectClassification label name.
 */
std::vector<std::uint8_t> object_labels(
  const std::vector<std::string> & class_names,
  const std::unordered_map<std::string, std::string> & class_mapping);

}  // namespace autoware::sparsedrive

#endif  // AUTOWARE__SPARSEDRIVE__ROS__OBJECT_CONVERSIONS_HPP_
