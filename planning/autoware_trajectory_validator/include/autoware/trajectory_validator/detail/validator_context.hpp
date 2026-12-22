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

#ifndef AUTOWARE__TRAJECTORY_VALIDATOR__DETAIL__VALIDATOR_CONTEXT_HPP_
#define AUTOWARE__TRAJECTORY_VALIDATOR__DETAIL__VALIDATOR_CONTEXT_HPP_

#include "autoware/trajectory_validator/detail/uuid_hash.hpp"

#include <autoware_perception_msgs/msg/predicted_objects.hpp>
#include <autoware_perception_msgs/msg/traffic_light_group_array.hpp>
#include <autoware_planning_msgs/msg/lanelet_route.hpp>
#include <geometry_msgs/msg/accel_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <lanelet2_core/LaneletMap.h>
#include <lanelet2_routing/Forward.h>

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>

namespace autoware::trajectory_validator
{

/** @brief World state snapshot passed to each validator plugin. */
struct ValidatorContext
{
  nav_msgs::msg::Odometry::ConstSharedPtr odometry;
  geometry_msgs::msg::AccelWithCovarianceStamped::ConstSharedPtr acceleration;
  std::shared_ptr<lanelet::LaneletMap> lanelet_map;
  lanelet::routing::RoutingGraphConstPtr routing_graph;  // built with lanelet_map
  autoware_perception_msgs::msg::PredictedObjects::ConstSharedPtr predicted_objects;
  autoware_perception_msgs::msg::PredictedObjects::ConstSharedPtr neural_network_predicted_objects;
  autoware_perception_msgs::msg::TrafficLightGroupArray::ConstSharedPtr traffic_light_signals;
  autoware_planning_msgs::msg::LaneletRoute::ConstSharedPtr route;
  sensor_msgs::msg::PointCloud2::ConstSharedPtr segmented_pointcloud;
  // Source prefix of the last published trajectory, up to the first '_'. Unset until the first
  // trajectory is published. TrajectorySelectorNode fills this; the switch check skips when it is
  // unset.
  std::optional<std::string> previous_selected_generator_name;
  // Generator id to full generator name for this validation cycle. Filled once from generator_info.
  // The switch check needs this map and the selector-filled previous source; if either is missing
  // the check skips.
  std::unordered_map<std::array<uint8_t, 16>, std::string, UuidHash> generator_names;
};

/**
 * @brief Source identity used for switch checks: the generator name up to the first '_'.
 *
 * `SafetyPlanner_Normal` and `SafetyPlanner_Cautious` both become `SafetyPlanner`. A name with no
 * '_' is returned unchanged.
 */
inline std::string generator_source_name(const std::string & generator_name)
{
  const auto separator = generator_name.find('_');
  if (separator == std::string::npos) {
    return generator_name;
  }
  return generator_name.substr(0, separator);
}

using FilterContext = ValidatorContext;
}  // namespace autoware::trajectory_validator

#endif  // AUTOWARE__TRAJECTORY_VALIDATOR__DETAIL__VALIDATOR_CONTEXT_HPP_
