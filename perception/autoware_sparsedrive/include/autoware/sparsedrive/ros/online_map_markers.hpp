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

#ifndef AUTOWARE__SPARSEDRIVE__ROS__ONLINE_MAP_MARKERS_HPP_
#define AUTOWARE__SPARSEDRIVE__ROS__ONLINE_MAP_MARKERS_HPP_

#include "autoware/sparsedrive/online_map/postprocess.hpp"
#include "autoware/sparsedrive/visibility_control.hpp"

#include <std_msgs/msg/header.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <string>
#include <vector>

namespace autoware::sparsedrive
{

/**
 * @brief The polylines of the online map head as markers.
 *
 * The array starts with a DELETEALL marker, so the polylines of the last frame disappear, then
 * holds one LINE_STRIP marker per polyline scored at least score_threshold, colored by class. The
 * namespace of a marker is its class name and its text the class and the score. The points lie in
 * the frame of the header at z = 0.
 */
SPARSEDRIVE_PUBLIC visualization_msgs::msg::MarkerArray to_online_map_markers(
  const std_msgs::msg::Header & header, const std::vector<online_map::Polyline> & polylines,
  const std::vector<std::string> & class_names, float score_threshold);

}  // namespace autoware::sparsedrive

#endif  // AUTOWARE__SPARSEDRIVE__ROS__ONLINE_MAP_MARKERS_HPP_
