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

#include "autoware/sparsedrive/ros/online_map_markers.hpp"

#include <geometry_msgs/msg/point.hpp>
#include <std_msgs/msg/color_rgba.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

namespace autoware::sparsedrive
{
namespace
{

/// Line colors by class index, repeated past the last one.
std_msgs::msg::ColorRGBA class_color(const std::size_t label)
{
  constexpr std::array<std::array<float, 3>, 6> colors{{
    {1.0F, 0.6F, 0.0F},
    {1.0F, 0.15F, 0.15F},
    {0.2F, 0.9F, 0.3F},
    {0.2F, 0.6F, 1.0F},
    {0.9F, 0.3F, 0.9F},
    {0.9F, 0.9F, 0.2F},
  }};
  const auto & rgb = colors[label % colors.size()];
  std_msgs::msg::ColorRGBA color;
  color.r = rgb[0];
  color.g = rgb[1];
  color.b = rgb[2];
  color.a = 1.0F;
  return color;
}

}  // namespace

visualization_msgs::msg::MarkerArray to_online_map_markers(
  const std_msgs::msg::Header & header, const std::vector<online_map::Polyline> & polylines,
  const std::vector<std::string> & class_names, const float score_threshold)
{
  using visualization_msgs::msg::Marker;
  visualization_msgs::msg::MarkerArray markers;
  Marker clear;
  clear.header = header;
  clear.action = Marker::DELETEALL;
  markers.markers.push_back(clear);

  std::int32_t id = 0;
  for (const auto & polyline : polylines) {
    if (polyline.score < score_threshold) {
      continue;
    }
    const auto & class_name = class_names.at(polyline.label);
    Marker marker;
    marker.header = header;
    marker.ns = class_name;
    marker.id = id++;
    marker.type = Marker::LINE_STRIP;
    marker.action = Marker::ADD;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = 0.2;
    marker.color = class_color(polyline.label);
    std::ostringstream text;
    text << class_name << ' ' << std::fixed << std::setprecision(2) << polyline.score;
    marker.text = text.str();
    marker.points.reserve(polyline.points.size());
    for (const auto & xy : polyline.points) {
      geometry_msgs::msg::Point point;
      point.x = xy[0];
      point.y = xy[1];
      point.z = 0.0;
      marker.points.push_back(point);
    }
    markers.markers.push_back(marker);
  }
  return markers;
}

}  // namespace autoware::sparsedrive
