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

#include "autoware/trajectory_validator/filters/safety/uncrossable_boundary_departure.hpp"

#include <autoware/vehicle_info_utils/vehicle_info.hpp>

#include <geometry_msgs/msg/accel_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include <gtest/gtest.h>
#include <lanelet2_core/LaneletMap.h>
#include <lanelet2_core/primitives/LineString.h>

#include <limits>
#include <memory>

namespace
{
using autoware::trajectory_validator::FilterContext;
using autoware::trajectory_validator::plugin::CandidateTrajectory;
using autoware::trajectory_validator::plugin::safety::UncrossableBoundaryDepartureFilter;

// The left side of the footprint is at y = 0.82 + 1.0 = 1.82 (half of the tread plus the left
// overhang), so it is 0.18 m from the border at y = 2.0. The vehicle is 1.64 + 1.0 + 1.0 = 3.64 m
// wide.
autoware::vehicle_info_utils::VehicleInfo create_vehicle_info()
{
  constexpr double wheel_radius_m = 0.383;
  constexpr double wheel_width_m = 0.235;
  constexpr double wheel_base_m = 2.79;
  constexpr double wheel_tread_m = 1.64;
  constexpr double front_overhang_m = 1.0;
  constexpr double rear_overhang_m = 1.1;
  constexpr double left_overhang_m = 1.0;
  constexpr double right_overhang_m = 1.0;
  constexpr double vehicle_height_m = 2.5;
  constexpr double max_steer_angle_rad = 0.70;
  return autoware::vehicle_info_utils::createVehicleInfo(
    wheel_radius_m, wheel_width_m, wheel_base_m, wheel_tread_m, front_overhang_m, rear_overhang_m,
    left_overhang_m, right_overhang_m, vehicle_height_m, max_steer_angle_rad);
}

std::shared_ptr<lanelet::LaneletMap> create_map_with_left_border(const double border_z)
{
  auto map = std::make_shared<lanelet::LaneletMap>();
  lanelet::Point3d p1(lanelet::utils::getId(), -100.0, 2.0, border_z);
  lanelet::Point3d p2(lanelet::utils::getId(), 100.0, 2.0, border_z);
  lanelet::LineString3d border(lanelet::utils::getId(), {p1, p2});
  border.attributes()[lanelet::AttributeName::Type] = "road_border";
  map->add(border);
  return map;
}

FilterContext create_context(const std::shared_ptr<lanelet::LaneletMap> & map)
{
  auto odometry = std::make_shared<nav_msgs::msg::Odometry>();
  odometry->pose.pose.orientation.w = 1.0;

  FilterContext context;
  context.odometry = odometry;
  context.acceleration = std::make_shared<geometry_msgs::msg::AccelWithCovarianceStamped>();
  context.lanelet_map = map;
  return context;
}

CandidateTrajectory create_straight_candidate()
{
  CandidateTrajectory candidate;
  for (int i = 0; i < 5; ++i) {
    autoware_planning_msgs::msg::TrajectoryPoint point;
    point.pose.position.x = 5.0 * i;
    point.pose.orientation.w = 1.0;
    point.time_from_start.nanosec = static_cast<uint32_t>(i * 500'000'000U);
    candidate.points.push_back(point);
  }
  return candidate;
}

validator::Params create_low_boundary_params(const double left_offset_m)
{
  validator::Params params;
  params.boundary_departure.boundary_types = {"road_border"};
  params.boundary_departure.low_boundary.height_threshold_m = 0.3;
  params.boundary_departure.low_boundary.footprint_offset.left_m = left_offset_m;
  return params;
}

double get_lat_dist_metric(const autoware::trajectory_validator::plugin::ValidationResult & result)
{
  for (const auto & metric : result.metrics) {
    if (metric.metric_name == "lat_dist_to_uncrossable_bound") {
      return metric.metric_value;
    }
  }
  return std::numeric_limits<double>::quiet_NaN();
}
}  // namespace

TEST(UncrossableBoundaryDepartureFilterTest, LowBoundaryUsesFootprintOffsetFromParameters)
{
  // Arrange: a border at z = 0.15 is lower than the 0.3 m threshold, so it is a low boundary.
  UncrossableBoundaryDepartureFilter filter;
  filter.set_vehicle_info(create_vehicle_info());
  filter.update_parameters(create_low_boundary_params(-0.1));
  const auto context = create_context(create_map_with_left_border(0.15));

  // Act:
  const auto result = filter.is_feasible(create_straight_candidate(), context);

  // Assert: the left offset of -0.1 m moves the left side to y = 1.72, so 2.0 - 1.72 = 0.28.
  ASSERT_TRUE(result.has_value());
  EXPECT_NEAR(get_lat_dist_metric(result.value()), 0.28, 1e-6);
}

TEST(UncrossableBoundaryDepartureFilterTest, InvalidFootprintOffsetReturnsError)
{
  // Arrange: offsets of -2.0 m on the left and the right make the width 3.64 - 4.0 = -0.36 m.
  UncrossableBoundaryDepartureFilter filter;
  filter.set_vehicle_info(create_vehicle_info());
  auto params = create_low_boundary_params(-2.0);
  params.boundary_departure.low_boundary.footprint_offset.right_m = -2.0;
  filter.update_parameters(params);
  const auto context = create_context(create_map_with_left_border(0.15));

  // Act:
  const auto result = filter.is_feasible(create_straight_candidate(), context);

  // Assert: the filter reports an error instead of a crash.
  EXPECT_FALSE(result.has_value());
}

TEST(UncrossableBoundaryDepartureFilterTest, InvalidFootprintOffsetUpdateReturnsError)
{
  // Arrange: the filter first runs with a valid offset, so the checker exists.
  UncrossableBoundaryDepartureFilter filter;
  filter.set_vehicle_info(create_vehicle_info());
  filter.update_parameters(create_low_boundary_params(-0.1));
  const auto context = create_context(create_map_with_left_border(0.15));
  ASSERT_TRUE(filter.is_feasible(create_straight_candidate(), context).has_value());

  auto invalid_params = create_low_boundary_params(-2.0);
  invalid_params.boundary_departure.low_boundary.footprint_offset.right_m = -2.0;

  // Act: a runtime update to an invalid offset.
  filter.update_parameters(invalid_params);
  const auto result = filter.is_feasible(create_straight_candidate(), context);

  // Assert: the filter reports an error instead of a crash.
  EXPECT_FALSE(result.has_value());
}
