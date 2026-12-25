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

#include "autoware/trajectory_validator/detail/risk_utils.hpp"
#include "autoware/trajectory_validator/filters/safety/trajectory_feasibility_filter.hpp"

#include <tf2/LinearMath/Quaternion.hpp>

#include <geometry_msgs/msg/accel_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <unique_identifier_msgs/msg/uuid.hpp>

#include <gtest/gtest.h>
#include <lanelet2_core/LaneletMap.h>
#include <lanelet2_core/primitives/Lanelet.h>
#include <lanelet2_core/primitives/LineString.h>
#include <tf2/LinearMath/Quaternion.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <vector>

namespace
{
autoware_planning_msgs::msg::TrajectoryPoint create_trajectory_point(
  double x, double y, double z, double vx, double vy, double time_from_start_sec,
  double heading_rate_rps = 0.0, double acceleration_mps2 = 0.0, double yaw = 0.0)
{
  autoware_planning_msgs::msg::TrajectoryPoint point;
  point.pose.position.x = x;
  point.pose.position.y = y;
  point.pose.position.z = z;
  point.longitudinal_velocity_mps = vx;
  point.lateral_velocity_mps = vy;
  point.heading_rate_rps = heading_rate_rps;
  point.acceleration_mps2 = acceleration_mps2;
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, yaw);
  point.pose.orientation = tf2::toMsg(q);
  point.time_from_start.sec = static_cast<int32_t>(time_from_start_sec);
  point.time_from_start.nanosec =
    static_cast<uint32_t>((time_from_start_sec - static_cast<int32_t>(time_from_start_sec)) * 1e9);
  return point;
}

// Densely sampled (1 cm) straight trajectory with a sub-millimeter lateral jitter, as seen right
// after the vehicle starts moving. The jitter has period 3 so that points one meter apart are not
// trivially collinear.
std::vector<autoware_planning_msgs::msg::TrajectoryPoint>
create_dense_straight_trajectory_with_jitter(const double velocity, const double length = 3.0)
{
  constexpr double interval = 0.01;  // [m]
  constexpr double jitter = 0.0005;  // [m]
  std::vector<autoware_planning_msgs::msg::TrajectoryPoint> traj_points;
  const auto num_points = static_cast<size_t>(std::round(length / interval)) + 1;
  for (size_t i = 0; i < num_points; ++i) {
    const double x = interval * static_cast<double>(i);
    const double y = (i % 3 == 0) ? jitter : (i % 3 == 1) ? -jitter : 0.0;
    traj_points.push_back(create_trajectory_point(x, y, 0.0, velocity, 0.0, x / velocity));
  }
  return traj_points;
}

// Densely sampled (1 cm) trajectory: `straight_length` of straight line followed by a circular arc
// of radius `radius` and length `arc_length`, driven at constant `velocity`.
std::vector<autoware_planning_msgs::msg::TrajectoryPoint> create_dense_straight_then_arc_trajectory(
  const double straight_length, const double radius, const double arc_length, const double velocity)
{
  constexpr double interval = 0.01;  // [m]
  std::vector<autoware_planning_msgs::msg::TrajectoryPoint> traj_points;
  for (double s = 0.0; s <= straight_length + arc_length + 1e-9; s += interval) {
    double x = s;
    double y = 0.0;
    if (s > straight_length) {
      const double theta = (s - straight_length) / radius;
      x = straight_length + radius * std::sin(theta);
      y = radius * (1.0 - std::cos(theta));
    }
    traj_points.push_back(create_trajectory_point(x, y, 0.0, velocity, 0.0, s / velocity));
  }
  return traj_points;
}

lanelet::Lanelet create_straight_lanelet(
  const double left_bound_y = -2.0, const double right_bound_y = 2.0)
{
  lanelet::Point3d left_start(lanelet::utils::getId(), 0.0, left_bound_y, 0.0);
  lanelet::Point3d left_end(lanelet::utils::getId(), 20.0, left_bound_y, 0.0);
  lanelet::Point3d right_start(lanelet::utils::getId(), 0.0, right_bound_y, 0.0);
  lanelet::Point3d right_end(lanelet::utils::getId(), 20.0, right_bound_y, 0.0);

  lanelet::LineString3d left_bound(lanelet::utils::getId(), {left_start, left_end});
  lanelet::LineString3d right_bound(lanelet::utils::getId(), {right_start, right_end});

  lanelet::Lanelet lanelet(lanelet::utils::getId(), left_bound, right_bound);
  lanelet.setAttribute("subtype", "road");

  return lanelet;
}

// A crosswalk crossing `create_straight_lanelet()` perpendicularly, centered at `center_x`.
lanelet::Lanelet create_crosswalk_lanelet(const double center_x)
{
  lanelet::Point3d left_start(lanelet::utils::getId(), center_x - 1.0, -4.0, 0.0);
  lanelet::Point3d left_end(lanelet::utils::getId(), center_x - 1.0, 4.0, 0.0);
  lanelet::Point3d right_start(lanelet::utils::getId(), center_x + 1.0, -4.0, 0.0);
  lanelet::Point3d right_end(lanelet::utils::getId(), center_x + 1.0, 4.0, 0.0);

  lanelet::LineString3d left_bound(lanelet::utils::getId(), {left_start, left_end});
  lanelet::LineString3d right_bound(lanelet::utils::getId(), {right_start, right_end});

  lanelet::Lanelet lanelet(lanelet::utils::getId(), left_bound, right_bound);
  lanelet.setAttribute("subtype", "crosswalk");

  return lanelet;
}

std::shared_ptr<lanelet::LaneletMap> create_lanelet_map_with_speed_limit(
  const double speed_limit_kmph)
{
  auto lanelet = create_straight_lanelet();
  lanelet.setAttribute("speed_limit", std::to_string(speed_limit_kmph));

  return lanelet::utils::createMap({lanelet});
}

std::shared_ptr<lanelet::LaneletMap> create_lanelet_map_with_overlapping_roads(
  const double nearer_speed_limit_kmph, const double farther_speed_limit_kmph)
{
  auto nearer_road = create_straight_lanelet();
  nearer_road.setAttribute("speed_limit", std::to_string(nearer_speed_limit_kmph));

  // This road overlaps the nearer road in y=[1.6, 2.0].
  auto farther_road = create_straight_lanelet(1.6, 5.6);
  farther_road.setAttribute("speed_limit", std::to_string(farther_speed_limit_kmph));

  return lanelet::utils::createMap({nearer_road, farther_road});
}

std::shared_ptr<lanelet::LaneletMap> create_lanelet_map_without_speed_limit()
{
  return lanelet::utils::createMap({create_straight_lanelet()});
}

// The crosswalk is the only lanelet on the map, so no road speed limit is available at all.
std::shared_ptr<lanelet::LaneletMap> create_crosswalk_only_lanelet_map(
  const double speed_limit_kmph)
{
  auto crosswalk = create_crosswalk_lanelet(5.0);
  crosswalk.setAttribute("speed_limit", std::to_string(speed_limit_kmph));

  return lanelet::utils::createMap({crosswalk});
}

// The crosswalk overlaps the road lanelet and declares a lower speed limit than the road.
std::shared_ptr<lanelet::LaneletMap> create_lanelet_map_with_road_and_crosswalk(
  const double road_speed_limit_kmph, const double crosswalk_speed_limit_kmph)
{
  auto road = create_straight_lanelet();
  road.setAttribute("speed_limit", std::to_string(road_speed_limit_kmph));

  auto crosswalk = create_crosswalk_lanelet(5.0);
  crosswalk.setAttribute("speed_limit", std::to_string(crosswalk_speed_limit_kmph));

  return lanelet::utils::createMap({crosswalk, road});
}

nav_msgs::msg::Odometry::SharedPtr create_odometry(
  double x, double y, double yaw, double longitudinal_velocity = 0.0)
{
  auto odometry = std::make_shared<nav_msgs::msg::Odometry>();
  odometry->pose.pose.position.x = x;
  odometry->pose.pose.position.y = y;
  odometry->twist.twist.linear.x = longitudinal_velocity;
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, yaw);
  odometry->pose.pose.orientation = tf2::toMsg(q);
  return odometry;
}

geometry_msgs::msg::AccelWithCovarianceStamped::SharedPtr create_acceleration(
  const double longitudinal_acceleration)
{
  auto acceleration = std::make_shared<geometry_msgs::msg::AccelWithCovarianceStamped>();
  acceleration->accel.accel.linear.x = longitudinal_acceleration;
  return acceleration;
}

autoware::trajectory_validator::FilterContext create_switch_context(
  const double ego_acceleration, const std::optional<std::string> & previous_generator_name)
{
  autoware::trajectory_validator::FilterContext context;
  context.odometry = create_odometry(0.0, 0.0, 0.0, 5.0);
  context.acceleration = create_acceleration(ego_acceleration);
  context.previous_selected_generator_name = previous_generator_name;
  return context;
}

autoware::trajectory_validator::plugin::TrajectoryPoints create_constant_acceleration_trajectory(
  const double acceleration)
{
  return {
    create_trajectory_point(0.0, 0.0, 0.0, 5.0, 0.0, 0.0, 0.0, acceleration),
    create_trajectory_point(1.0, 0.0, 0.0, 5.0, 0.0, 0.2, 0.0, acceleration)};
}
}  // namespace

namespace autoware::trajectory_validator::plugin::safety::testing
{
TEST(TrajectoryFeasibilityFilterTest, FeasibleWhenAllConstraintsSatisfied)
{
  // Create a simple trajectory that satisfies all constraints
  TrajectoryPoints traj_points = {
    create_trajectory_point(0.0, 0.0, 0.0, 5.0, 0.0, 0.0),
    create_trajectory_point(1.0, 1.0, 0.0, 5.5, 0.1, 1.0),
    create_trajectory_point(2.0, 2.0, 0.0, 6.0, 0.2, 2.0)};

  VehicleInfo vehicle_info;
  vehicle_info.wheel_base_m = 2.5;  // Example wheelbase

  TrajectoryFeasibilityFilter filter;
  validator::Params params;
  params.trajectory_feasibility.max_speed = 10.0;
  params.trajectory_feasibility.max_acceleration = 2.0;
  params.trajectory_feasibility.max_deceleration = 2.0;
  params.trajectory_feasibility.max_steering_angle = 0.5;
  params.trajectory_feasibility.max_steering_rate = 0.1;
  filter.update_parameters(params);
  filter.set_vehicle_info(vehicle_info);

  FilterContext context;  // Empty context for now
  CandidateTrajectory candidate_trajectory;
  candidate_trajectory.points = traj_points;
  auto result = filter.is_feasible(candidate_trajectory, context);

  ASSERT_TRUE(result.has_value());
  EXPECT_TRUE(is_feasible(worst_risk_level(result.value().metrics)));
}

TEST(TrajectoryFeasibilityFilterTest, HighCautionWhenSpeedExceedsMax)
{
  // Create a trajectory that exceeds max speed
  TrajectoryPoints traj_points = {
    create_trajectory_point(0.0, 0.0, 0.0, 5.0, 0.0, 0.0),
    create_trajectory_point(1.0, 1.0, 0.0, 6.0, 0.0, 1.0),
    create_trajectory_point(2.0, 2.0, 0.0, 11.0, 0.0, 2.0)};  // Last point exceeds max speed

  VehicleInfo vehicle_info;
  vehicle_info.wheel_base_m = 2.5;  // Example wheelbase

  TrajectoryFeasibilityFilter filter;

  validator::Params params;
  params.trajectory_feasibility.max_speed = 10.0;
  filter.update_parameters(params);
  filter.set_vehicle_info(vehicle_info);

  FilterContext context;  // Empty context for now
  CandidateTrajectory candidate_trajectory;
  candidate_trajectory.points = traj_points;
  auto result = filter.is_feasible(candidate_trajectory, context);

  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(worst_risk_level(result.value().metrics), RiskLevel::HIGH_CAUTION);
  EXPECT_TRUE(is_feasible(worst_risk_level(result.value().metrics)));
}

TEST(VehicleConstraintFilterTest, HighCautionWhenNearestTrajectoryPointExceedsLaneletSpeedLimit)
{
  TrajectoryPoints traj_points = {
    create_trajectory_point(0.0, 0.0, 0.0, 5.0, 0.0, 0.0),
    create_trajectory_point(5.0, 0.0, 0.0, 9.0, 0.0, 1.0),
    create_trajectory_point(10.0, 0.0, 0.0, 5.0, 0.0, 2.0)};

  VehicleInfo vehicle_info;
  vehicle_info.wheel_base_m = 2.5;

  TrajectoryFeasibilityFilter filter;

  validator::Params params;
  params.trajectory_feasibility.max_speed = 20.0;
  params.trajectory_feasibility.max_acceleration = 10.0;
  params.trajectory_feasibility.max_deceleration = 10.0;
  params.trajectory_feasibility.max_steering_angle = 1.0;
  params.trajectory_feasibility.max_steering_rate = 1.0;
  params.trajectory_feasibility.speed_limit_tolerance.speed_limits_kmph = {10.0};
  params.trajectory_feasibility.speed_limit_tolerance.tolerances_kmph = {0.0};
  filter.update_parameters(params);
  filter.set_vehicle_info(vehicle_info);

  FilterContext context;
  context.odometry = create_odometry(5.1, 0.0, 0.0);
  context.lanelet_map = create_lanelet_map_with_speed_limit(30.0);

  CandidateTrajectory candidate_trajectory;
  candidate_trajectory.points = traj_points;
  const auto result = filter.is_feasible(candidate_trajectory, context);

  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(worst_risk_level(result.value().metrics), RiskLevel::HIGH_CAUTION);
  EXPECT_TRUE(is_feasible(worst_risk_level(result.value().metrics)));
}

TEST(TrajectoryFeasibilityFilterTest, HighCautionWhenAccelerationExceedsMax)
{
  // Create a trajectory that exceeds max acceleration
  TrajectoryPoints traj_points = {
    create_trajectory_point(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
    create_trajectory_point(1.0, 1.0, 0.0, 1.0, 0.0, 1.0, 0.0, 1.0),
    create_trajectory_point(
      2.0, 2.0, 0.0, 3.5, 0.0, 2.0, 0.0, 3.5)};  // Last point exceeds max acceleration

  VehicleInfo vehicle_info;
  vehicle_info.wheel_base_m = 2.5;  // Example wheelbase

  TrajectoryFeasibilityFilter filter;
  validator::Params params;
  params.trajectory_feasibility.max_acceleration = 2.0;
  filter.update_parameters(params);
  filter.set_vehicle_info(vehicle_info);

  FilterContext context;  // Empty context for now
  CandidateTrajectory candidate_trajectory;
  candidate_trajectory.points = traj_points;
  auto result = filter.is_feasible(candidate_trajectory, context);

  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(worst_risk_level(result.value().metrics), RiskLevel::HIGH_CAUTION);
  EXPECT_TRUE(is_feasible(worst_risk_level(result.value().metrics)));
}

TEST(TrajectoryFeasibilityFilterTest, HighCautionWhenDecelerationExceedsMax)
{
  // Create a trajectory that exceeds max deceleration
  TrajectoryPoints traj_points = {
    create_trajectory_point(0.0, 0.0, 0.0, 5.0, 0.0, 0.0, 0.0, 0.0),
    create_trajectory_point(1.0, 1.0, 0.0, 3.0, 0.0, 1.0, 0.0, -1.0),
    create_trajectory_point(
      2.0, 2.0, 0.0, 0.0, 0.0, 2.0, 0.0, -3.0)};  // Last point exceeds max deceleration

  VehicleInfo vehicle_info;
  vehicle_info.wheel_base_m = 2.5;  // Example wheelbase

  TrajectoryFeasibilityFilter filter;

  validator::Params params;
  params.trajectory_feasibility.max_deceleration = 2.0;
  filter.update_parameters(params);
  filter.set_vehicle_info(vehicle_info);

  FilterContext context;  // Empty context for now
  CandidateTrajectory candidate_trajectory;
  candidate_trajectory.points = traj_points;
  auto result = filter.is_feasible(candidate_trajectory, context);

  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(worst_risk_level(result.value().metrics), RiskLevel::HIGH_CAUTION);
  EXPECT_TRUE(is_feasible(worst_risk_level(result.value().metrics)));
}

TEST(TrajectoryFeasibilityFilterTest, HighCautionWhenYawDeviationExceedsMax)
{
  TrajectoryPoints traj_points = {
    create_trajectory_point(0.0, 0.0, 0.0, 5.0, 0.0, 0.0, 0.0, 0.0, 0.0),
    create_trajectory_point(1.0, 0.0, 0.0, 5.0, 0.0, 1.0, 0.0, 0.0, 0.0),
    create_trajectory_point(2.0, 0.0, 0.0, 5.0, 0.0, 2.0, 0.0, 0.0, 0.0)};

  VehicleInfo vehicle_info;
  vehicle_info.wheel_base_m = 2.5;

  TrajectoryFeasibilityFilter filter;
  validator::Params params;
  params.trajectory_feasibility.max_yaw_deviation = 0.1;
  filter.update_parameters(params);
  filter.set_vehicle_info(vehicle_info);

  FilterContext context;
  context.odometry = create_odometry(1.0, 0.0, 1.57);
  CandidateTrajectory candidate_trajectory;
  candidate_trajectory.points = traj_points;
  auto result = filter.is_feasible(candidate_trajectory, context);

  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(worst_risk_level(result.value().metrics), RiskLevel::HIGH_CAUTION);
  EXPECT_TRUE(is_feasible(worst_risk_level(result.value().metrics)));
}

TEST(TrajectoryFeasibilityFilterTest, HighCautionWhenVelocityDeviationExceedsMax)
{
  TrajectoryPoints traj_points = {
    create_trajectory_point(0.0, 0.0, 0.0, 5.0, 0.0, 0.0),
    create_trajectory_point(1.0, 0.0, 0.0, 5.0, 0.0, 1.0),
    create_trajectory_point(2.0, 0.0, 0.0, 5.0, 0.0, 2.0)};

  VehicleInfo vehicle_info;
  vehicle_info.wheel_base_m = 2.5;

  TrajectoryFeasibilityFilter filter;
  validator::Params params;
  params.trajectory_feasibility.max_velocity_deviation = 0.1;
  filter.update_parameters(params);
  filter.set_vehicle_info(vehicle_info);

  FilterContext context;
  context.odometry = create_odometry(1.0, 0.0, 0.0, 0.0);
  CandidateTrajectory candidate_trajectory;
  candidate_trajectory.points = traj_points;
  auto result = filter.is_feasible(candidate_trajectory, context);

  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(worst_risk_level(result.value().metrics), RiskLevel::HIGH_CAUTION);
  EXPECT_TRUE(is_feasible(worst_risk_level(result.value().metrics)));
}

TEST(TrajectoryFeasibilityFilterTest, HighCautionWhenLateralAccelerationExceedsMax)
{
  TrajectoryPoints traj_points = {
    create_trajectory_point(0.0, 0.0, 0.0, 10.0, 0.0, 0.0),
    create_trajectory_point(1.0, 0.0, 0.0, 10.0, 0.0, 1.0),
    create_trajectory_point(2.0, 0.0, 0.0, 10.0, 0.0, 2.0),
    create_trajectory_point(2.0, 1.0, 0.0, 10.0, 0.0, 3.0),
    create_trajectory_point(2.0, 2.0, 0.0, 10.0, 0.0, 4.0)};

  VehicleInfo vehicle_info;
  vehicle_info.wheel_base_m = 2.5;

  TrajectoryFeasibilityFilter filter;

  validator::Params params;
  params.trajectory_feasibility.max_lateral_acceleration = 1.0;
  filter.update_parameters(params);
  filter.set_vehicle_info(vehicle_info);

  FilterContext context;
  CandidateTrajectory candidate_trajectory;
  candidate_trajectory.points = traj_points;
  auto result = filter.is_feasible(candidate_trajectory, context);

  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(worst_risk_level(result.value().metrics), RiskLevel::HIGH_CAUTION);
  EXPECT_TRUE(is_feasible(worst_risk_level(result.value().metrics)));
}

TEST(TrajectoryFeasibilityFilterTest, HighCautionWhenDistanceDeviationExceedsMax)
{
  TrajectoryPoints traj_points = {
    create_trajectory_point(0.0, 0.0, 0.0, 5.0, 0.0, 0.0),
    create_trajectory_point(1.0, 0.0, 0.0, 5.0, 0.0, 1.0),
    create_trajectory_point(2.0, 0.0, 0.0, 5.0, 0.0, 2.0)};

  VehicleInfo vehicle_info;
  vehicle_info.wheel_base_m = 2.5;

  TrajectoryFeasibilityFilter filter;

  validator::Params params;
  params.trajectory_feasibility.max_distance_deviation = 0.1;
  filter.update_parameters(params);
  filter.set_vehicle_info(vehicle_info);

  FilterContext context;
  context.odometry = create_odometry(1.0, 1.0, 0.0);
  CandidateTrajectory candidate_trajectory;
  candidate_trajectory.points = traj_points;
  auto result = filter.is_feasible(candidate_trajectory, context);

  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(worst_risk_level(result.value().metrics), RiskLevel::HIGH_CAUTION);
  EXPECT_TRUE(is_feasible(worst_risk_level(result.value().metrics)));
}

TEST(TrajectoryFeasibilityFilterTest, HighCautionWhenSteeringAngleExceedsMax)
{
  // Create a trajectory that exceeds max steering angle
  TrajectoryPoints traj_points = {
    create_trajectory_point(0.0, 0.0, 0.0, 5.0, 0.0, 0.0),
    create_trajectory_point(1.0, 0.0, 0.0, 5.0, 0.0, 1.0),
    create_trajectory_point(2.0, 0.0, 0.0, 5.0, 0.0, 2.0),
    create_trajectory_point(2.0, 1.0, 0.0, 5.0, 0.0, 3.0),
    create_trajectory_point(2.0, 2.0, 0.0, 5.0, 0.0, 4.0),
    create_trajectory_point(1.0, 2.0, 0.0, 5.0, 0.0, 5.0),
    create_trajectory_point(0.0, 2.0, 0.0, 5.0, 0.0, 6.0)};  // Exceeds max steering angle

  VehicleInfo vehicle_info;
  vehicle_info.wheel_base_m = 2.5;  // Example wheelbase

  TrajectoryFeasibilityFilter filter;

  validator::Params params;
  params.trajectory_feasibility.max_steering_angle = 0.5;
  filter.update_parameters(params);
  filter.set_vehicle_info(vehicle_info);

  FilterContext context;  // Empty context for now
  CandidateTrajectory candidate_trajectory;
  candidate_trajectory.points = traj_points;
  auto result = filter.is_feasible(candidate_trajectory, context);

  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(worst_risk_level(result.value().metrics), RiskLevel::HIGH_CAUTION);
  EXPECT_TRUE(is_feasible(worst_risk_level(result.value().metrics)));
}

TEST(TrajectoryFeasibilityFilterTest, HighCautionWhenSteeringRateExceedsMax)
{
  // Create a trajectory that exceeds max steering rate
  TrajectoryPoints traj_points = {
    create_trajectory_point(0.0, 0.0, 0.0, 5.0, 0.0, 0.0),
    create_trajectory_point(1.0, 0.0, 0.0, 5.0, 0.0, 1.0),
    create_trajectory_point(2.0, 0.0, 0.0, 5.0, 0.0, 2.0),
    create_trajectory_point(3.0, 0.0, 0.0, 5.0, 0.0, 3.0),
    create_trajectory_point(3.0, 1.0, 0.0, 5.0, 0.0, 4.0),
    create_trajectory_point(3.0, 2.0, 0.0, 5.0, 0.0, 5.0),
    create_trajectory_point(3.0, 3.0, 0.0, 5.0, 0.0, 6.0),
    create_trajectory_point(2.0, 3.0, 0.0, 5.0, 0.0, 7.0),
    create_trajectory_point(1.0, 3.0, 0.0, 5.0, 0.0, 8.0)};  // Exceeds max steering rate

  VehicleInfo vehicle_info;
  vehicle_info.wheel_base_m = 2.5;  // Example wheelbase

  TrajectoryFeasibilityFilter filter;

  validator::Params params;
  params.trajectory_feasibility.max_steering_rate = 0.1;
  filter.update_parameters(params);
  filter.set_vehicle_info(vehicle_info);

  FilterContext context;  // Empty context for now
  CandidateTrajectory candidate_trajectory;
  candidate_trajectory.points = traj_points;
  auto result = filter.is_feasible(candidate_trajectory, context);

  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(worst_risk_level(result.value().metrics), RiskLevel::HIGH_CAUTION);
  EXPECT_TRUE(is_feasible(worst_risk_level(result.value().metrics)));
}

// --- is_speed_ok(...) tests ---

TEST(IsSpeedOkTest, TrueWhenAllSpeedsBelowMax)
{
  TrajectoryPoints traj_points = {
    create_trajectory_point(0.0, 0.0, 0.0, 5.0, 0.0, 0.0),
    create_trajectory_point(1.0, 1.0, 0.0, 6.0, 0.0, 1.0),
    create_trajectory_point(2.0, 2.0, 0.0, 7.0, 0.0, 2.0)};
  double max_speed = 10.0;  // m/s

  const auto [_, is_ok] = is_speed_ok(traj_points, max_speed);

  EXPECT_TRUE(is_ok);
}

TEST(IsSpeedOkTest, FalseWhenAnySpeedAboveMax)
{
  TrajectoryPoints traj_points = {
    create_trajectory_point(0.0, 0.0, 0.0, 5.0, 0.0, 0.0),
    create_trajectory_point(1.0, 1.0, 0.0, 6.0, 0.0, 1.0),
    create_trajectory_point(2.0, 2.0, 0.0, 11.0, 0.0, 2.0)};
  double max_speed = 10.0;  // m/s

  const auto [_, is_ok] = is_speed_ok(traj_points, max_speed);

  EXPECT_FALSE(is_ok);
}

// --- is_lanelet_speed_limit_ok(...) tests ---

namespace
{
// The lanelet under test declares 30 km/h, i.e. 8.333... m/s.
constexpr double speed_limit_kmph = 30.0;

TrajectoryPoints create_straight_trajectory(const double longitudinal_velocity)
{
  return {
    create_trajectory_point(0.0, 0.0, 0.0, longitudinal_velocity, 0.0, 0.0),
    create_trajectory_point(5.0, 0.0, 0.0, longitudinal_velocity, 0.0, 1.0),
    create_trajectory_point(10.0, 0.0, 0.0, longitudinal_velocity, 0.0, 2.0)};
}
}  // namespace

TEST(IsLaneletSpeedLimitOkTest, TrueWhenNearestSpeedBelowLimit)
{
  const auto traj_points = create_straight_trajectory(5.0);

  FilterContext context;
  context.odometry = create_odometry(5.1, 0.0, 0.0);
  context.lanelet_map = create_lanelet_map_with_speed_limit(speed_limit_kmph);

  const auto [observed_speed, is_ok] = is_lanelet_speed_limit_ok(traj_points, context);

  EXPECT_DOUBLE_EQ(observed_speed, 5.0);
  EXPECT_TRUE(is_ok);
}

TEST(IsLaneletSpeedLimitOkTest, FalseWhenNearestSpeedAboveLimit)
{
  const auto traj_points = create_straight_trajectory(15.0);

  FilterContext context;
  context.odometry = create_odometry(5.1, 0.0, 0.0);
  context.lanelet_map = create_lanelet_map_with_speed_limit(speed_limit_kmph);

  const auto [observed_speed, is_ok] = is_lanelet_speed_limit_ok(traj_points, context);

  EXPECT_DOUBLE_EQ(observed_speed, 15.0);
  EXPECT_FALSE(is_ok);
}

TEST(IsLaneletSpeedLimitOkTest, MaximumSpeedLimitIsUsedForOverlappingRoadLanelets)
{
  constexpr double lower_speed_limit_kmph = 30.0;
  constexpr double higher_speed_limit_kmph = 50.0;
  constexpr double longitudinal_velocity_mps = 10.0;
  constexpr double lateral_offset = 1.2;

  // The trajectory speed exceeds the nearer road's limit but is below the farther road's limit.
  const TrajectoryPoints traj_points = {
    create_trajectory_point(0.0, lateral_offset, 0.0, longitudinal_velocity_mps, 0.0, 0.0),
    create_trajectory_point(5.0, lateral_offset, 0.0, longitudinal_velocity_mps, 0.0, 1.0),
    create_trajectory_point(10.0, lateral_offset, 0.0, longitudinal_velocity_mps, 0.0, 2.0)};

  FilterContext context;
  context.odometry = create_odometry(5.1, lateral_offset, 0.0);
  context.lanelet_map =
    create_lanelet_map_with_overlapping_roads(lower_speed_limit_kmph, higher_speed_limit_kmph);

  const auto [observed_speed, is_ok] = is_lanelet_speed_limit_ok(traj_points, context);

  EXPECT_DOUBLE_EQ(observed_speed, longitudinal_velocity_mps);
  EXPECT_TRUE(is_ok);
}

TEST(IsLaneletSpeedLimitOkTest, ObservedSpeedIsTakenFromTheNearestPoint)
{
  // Only the point nearest to the ego pose is evaluated, so a faster point elsewhere is ignored.
  TrajectoryPoints traj_points = {
    create_trajectory_point(0.0, 0.0, 0.0, 5.0, 0.0, 0.0),
    create_trajectory_point(5.0, 0.0, 0.0, 5.0, 0.0, 1.0),
    create_trajectory_point(10.0, 0.0, 0.0, 15.0, 0.0, 2.0)};

  FilterContext context;
  context.odometry = create_odometry(5.1, 0.0, 0.0);
  context.lanelet_map = create_lanelet_map_with_speed_limit(speed_limit_kmph);

  const auto [observed_speed, is_ok] = is_lanelet_speed_limit_ok(traj_points, context);

  EXPECT_DOUBLE_EQ(observed_speed, 5.0);
  EXPECT_TRUE(is_ok);
}

TEST(IsLaneletSpeedLimitOkTest, TrueWhenNearestLaneletHasNoSpeedLimit)
{
  const auto traj_points = create_straight_trajectory(15.0);

  FilterContext context;
  context.odometry = create_odometry(5.1, 0.0, 0.0);
  context.lanelet_map = create_lanelet_map_without_speed_limit();

  const auto [observed_speed, is_ok] = is_lanelet_speed_limit_ok(traj_points, context);

  EXPECT_DOUBLE_EQ(observed_speed, 15.0);
  EXPECT_TRUE(is_ok);
}

TEST(IsLaneletSpeedLimitOkTest, TrueWhenNoLaneletIsNearby)
{
  // The trajectory runs far away from the only mapped lanelet, so no speed limit applies.
  TrajectoryPoints traj_points = {
    create_trajectory_point(0.0, 1000.0, 0.0, 15.0, 0.0, 0.0),
    create_trajectory_point(5.0, 1000.0, 0.0, 15.0, 0.0, 1.0),
    create_trajectory_point(10.0, 1000.0, 0.0, 15.0, 0.0, 2.0)};

  FilterContext context;
  context.odometry = create_odometry(5.1, 1000.0, 0.0);
  context.lanelet_map = create_lanelet_map_with_speed_limit(speed_limit_kmph);

  const auto [observed_speed, is_ok] = is_lanelet_speed_limit_ok(traj_points, context);

  EXPECT_DOUBLE_EQ(observed_speed, 15.0);
  EXPECT_TRUE(is_ok);
}

TEST(IsLaneletSpeedLimitOkTest, TrueWhenOdometryIsMissing)
{
  const auto traj_points = create_straight_trajectory(15.0);

  FilterContext context;
  context.lanelet_map = create_lanelet_map_with_speed_limit(speed_limit_kmph);

  const auto [observed_speed, is_ok] = is_lanelet_speed_limit_ok(traj_points, context);

  EXPECT_DOUBLE_EQ(observed_speed, 0.0);
  EXPECT_TRUE(is_ok);
}

TEST(IsLaneletSpeedLimitOkTest, TrueWhenLaneletMapIsMissing)
{
  const auto traj_points = create_straight_trajectory(15.0);

  FilterContext context;
  context.odometry = create_odometry(5.1, 0.0, 0.0);

  const auto [observed_speed, is_ok] = is_lanelet_speed_limit_ok(traj_points, context);

  EXPECT_DOUBLE_EQ(observed_speed, 0.0);
  EXPECT_TRUE(is_ok);
}

TEST(IsLaneletSpeedLimitOkTest, TrueWhenTrajectoryIsEmpty)
{
  const TrajectoryPoints traj_points;

  FilterContext context;
  context.odometry = create_odometry(5.1, 0.0, 0.0);
  context.lanelet_map = create_lanelet_map_with_speed_limit(speed_limit_kmph);

  const auto [observed_speed, is_ok] = is_lanelet_speed_limit_ok(traj_points, context);

  EXPECT_DOUBLE_EQ(observed_speed, 0.0);
  EXPECT_TRUE(is_ok);
}

namespace
{
// The crosswalk under test declares 10 km/h, i.e. 2.777... m/s.
constexpr double crosswalk_speed_limit_kmph = 10.0;

// A trajectory offset laterally so that its points lie inside the crosswalk but outside the road
// lanelet, which makes the crosswalk the strictly nearest lanelet.
TrajectoryPoints create_laterally_offset_trajectory(const double longitudinal_velocity)
{
  constexpr double lateral_offset = 2.4;  // within 0.5 m of the road, but inside the crosswalk
  return {
    create_trajectory_point(0.0, lateral_offset, 0.0, longitudinal_velocity, 0.0, 0.0),
    create_trajectory_point(5.0, lateral_offset, 0.0, longitudinal_velocity, 0.0, 1.0),
    create_trajectory_point(10.0, lateral_offset, 0.0, longitudinal_velocity, 0.0, 2.0)};
}
}  // namespace

TEST(IsLaneletSpeedLimitOkTest, TrueWhenOnlyCrosswalkLaneletIsNearby)
{
  // A crosswalk never constrains ego's speed, so no speed limit applies even though the only
  // nearby lanelet declares one well below the trajectory speed.
  const auto traj_points = create_straight_trajectory(15.0);

  FilterContext context;
  context.odometry = create_odometry(5.1, 0.0, 0.0);
  context.lanelet_map = create_crosswalk_only_lanelet_map(crosswalk_speed_limit_kmph);

  const auto [observed_speed, is_ok] = is_lanelet_speed_limit_ok(traj_points, context);

  EXPECT_DOUBLE_EQ(observed_speed, 15.0);
  EXPECT_TRUE(is_ok);
}

TEST(IsLaneletSpeedLimitOkTest, RoadSpeedLimitIsUsedEvenWhenACrosswalkIsNearer)
{
  // 8.0 m/s is below the road limit (30 km/h) but above the crosswalk's (10 km/h): the crosswalk
  // must be skipped in favour of the farther road lanelet.
  const auto traj_points = create_laterally_offset_trajectory(8.0);

  FilterContext context;
  context.odometry = create_odometry(5.1, 2.4, 0.0);
  context.lanelet_map =
    create_lanelet_map_with_road_and_crosswalk(speed_limit_kmph, crosswalk_speed_limit_kmph);

  const auto [observed_speed, is_ok] = is_lanelet_speed_limit_ok(traj_points, context);

  EXPECT_DOUBLE_EQ(observed_speed, 8.0);
  EXPECT_TRUE(is_ok);
}

TEST(IsLaneletSpeedLimitOkTest, FalseWhenSpeedAboveRoadLimitAndACrosswalkIsNearer)
{
  // Skipping the crosswalk must not disable the check: the road limit still applies.
  const auto traj_points = create_laterally_offset_trajectory(15.0);

  FilterContext context;
  context.odometry = create_odometry(5.1, 2.4, 0.0);
  context.lanelet_map =
    create_lanelet_map_with_road_and_crosswalk(speed_limit_kmph, crosswalk_speed_limit_kmph);

  const auto [observed_speed, is_ok] = is_lanelet_speed_limit_ok(traj_points, context);

  EXPECT_DOUBLE_EQ(observed_speed, 15.0);
  EXPECT_FALSE(is_ok);
}

TEST(CalcSpeedLimitToleranceMpsTest, InterpolatesAndClampsTheTable)
{
  const std::vector<double> speed_limits_kmph = {10.0, 20.0, 30.0, 40.0};
  const std::vector<double> tolerances_kmph = {1.0, 2.0, 3.0, 5.0};
  const auto calc = [&](const double speed_limit_kmph) {
    return calc_speed_limit_tolerance_mps(
             speed_limit_kmph / 3.6, speed_limits_kmph, tolerances_kmph) *
           3.6;
  };

  EXPECT_NEAR(calc(5.0), 1.0, 1e-9);  // clamped below the table
  EXPECT_NEAR(calc(10.0), 1.0, 1e-9);
  EXPECT_NEAR(calc(25.0), 2.5, 1e-9);
  EXPECT_NEAR(calc(35.0), 4.0, 1e-9);
  EXPECT_NEAR(calc(60.0), 5.0, 1e-9);  // clamped above the table
}

TEST(CalcSpeedLimitToleranceMpsTest, ZeroWhenTableIsInvalid)
{
  EXPECT_DOUBLE_EQ(calc_speed_limit_tolerance_mps(5.0, {}, {}), 0.0);
  EXPECT_DOUBLE_EQ(calc_speed_limit_tolerance_mps(5.0, {10.0, 20.0}, {1.0}), 0.0);
}

TEST(IsLaneletSpeedLimitOkTest, TrueWhenOvershootIsWithinSpeedTolerance)
{
  // The 30 km/h limit has a 3 km/h tolerance, so up to 33 km/h (9.17 m/s) is allowed.
  const auto traj_points = create_straight_trajectory(9.0);

  FilterContext context;
  context.odometry = create_odometry(5.1, 0.0, 0.0);
  context.lanelet_map = create_lanelet_map_with_speed_limit(speed_limit_kmph);

  const auto [observed_speed, is_ok] = is_lanelet_speed_limit_ok(traj_points, context, 3.0 / 3.6);

  EXPECT_DOUBLE_EQ(observed_speed, 9.0);
  EXPECT_TRUE(is_ok);
}

TEST(IsLaneletSpeedLimitOkTest, FalseWhenOvershootIsAboveSpeedTolerance)
{
  const auto traj_points = create_straight_trajectory(9.5);

  FilterContext context;
  context.odometry = create_odometry(5.1, 0.0, 0.0);
  context.lanelet_map = create_lanelet_map_with_speed_limit(speed_limit_kmph);

  const auto [observed_speed, is_ok] = is_lanelet_speed_limit_ok(traj_points, context, 3.0 / 3.6);

  EXPECT_DOUBLE_EQ(observed_speed, 9.5);
  EXPECT_FALSE(is_ok);
}

TEST(IsLaneletSpeedLimitOkTest, TrueWhenSpeedIsBelowTransitionSpeed)
{
  const auto traj_points = create_straight_trajectory(10.0);

  FilterContext context;
  context.odometry = create_odometry(5.1, 0.0, 0.0);
  context.lanelet_map = create_lanelet_map_with_speed_limit(speed_limit_kmph);

  const auto [observed_speed, is_ok] = is_lanelet_speed_limit_ok(traj_points, context, 0.0, 10.0);

  EXPECT_DOUBLE_EQ(observed_speed, 10.0);
  EXPECT_TRUE(is_ok);
}

TEST(TrajectoryFeasibilityFilterTest, LaneletSpeedLimitAllowsDecelerationAfterSpeedLimitDrop)
{
  VehicleInfo vehicle_info;
  vehicle_info.wheel_base_m = 2.5;

  TrajectoryFeasibilityFilter filter;
  validator::Params params;
  params.trajectory_feasibility.max_deceleration = 2.0;
  params.trajectory_feasibility.speed_limit_tolerance.speed_limits_kmph = {10.0};
  params.trajectory_feasibility.speed_limit_tolerance.tolerances_kmph = {0.0};
  filter.update_parameters(params);
  filter.set_vehicle_info(vehicle_info);

  const auto high_limit_map = create_lanelet_map_with_speed_limit(30.0);  // 8.33 m/s
  const auto low_limit_map = create_lanelet_map_with_speed_limit(10.0);   // 2.78 m/s

  // Returns the risk level of the lanelet speed limit metric at time `t` (s).
  const auto evaluate = [&](
                          const std::shared_ptr<lanelet::LaneletMap> & map, const double t,
                          const double trajectory_speed) {
    FilterContext context;
    auto odometry = create_odometry(5.1, 0.0, 0.0, 8.0);
    odometry->header.stamp.sec = static_cast<int32_t>(t);
    odometry->header.stamp.nanosec = static_cast<uint32_t>((t - std::floor(t)) * 1e9);
    context.odometry = odometry;
    context.lanelet_map = map;
    CandidateTrajectory candidate_trajectory;
    candidate_trajectory.points = create_straight_trajectory(trajectory_speed);
    const auto result = filter.is_feasible(candidate_trajectory, context);
    const auto & metrics = result.value().metrics;
    const auto it = std::find_if(metrics.begin(), metrics.end(), [](const auto & metric) {
      return metric.metric_name == "lanelet_speed_limit";
    });
    return it->risk.level;
  };

  // Ego drives in the 30 km/h (8.33 m/s) lanelet.
  EXPECT_EQ(evaluate(high_limit_map, 0.0, 8.0), RiskLevel::SAFE);
  // Ego enters the 10 km/h lanelet at t = 1.0 s. The allowed speed starts at the old limit.
  EXPECT_EQ(evaluate(low_limit_map, 1.0, 8.0), RiskLevel::SAFE);
  // At t = 2.0 s, the allowed speed is 8.33 - 2.0 * 1.0 = 6.33 m/s.
  EXPECT_EQ(evaluate(low_limit_map, 2.0, 6.0), RiskLevel::SAFE);
  EXPECT_EQ(evaluate(low_limit_map, 2.0, 7.0), RiskLevel::HIGH_CAUTION);
  // At t = 5.0 s, the deceleration time is over and the speed limit applies again.
  EXPECT_EQ(evaluate(low_limit_map, 5.0, 5.0), RiskLevel::HIGH_CAUTION);
}

TEST(TrajectoryFeasibilityFilterTest, LaneletSpeedLimitResetsTransitionWhenTimeGoesBackward)
{
  VehicleInfo vehicle_info;
  vehicle_info.wheel_base_m = 2.5;

  TrajectoryFeasibilityFilter filter;
  validator::Params params;
  params.trajectory_feasibility.max_deceleration = 2.0;
  params.trajectory_feasibility.speed_limit_tolerance.speed_limits_kmph = {10.0};
  params.trajectory_feasibility.speed_limit_tolerance.tolerances_kmph = {0.0};
  filter.update_parameters(params);
  filter.set_vehicle_info(vehicle_info);

  const auto high_limit_map = create_lanelet_map_with_speed_limit(30.0);  // 8.33 m/s
  const auto low_limit_map = create_lanelet_map_with_speed_limit(10.0);   // 2.78 m/s

  const auto evaluate = [&](
                          const std::shared_ptr<lanelet::LaneletMap> & map, const double t,
                          const double trajectory_speed) {
    FilterContext context;
    auto odometry = create_odometry(5.1, 0.0, 0.0, 8.0);
    odometry->header.stamp.sec = static_cast<int32_t>(t);
    odometry->header.stamp.nanosec = static_cast<uint32_t>((t - std::floor(t)) * 1e9);
    context.odometry = odometry;
    context.lanelet_map = map;
    CandidateTrajectory candidate_trajectory;
    candidate_trajectory.points = create_straight_trajectory(trajectory_speed);
    const auto result = filter.is_feasible(candidate_trajectory, context);
    const auto & metrics = result.value().metrics;
    const auto it = std::find_if(metrics.begin(), metrics.end(), [](const auto & metric) {
      return metric.metric_name == "lanelet_speed_limit";
    });
    return it->risk.level;
  };

  EXPECT_EQ(evaluate(high_limit_map, 10.0, 8.0), RiskLevel::SAFE);
  EXPECT_EQ(evaluate(low_limit_map, 11.0, 8.0), RiskLevel::SAFE);
  // The time goes back to t = 1.0 s, so the state resets and only the 10 km/h limit applies.
  EXPECT_EQ(evaluate(low_limit_map, 1.0, 8.0), RiskLevel::HIGH_CAUTION);
}

// --- is_acceleration_ok(...) tests ---

TEST(IsAccelerationOkTest, TrueWhenAllAccelerationsBelowMax)
{
  TrajectoryPoints traj_points = {
    create_trajectory_point(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
    create_trajectory_point(1.0, 1.0, 0.0, 1.0, 0.0, 1.0, 0.0, 1.0),
    create_trajectory_point(2.0, 2.0, 0.0, 2.0, 0.0, 2.0, 0.0, 2.0)};
  double max_acceleration = 2.0;  // m/s^2

  const auto [_, is_ok] = is_acceleration_ok(traj_points, max_acceleration);

  EXPECT_TRUE(is_ok);
}

TEST(IsAccelerationOkTest, FalseWhenAnyAccelerationAboveMax)
{
  TrajectoryPoints traj_points = {
    create_trajectory_point(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
    create_trajectory_point(1.0, 1.0, 0.0, 1.0, 0.0, 1.0, 0.0, 1.0),
    create_trajectory_point(2.0, 2.0, 0.0, 3.5, 0.0, 2.0, 0.0, 3.5)};
  double max_acceleration = 2.0;  // m/s^2

  const auto [_, is_ok] = is_acceleration_ok(traj_points, max_acceleration);

  EXPECT_FALSE(is_ok);
}

// --- is_deceleration_ok(...) tests ---

TEST(IsDecelerationOkTest, TrueWhenAllDecelerationsBelowMax)
{
  TrajectoryPoints traj_points = {
    create_trajectory_point(0.0, 0.0, 0.0, 3.0, 0.0, 0.0, 0.0, 0.0),
    create_trajectory_point(1.0, 1.0, 0.0, 2.0, 0.0, 1.0, 0.0, -1.0),
    create_trajectory_point(2.0, 2.0, 0.0, 1.0, 0.0, 2.0, 0.0, -2.0)};
  double max_deceleration = 2.0;  // m/s^2

  const auto [_, is_ok] = is_deceleration_ok(traj_points, max_deceleration);

  EXPECT_TRUE(is_ok);
}

TEST(IsDecelerationOkTest, FalseWhenAnyDecelerationAboveMax)
{
  TrajectoryPoints traj_points = {
    create_trajectory_point(0.0, 0.0, 0.0, 5.0, 0.0, 0.0, 0.0, 0.0),
    create_trajectory_point(1.0, 1.0, 0.0, 3.0, 0.0, 1.0, 0.0, -1.0),
    create_trajectory_point(2.0, 2.0, 0.0, 0.0, 0.0, 2.0, 0.0, -3.0)};
  double max_deceleration = 2.0;  // m/s^2

  const auto [_, is_ok] = is_deceleration_ok(traj_points, max_deceleration);

  EXPECT_FALSE(is_ok);
}

TEST(IsYawDeviationOkTest, FalseWhenYawDeviationAboveMax)
{
  TrajectoryPoints traj_points = {
    create_trajectory_point(0.0, 0.0, 0.0, 5.0, 0.0, 0.0, 0.0, 0.0, 0.0),
    create_trajectory_point(1.0, 0.0, 0.0, 5.0, 0.0, 1.0, 0.0, 0.0, 0.0),
    create_trajectory_point(2.0, 0.0, 0.0, 5.0, 0.0, 2.0, 0.0, 0.0, 0.0)};

  FilterContext context;
  context.odometry = create_odometry(1.0, 0.0, 1.57);

  const auto [_, is_ok] = is_yaw_deviation_ok(traj_points, context, 0.1);

  EXPECT_FALSE(is_ok);
}

TEST(IsVelocityDeviationOkTest, FalseWhenVelocityDeviationAboveMax)
{
  TrajectoryPoints traj_points = {
    create_trajectory_point(0.0, 0.0, 0.0, 5.0, 0.0, 0.0),
    create_trajectory_point(1.0, 0.0, 0.0, 5.0, 0.0, 1.0),
    create_trajectory_point(2.0, 0.0, 0.0, 5.0, 0.0, 2.0)};

  FilterContext context;
  context.odometry = create_odometry(1.0, 0.0, 0.0, 0.0);

  const auto [_, is_ok] = is_velocity_deviation_ok(traj_points, context, 0.1);

  EXPECT_FALSE(is_ok);
}

TEST(IsLateralAccelerationOkTest, TrueWhenAllLateralAccelerationsBelowMax)
{
  TrajectoryPoints traj_points = {
    create_trajectory_point(0.0, 0.0, 0.0, 10.0, 0.0, 0.0),
    create_trajectory_point(1.0, 0.0, 0.0, 10.0, 0.0, 0.1),
    create_trajectory_point(2.0, 0.0, 0.0, 10.0, 0.0, 0.2),
    create_trajectory_point(3.0, 0.0, 0.0, 10.0, 0.0, 0.3),
    create_trajectory_point(4.0, 0.0, 0.0, 10.0, 0.0, 0.4)};

  const auto [max_observed, is_ok] = is_lateral_acceleration_ok(traj_points, 1.0);

  EXPECT_TRUE(is_ok);
  EXPECT_DOUBLE_EQ(max_observed, 0.0);
}

TEST(IsLateralAccelerationOkTest, FalseWhenAnyLateralAccelerationAboveMax)
{
  TrajectoryPoints traj_points = {
    create_trajectory_point(0.0, 0.0, 0.0, 10.0, 0.0, 0.0),
    create_trajectory_point(1.0, 0.0, 0.0, 10.0, 0.0, 1.0),
    create_trajectory_point(2.0, 0.0, 0.0, 10.0, 0.0, 2.0),
    create_trajectory_point(2.0, 1.0, 0.0, 10.0, 0.0, 3.0),
    create_trajectory_point(2.0, 2.0, 0.0, 10.0, 0.0, 4.0)};

  const auto [_, is_ok] = is_lateral_acceleration_ok(traj_points, 1.0);

  EXPECT_FALSE(is_ok);
}

// Right after the vehicle starts moving, the trajectory is densely sampled while the planned
// velocity is already non-zero. A sub-millimeter lateral jitter must not be interpreted as a large
// curvature.
TEST(IsLateralAccelerationOkTest, TrueForDenselySampledStraightTrajectoryWithJitter)
{
  const auto traj_points = create_dense_straight_trajectory_with_jitter(3.0);

  const auto [max_observed, is_ok] = is_lateral_acceleration_ok(traj_points, 9.8);

  EXPECT_TRUE(is_ok) << "max observed lateral acceleration: " << max_observed;
}

// A real turn must still be detected when the trajectory is densely sampled.
TEST(IsLateralAccelerationOkTest, FalseForDenselySampledCurvedTrajectory)
{
  constexpr double radius = 5.0;     // [m] -> curvature 0.2
  constexpr double velocity = 10.0;  // [m/s] -> lateral acceleration 20 m/s^2
  const auto traj_points = create_dense_straight_then_arc_trajectory(0.0, radius, 4.0, velocity);

  const auto [max_observed, is_ok] = is_lateral_acceleration_ok(traj_points, 9.8);

  EXPECT_FALSE(is_ok);
  EXPECT_NEAR(max_observed, velocity * velocity / radius, 0.5);
}

// When the trajectory is too short to spread the curvature points, no point can be evaluated and
// the check does not report a violation.
TEST(IsLateralAccelerationOkTest, TrueWhenTrajectoryTooShortToEstimateCurvature)
{
  TrajectoryPoints traj_points = {
    create_trajectory_point(0.0, 0.0, 0.0, 10.0, 0.0, 0.0),
    create_trajectory_point(0.1, 0.05, 0.0, 10.0, 0.0, 0.01),
    create_trajectory_point(0.2, 0.0, 0.0, 10.0, 0.0, 0.02)};

  const auto [max_observed, is_ok] = is_lateral_acceleration_ok(traj_points, 1.0);

  EXPECT_TRUE(is_ok);
  EXPECT_DOUBLE_EQ(max_observed, 0.0);
}

TEST(IsDistanceDeviationOkTest, FalseWhenDistanceDeviationAboveMax)
{
  TrajectoryPoints traj_points = {
    create_trajectory_point(0.0, 0.0, 0.0, 5.0, 0.0, 0.0),
    create_trajectory_point(1.0, 0.0, 0.0, 5.0, 0.0, 1.0),
    create_trajectory_point(2.0, 0.0, 0.0, 5.0, 0.0, 2.0)};

  FilterContext context;
  context.odometry = create_odometry(1.0, 1.0, 0.0);

  const auto [_, is_ok] = is_distance_deviation_ok(traj_points, context, 0.1);

  EXPECT_FALSE(is_ok);
}

TEST(IsDistanceDeviationOkTest, TrueAndFiniteWhenAllPointsOverlap)
{
  // A stopped trajectory may consist of points sharing the same position. The lateral offset is
  // undefined in that case, so the check must not report NaN nor flag the trajectory.
  TrajectoryPoints traj_points = {
    create_trajectory_point(1.0, 1.0, 0.0, 0.0, 0.0, 0.0),
    create_trajectory_point(1.0, 1.0, 0.0, 0.0, 0.0, 1.0),
    create_trajectory_point(1.0, 1.0, 0.0, 0.0, 0.0, 2.0)};

  FilterContext context;
  context.odometry = create_odometry(5.0, 5.0, 0.0);

  const auto [deviation, is_ok] = is_distance_deviation_ok(traj_points, context, 0.1);

  EXPECT_TRUE(std::isfinite(deviation));
  EXPECT_DOUBLE_EQ(deviation, 0.0);
  EXPECT_TRUE(is_ok);
}

TEST(IsDistanceDeviationOkTest, IgnoresOverlappingPointsWhenComputingDeviation)
{
  // Overlapping points must not affect the lateral offset of the remaining distinct segment.
  TrajectoryPoints traj_points = {
    create_trajectory_point(0.0, 0.0, 0.0, 5.0, 0.0, 0.0),
    create_trajectory_point(0.0, 0.0, 0.0, 5.0, 0.0, 0.5),
    create_trajectory_point(2.0, 0.0, 0.0, 5.0, 0.0, 1.0)};

  FilterContext context;
  context.odometry = create_odometry(1.0, 0.5, 0.0);

  const auto [deviation, is_ok] = is_distance_deviation_ok(traj_points, context, 1.0);

  EXPECT_DOUBLE_EQ(deviation, 0.5);
  EXPECT_TRUE(is_ok);
}

TEST(IsDistanceDeviationOkTest, TrueAndFiniteWhenTrajectoryContainsNaN)
{
  constexpr double nan = std::numeric_limits<double>::quiet_NaN();
  TrajectoryPoints traj_points = {
    create_trajectory_point(0.0, 0.0, 0.0, 5.0, 0.0, 0.0),
    create_trajectory_point(nan, nan, 0.0, 5.0, 0.0, 1.0),
    create_trajectory_point(2.0, 0.0, 0.0, 5.0, 0.0, 2.0)};

  FilterContext context;
  context.odometry = create_odometry(1.0, 1.0, 0.0);

  const auto [deviation, is_ok] = is_distance_deviation_ok(traj_points, context, 0.1);

  EXPECT_TRUE(std::isfinite(deviation));
  EXPECT_TRUE(is_ok);
}

TEST(TrajectoryFeasibilityFilterTest, DistanceDeviationMetricIsFiniteWhenAllPointsOverlap)
{
  TrajectoryPoints traj_points = {
    create_trajectory_point(1.0, 1.0, 0.0, 0.0, 0.0, 0.0),
    create_trajectory_point(1.0, 1.0, 0.0, 0.0, 0.0, 1.0),
    create_trajectory_point(1.0, 1.0, 0.0, 0.0, 0.0, 2.0)};

  VehicleInfo vehicle_info;
  vehicle_info.wheel_base_m = 2.5;

  TrajectoryFeasibilityFilter filter;
  validator::Params params;
  params.trajectory_feasibility.max_distance_deviation = 0.1;
  filter.update_parameters(params);
  filter.set_vehicle_info(vehicle_info);

  FilterContext context;
  context.odometry = create_odometry(5.0, 5.0, 0.0);
  CandidateTrajectory candidate_trajectory;
  candidate_trajectory.points = traj_points;
  auto result = filter.is_feasible(candidate_trajectory, context);

  ASSERT_TRUE(result.has_value());
  const auto & metrics = result.value().metrics;
  const auto it = std::find_if(metrics.begin(), metrics.end(), [](const auto & metric) {
    return metric.metric_name == "distance_deviation";
  });
  ASSERT_NE(it, metrics.end());
  EXPECT_TRUE(std::isfinite(it->metric_value));
  EXPECT_EQ(it->risk.level, RiskLevel::SAFE);
}

// --- is_steering_angle_ok(...) tests ---

TEST(IsSteeringAngleOkTest, TrueWhenAllSteeringAnglesBelowMax)
{
  TrajectoryPoints traj_points = {
    create_trajectory_point(0.0, 0.0, 0.0, 5.0, 0.0, 0.0),
    create_trajectory_point(1.0, 0.0, 0.0, 5.0, 0.0, 1.0),
    create_trajectory_point(2.0, 0.0, 0.0, 5.0, 0.0, 2.0)};
  VehicleInfo vehicle_info;         // Fill in with appropriate values
  vehicle_info.wheel_base_m = 2.5;  // Example wheelbase
  double max_steering_angle = 0.5;  // rad

  const auto [_, is_ok] = is_steering_angle_ok(traj_points, vehicle_info, max_steering_angle);

  EXPECT_TRUE(is_ok);
}

TEST(IsSteeringAngleOkTest, FalseWhenAnySteeringAngleAboveMax)
{
  TrajectoryPoints traj_points = {
    create_trajectory_point(0.0, 0.0, 0.0, 5.0, 0.0, 0.0),
    create_trajectory_point(1.0, 0.0, 0.0, 5.0, 0.0, 1.0),
    create_trajectory_point(2.0, 0.0, 0.0, 5.0, 0.0, 2.0),
    create_trajectory_point(2.0, 1.0, 0.0, 5.0, 0.0, 3.0),
    create_trajectory_point(2.0, 2.0, 0.0, 5.0, 0.0, 4.0),
    create_trajectory_point(1.0, 2.0, 0.0, 5.0, 0.0, 5.0),
    create_trajectory_point(0.0, 2.0, 0.0, 5.0, 0.0, 6.0)};
  VehicleInfo vehicle_info;         // Fill in with appropriate values
  vehicle_info.wheel_base_m = 2.5;  // Example wheelbase
  double max_steering_angle = 0.5;  // rad

  const auto [_, is_ok] = is_steering_angle_ok(traj_points, vehicle_info, max_steering_angle);

  EXPECT_FALSE(is_ok);
}

TEST(IsSteeringAngleOkTest, TrueForDenselySampledStraightTrajectoryWithJitter)
{
  const auto traj_points = create_dense_straight_trajectory_with_jitter(3.0);
  VehicleInfo vehicle_info;
  vehicle_info.wheel_base_m = 2.5;

  const auto [max_observed, is_ok] = is_steering_angle_ok(traj_points, vehicle_info, 0.8);

  EXPECT_TRUE(is_ok) << "max observed steering angle: " << max_observed;
}

TEST(IsSteeringAngleOkTest, FalseForDenselySampledCurvedTrajectory)
{
  constexpr double radius = 5.0;  // [m]
  const auto traj_points = create_dense_straight_then_arc_trajectory(0.0, radius, 4.0, 5.0);
  VehicleInfo vehicle_info;
  vehicle_info.wheel_base_m = 2.5;  // -> steering angle atan(2.5 / 5.0) = 0.464 rad

  const auto [max_observed, is_ok] = is_steering_angle_ok(traj_points, vehicle_info, 0.3);

  EXPECT_FALSE(is_ok);
  EXPECT_NEAR(max_observed, std::atan(vehicle_info.wheel_base_m / radius), 0.02);
}

TEST(CalcMaxSteeringAngleTest, InterpolatesAndClampsTheTable)
{
  const std::vector<double> velocities_kmph = {10.0, 20.0};
  const std::vector<double> max_steering_angles = {0.9, 0.8};
  const auto calc = [&](const double speed_kmph) {
    return calc_max_steering_angle(speed_kmph / 3.6, velocities_kmph, max_steering_angles, 0.5);
  };

  EXPECT_NEAR(calc(0.0), 0.9, 1e-9);  // clamped below the table
  EXPECT_NEAR(calc(10.0), 0.9, 1e-9);
  EXPECT_NEAR(calc(15.0), 0.85, 1e-9);
  EXPECT_NEAR(calc(20.0), 0.8, 1e-9);
  EXPECT_NEAR(calc(40.0), 0.8, 1e-9);  // clamped above the table
}

TEST(CalcMaxSteeringAngleTest, DefaultWhenTableIsInvalid)
{
  EXPECT_DOUBLE_EQ(calc_max_steering_angle(3.0, {}, {}, 0.5), 0.5);
  EXPECT_DOUBLE_EQ(calc_max_steering_angle(3.0, {10.0, 20.0}, {0.9}, 0.5), 0.5);
  EXPECT_DOUBLE_EQ(calc_max_steering_angle(3.0, {20.0, 10.0}, {0.8, 0.9}, 0.5), 0.5);
  EXPECT_DOUBLE_EQ(calc_max_steering_angle(3.0, {10.0, 10.0}, {0.9, 0.8}, 0.5), 0.5);
  EXPECT_DOUBLE_EQ(
    calc_max_steering_angle(
      std::numeric_limits<double>::quiet_NaN(), {10.0, 20.0}, {0.9, 0.8}, 0.5),
    0.5);
}

TEST(CalcMaxSteeringAngleTest, SinglePointTableIsUsedAtAllSpeeds)
{
  EXPECT_DOUBLE_EQ(calc_max_steering_angle(0.0, {3.0}, {0.7}, 0.5), 0.7);
  EXPECT_DOUBLE_EQ(calc_max_steering_angle(10.0, {3.0}, {0.7}, 0.5), 0.7);
}

TEST(IsSteeringAngleOkTest, LargeSteeringAngleIsAllowedOnlyAtLowSpeed)
{
  // A rotary-like arc: atan(2.5 / 2.2) = 0.849 rad. The limit is 0.9 rad at 2.0 m/s (7.2 km/h)
  // and 0.82 rad at 5.0 m/s (18 km/h).
  constexpr double radius = 2.2;  // [m]
  VehicleInfo vehicle_info;
  vehicle_info.wheel_base_m = 2.5;
  const std::vector<double> velocities_kmph = {10.0, 20.0};
  const std::vector<double> max_steering_angles = {0.9, 0.8};

  const auto low_speed_points = create_dense_straight_then_arc_trajectory(0.0, radius, 4.0, 2.0);
  const auto [low_speed_observed, low_speed_ok] =
    is_steering_angle_ok(low_speed_points, vehicle_info, 0.8, velocities_kmph, max_steering_angles);
  EXPECT_TRUE(low_speed_ok) << "max observed steering angle: " << low_speed_observed;

  const auto high_speed_points = create_dense_straight_then_arc_trajectory(0.0, radius, 4.0, 5.0);
  const auto [high_speed_observed, high_speed_ok] = is_steering_angle_ok(
    high_speed_points, vehicle_info, 0.8, velocities_kmph, max_steering_angles);
  EXPECT_FALSE(high_speed_ok);
  EXPECT_NEAR(high_speed_observed, std::atan(vehicle_info.wheel_base_m / radius), 0.02);
}

TEST(IsSteeringAngleOkTest, FixedLimitIsUsedWhenTableIsInvalid)
{
  constexpr double radius = 2.2;  // [m]
  VehicleInfo vehicle_info;
  vehicle_info.wheel_base_m = 2.5;
  const auto traj_points = create_dense_straight_then_arc_trajectory(0.0, radius, 4.0, 2.0);

  const auto [max_observed, is_ok] =
    is_steering_angle_ok(traj_points, vehicle_info, 0.8, {10.0, 20.0}, {0.9});

  EXPECT_FALSE(is_ok);
}

TEST(TrajectoryFeasibilityFilterTest, SteeringAngleUsesSpeedDependentLimit)
{
  constexpr double radius = 2.2;  // [m]
  VehicleInfo vehicle_info;
  vehicle_info.wheel_base_m = 2.5;

  TrajectoryFeasibilityFilter filter;
  validator::Params params;
  params.trajectory_feasibility.max_steering_angle = 0.8;
  params.trajectory_feasibility.steering_angle_limit.velocities_kmph = {10.0, 20.0};
  params.trajectory_feasibility.steering_angle_limit.max_steering_angles_rad = {0.9, 0.8};
  filter.update_parameters(params);
  filter.set_vehicle_info(vehicle_info);

  const auto steering_angle_risk = [&](const double velocity) {
    CandidateTrajectory candidate_trajectory;
    candidate_trajectory.points =
      create_dense_straight_then_arc_trajectory(0.0, radius, 4.0, velocity);
    const auto result = filter.is_feasible(candidate_trajectory, FilterContext{});
    EXPECT_TRUE(result.has_value());
    for (const auto & metric : result.value().metrics) {
      if (metric.metric_name == "steering_angle") {
        return metric.risk.level;
      }
    }
    ADD_FAILURE() << "steering_angle metric is missing";
    return RiskLevel::SAFE;
  };

  EXPECT_EQ(steering_angle_risk(2.0), RiskLevel::SAFE);
  EXPECT_EQ(steering_angle_risk(5.0), RiskLevel::HIGH_CAUTION);
}

// --- is_steering_rate_ok(...) tests ---

TEST(IsSteeringRateOkTest, TrueWhenAllSteeringRatesBelowMax)
{
  TrajectoryPoints traj_points = {
    create_trajectory_point(0.0, 0.0, 0.0, 5.0, 0.0, 0.0),
    create_trajectory_point(1.0, 0.0, 0.0, 5.0, 0.0, 1.0),
    create_trajectory_point(2.0, 0.01, 0.0, 5.0, 0.0, 2.0),
    create_trajectory_point(3.0, 0.02, 0.0, 5.0, 0.0, 3.0)};
  VehicleInfo vehicle_info;         // Fill in with appropriate values
  vehicle_info.wheel_base_m = 2.5;  // Example wheelbase
  double max_steering_rate = 0.1;   // rad/s

  const auto [_, is_ok] = is_steering_rate_ok(traj_points, vehicle_info, max_steering_rate);

  EXPECT_TRUE(is_ok);
}

TEST(IsSteeringRateOkTest, FalseWhenAnySteeringRateAboveMax)
{
  TrajectoryPoints traj_points = {
    create_trajectory_point(0.0, 0.0, 0.0, 5.0, 0.0, 0.0),
    create_trajectory_point(1.0, 0.0, 0.0, 5.0, 0.0, 1.0),
    create_trajectory_point(2.0, 0.0, 0.0, 5.0, 0.0, 2.0),
    create_trajectory_point(3.0, 0.0, 0.0, 5.0, 0.0, 3.0),
    create_trajectory_point(3.0, 1.0, 0.0, 5.0, 0.0, 4.0),
    create_trajectory_point(3.0, 2.0, 0.0, 5.0, 0.0, 5.0),
    create_trajectory_point(3.0, 3.0, 0.0, 5.0, 0.0, 6.0),
    create_trajectory_point(2.0, 3.0, 0.0, 5.0, 0.0, 7.0),
    create_trajectory_point(1.0, 3.0, 0.0, 5.0, 0.0, 8.0)};
  VehicleInfo vehicle_info;         // Fill in with appropriate values
  vehicle_info.wheel_base_m = 2.5;  // Example wheelbase
  double max_steering_rate = 0.1;   // rad/s

  const auto [_, is_ok] = is_steering_rate_ok(traj_points, vehicle_info, max_steering_rate);

  EXPECT_FALSE(is_ok);
}

TEST(IsSteeringRateOkTest, TrueForDenselySampledStraightTrajectoryWithJitter)
{
  const auto traj_points = create_dense_straight_trajectory_with_jitter(3.0);
  VehicleInfo vehicle_info;
  vehicle_info.wheel_base_m = 2.5;

  const auto [max_observed, is_ok] = is_steering_rate_ok(traj_points, vehicle_info, 0.3);

  EXPECT_TRUE(is_ok) << "max observed steering rate: " << max_observed;
}

TEST(IsSteeringRateOkTest, TrueForDenselySampledConstantCurvatureTrajectory)
{
  const auto traj_points = create_dense_straight_then_arc_trajectory(0.0, 5.0, 4.0, 10.0);
  VehicleInfo vehicle_info;
  vehicle_info.wheel_base_m = 2.5;

  const auto [max_observed, is_ok] = is_steering_rate_ok(traj_points, vehicle_info, 0.3);

  EXPECT_TRUE(is_ok) << "max observed steering rate: " << max_observed;
}

// Entering a radius 5 m curve at 10 m/s requires about 0.46 rad of steering within the 2 m
// (0.2 s) span used for the estimate, which is far above 0.3 rad/s.
TEST(IsSteeringRateOkTest, FalseForDenselySampledStraightToCurveTransition)
{
  const auto traj_points = create_dense_straight_then_arc_trajectory(3.0, 5.0, 3.0, 10.0);
  VehicleInfo vehicle_info;
  vehicle_info.wheel_base_m = 2.5;

  const auto [max_observed, is_ok] = is_steering_rate_ok(traj_points, vehicle_info, 0.3);

  EXPECT_FALSE(is_ok);
  EXPECT_GT(max_observed, 1.0);
}

// --- is_switch_acceleration_ok(...) tests ---

TEST(IsSwitchAccelerationOkTest, TrueWhenNoPreviousGenerator)
{
  const auto traj_points = create_constant_acceleration_trajectory(-2.0);
  const auto context = create_switch_context(0.0, std::nullopt);

  const auto [delta_accel, is_ok] =
    is_switch_acceleration_ok(traj_points, "MLPlanner_0", context, true, 0.5, 0.5);

  EXPECT_TRUE(is_ok);
  EXPECT_DOUBLE_EQ(delta_accel, 0.0);
}

TEST(IsSwitchAccelerationOkTest, TrueWhenGeneratorIsUnchanged)
{
  const auto traj_points = create_constant_acceleration_trajectory(-2.0);
  const auto context = create_switch_context(0.0, "SafetyPlanner_Normal");

  const auto [delta_accel, is_ok] =
    is_switch_acceleration_ok(traj_points, "SafetyPlanner_Normal", context, true, 0.5, 0.5);

  EXPECT_TRUE(is_ok);
  EXPECT_DOUBLE_EQ(delta_accel, 0.0);
}

TEST(IsSwitchAccelerationOkTest, TrueWhenNamesSharePrefixBeforeUnderscore)
{
  const auto traj_points = create_constant_acceleration_trajectory(-2.0);
  const auto context = create_switch_context(0.0, "SafetyPlanner_Normal");

  const auto [delta_accel, is_ok] =
    is_switch_acceleration_ok(traj_points, "SafetyPlanner_Cautious", context, true, 0.5, 0.5);

  EXPECT_TRUE(is_ok);
  EXPECT_DOUBLE_EQ(delta_accel, 0.0);
}

TEST(IsSwitchAccelerationOkTest, FalseWhenCrossSourceDecelerationExceedsDelta)
{
  const auto traj_points = create_constant_acceleration_trajectory(-2.0);
  const auto context = create_switch_context(0.0, "SafetyPlanner_Normal");

  const auto [delta_accel, is_ok] =
    is_switch_acceleration_ok(traj_points, "MLPlanner_0", context, true, 0.5, 0.5);

  EXPECT_FALSE(is_ok);
  EXPECT_DOUBLE_EQ(delta_accel, -2.0);
}

TEST(IsSwitchAccelerationOkTest, FalseWhenCrossSourceAccelerationExceedsDelta)
{
  const auto traj_points = create_constant_acceleration_trajectory(2.0);
  const auto context = create_switch_context(0.0, "SafetyPlanner_Normal");

  const auto [delta_accel, is_ok] =
    is_switch_acceleration_ok(traj_points, "MLPlanner_0", context, true, 0.5, 0.5);

  EXPECT_FALSE(is_ok);
  EXPECT_DOUBLE_EQ(delta_accel, 2.0);
}

TEST(IsSwitchAccelerationOkTest, TrueWhenCrossSourceDeltaIsWithinLimits)
{
  const auto traj_points = create_constant_acceleration_trajectory(-0.2);
  const auto context = create_switch_context(0.0, "SafetyPlanner_Normal");

  const auto [delta_accel, is_ok] =
    is_switch_acceleration_ok(traj_points, "MLPlanner_0", context, true, 0.5, 0.5);

  EXPECT_TRUE(is_ok);
  EXPECT_NEAR(delta_accel, -0.2, 1e-5);
}

TEST(IsSwitchAccelerationOkTest, TrueWhenEgoAccelerationIsMissing)
{
  const auto traj_points = create_constant_acceleration_trajectory(-2.0);
  FilterContext context;
  context.odometry = create_odometry(0.0, 0.0, 0.0, 5.0);
  context.previous_selected_generator_name = "SafetyPlanner_Normal";

  const auto [delta_accel, is_ok] =
    is_switch_acceleration_ok(traj_points, "MLPlanner_0", context, true, 0.5, 0.5);

  EXPECT_TRUE(is_ok);
  EXPECT_DOUBLE_EQ(delta_accel, 0.0);
}

TEST(IsSwitchAccelerationOkTest, TrueWhenGeneratorNameIsEmpty)
{
  const auto traj_points = create_constant_acceleration_trajectory(-2.0);
  const auto context = create_switch_context(0.0, "SafetyPlanner_Normal");

  const auto [delta_accel, is_ok] =
    is_switch_acceleration_ok(traj_points, "", context, true, 0.5, 0.5);

  EXPECT_TRUE(is_ok);
  EXPECT_DOUBLE_EQ(delta_accel, 0.0);
}

TEST(IsSwitchAccelerationOkTest, TrueWhenCheckIsDisabled)
{
  const auto traj_points = create_constant_acceleration_trajectory(-2.0);
  const auto context = create_switch_context(0.0, "SafetyPlanner_Normal");

  const auto [delta_accel, is_ok] =
    is_switch_acceleration_ok(traj_points, "MLPlanner_0", context, false, 0.5, 0.5);

  EXPECT_TRUE(is_ok);
  EXPECT_DOUBLE_EQ(delta_accel, 0.0);
}

TEST(TrajectoryFeasibilityFilterTest, HighCautionWhenSwitchAccelerationExceedsDelta)
{
  VehicleInfo vehicle_info;
  vehicle_info.wheel_base_m = 2.5;

  TrajectoryFeasibilityFilter filter;
  validator::Params params;
  params.trajectory_feasibility.max_speed = 20.0;
  params.trajectory_feasibility.max_acceleration = 5.0;
  params.trajectory_feasibility.max_deceleration = 5.0;
  params.trajectory_feasibility.max_steering_angle = 1.0;
  params.trajectory_feasibility.max_steering_rate = 1.0;
  params.trajectory_feasibility.switch_acceleration.enable = true;
  params.trajectory_feasibility.switch_acceleration.max_switch_accel_delta = 0.5;
  params.trajectory_feasibility.switch_acceleration.max_switch_decel_delta = 0.5;
  filter.update_parameters(params);
  filter.set_vehicle_info(vehicle_info);

  unique_identifier_msgs::msg::UUID generator_id;
  generator_id.uuid.front() = 2;

  CandidateTrajectory candidate_trajectory;
  candidate_trajectory.generator_id = generator_id;
  candidate_trajectory.points = create_constant_acceleration_trajectory(-2.0);
  auto context = create_switch_context(0.0, "SafetyPlanner_Normal");
  context.generator_names.emplace(generator_id.uuid, "MLPlanner_0");
  const auto result = filter.is_feasible(candidate_trajectory, context);

  ASSERT_TRUE(result.has_value());
  const auto metric = std::find_if(
    result->metrics.begin(), result->metrics.end(),
    [](const auto & report) { return report.metric_name == "switch_acceleration"; });
  ASSERT_NE(metric, result->metrics.end());
  EXPECT_DOUBLE_EQ(metric->metric_value, -2.0);
  EXPECT_EQ(metric->risk.level, RiskLevel::HIGH_CAUTION);
  EXPECT_EQ(worst_risk_level(result->metrics), RiskLevel::HIGH_CAUTION);
  EXPECT_TRUE(is_feasible(worst_risk_level(result->metrics)));
}

TEST(TrajectoryFeasibilityFilterTest, SafeWhenGeneratorIdIsMissingFromNames)
{
  VehicleInfo vehicle_info;
  vehicle_info.wheel_base_m = 2.5;

  TrajectoryFeasibilityFilter filter;
  validator::Params params;
  params.trajectory_feasibility.max_speed = 20.0;
  params.trajectory_feasibility.max_acceleration = 5.0;
  params.trajectory_feasibility.max_deceleration = 5.0;
  params.trajectory_feasibility.max_steering_angle = 1.0;
  params.trajectory_feasibility.max_steering_rate = 1.0;
  params.trajectory_feasibility.switch_acceleration.enable = true;
  params.trajectory_feasibility.switch_acceleration.max_switch_accel_delta = 0.5;
  params.trajectory_feasibility.switch_acceleration.max_switch_decel_delta = 0.5;
  filter.update_parameters(params);
  filter.set_vehicle_info(vehicle_info);

  unique_identifier_msgs::msg::UUID generator_id;
  generator_id.uuid.front() = 2;

  CandidateTrajectory candidate_trajectory;
  candidate_trajectory.generator_id = generator_id;
  candidate_trajectory.points = create_constant_acceleration_trajectory(-2.0);
  const auto context = create_switch_context(0.0, "SafetyPlanner_Normal");
  const auto result = filter.is_feasible(candidate_trajectory, context);

  ASSERT_TRUE(result.has_value());
  const auto metric = std::find_if(
    result->metrics.begin(), result->metrics.end(),
    [](const auto & report) { return report.metric_name == "switch_acceleration"; });
  ASSERT_NE(metric, result->metrics.end());
  EXPECT_DOUBLE_EQ(metric->metric_value, 0.0);
  EXPECT_EQ(metric->risk.level, RiskLevel::SAFE);
  EXPECT_EQ(worst_risk_level(result->metrics), RiskLevel::SAFE);
}
}  // namespace autoware::trajectory_validator::plugin::safety::testing
