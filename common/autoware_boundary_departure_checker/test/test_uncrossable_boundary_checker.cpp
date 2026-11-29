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

#include "autoware/boundary_departure_checker/detail/type_alias.hpp"
#include "autoware/boundary_departure_checker/uncrossable_boundary_checker.hpp"

#include <autoware_vehicle_info_utils/vehicle_info_utils.hpp>

#include <gtest/gtest.h>

#include <memory>
#include <stdexcept>
#include <vector>

namespace autoware::boundary_departure_checker
{
UncrossableBoundaryDepartureParam create_default_param()
{
  UncrossableBoundaryDepartureParam param;
  param.critical_departure_lateral_th_m = 0.01;  // [m]
  param.on_time_buffer_s = 0.15;   // 150ms of continuous violation to trigger CRITICAL
  param.off_time_buffer_s = 0.15;  // 150ms of continuous safety to clear CRITICAL
  param.max_deceleration_mps2 = -4.0;
  param.max_jerk_mps3 = -5.0;
  param.brake_delay_s = 1.0;
  param.time_to_departure_cutoff_s = 3.0;
  param.boundary_types_to_detect = {"road_border"};
  return param;
}

UncrossableBoundaryChecker create_default_checker(
  const UncrossableBoundaryDepartureParam & param = create_default_param(),
  const double border_z = 0.0)
{
  // 1. Setup Vehicle Info (Standard Sedan Size)
  auto vehicle_info = autoware::vehicle_info_utils::createVehicleInfo(
    0.383,  // front_overhang [m]
    0.235,  // rear_overhang [m]
    2.79,   // wheel_base [m]
    1.64,   // wheel_tread [m]
    1.0,    // left_overhang [m]
    1.1,    // right_overhang [m]
    2.5,    // vehicle_height [m]
    0.128,  // cg_to_rear [m]
    0.128,  // max_steer_angle [rad]
    0.70    // min_steer_angle [rad]
  );

  // 2. Create a LaneletMap with a straight road border at Y = 2.0
  auto map = std::make_shared<lanelet::LaneletMap>();
  lanelet::Point3d p1(lanelet::utils::getId(), -100.0, 2.0, border_z);
  lanelet::Point3d p2(lanelet::utils::getId(), 100.0, 2.0, border_z);
  lanelet::LineString3d boundary_ls(lanelet::utils::getId(), {p1, p2});
  boundary_ls.attributes()[lanelet::AttributeName::Type] = "road_border";
  map->add(boundary_ls);

  return {map, param, vehicle_info};
}

TrajectoryPoints create_trajectory(
  double start_x, double start_y, double velocity, double yaw = 0.0)
{
  TrajectoryPoints traj;
  for (int i = 0; i < 5; ++i) {
    TrajectoryPoint p;
    p.pose.position.x = start_x + i * 5.0 * std::cos(yaw);
    p.pose.position.y = start_y + i * 5.0 * std::sin(yaw);
    p.pose.orientation = autoware_utils_geometry::create_quaternion_from_yaw(yaw);
    const double time = i * 0.5;
    p.time_from_start.sec = static_cast<int32_t>(time);
    p.time_from_start.nanosec = static_cast<uint32_t>((time - p.time_from_start.sec) * 1e9);
    p.longitudinal_velocity_mps = static_cast<float>(velocity);
    traj.push_back(p);
  }
  return traj;
}

EgoDynamicState create_ego_state(
  const TrajectoryPoints & traj, double velocity, double current_time_s = 0.0)
{
  EgoDynamicState state;
  if (!traj.empty()) {
    state.pose_with_cov.pose = traj.front().pose;
  }
  for (auto & c : state.pose_with_cov.covariance) c = 0.0;
  state.velocity = velocity;
  state.acceleration = 0.0;
  state.current_time_s = current_time_s;
  return state;
}

// ==============================================================================
// 1. Initialization and Edge Cases
// ==============================================================================
TEST(UncrossableBoundaryCheckerTest, TestCheckDepartureEmptyTrajectory)
{
  // Arrange:
  TrajectoryPoints empty_traj;
  constexpr double init_time = 0.0;
  auto ego_state = create_ego_state(empty_traj, 0.0, init_time);

  // Act:
  auto checker = create_default_checker();
  HysteresisState state;
  auto result = checker.update_departure_status(empty_traj, ego_state, state);

  // Assert:
  EXPECT_TRUE(result.status == DepartureType::NONE);
}

TEST(UncrossableBoundaryCheckerTest, TestCheckDepartureZeroVelocity)
{
  // Arrange:
  auto traj = create_trajectory(0.0, -3.0, 0.0);
  constexpr double init_time = 0.0;
  auto ego_state = create_ego_state(traj, 0.0, init_time);

  // Act:
  auto checker = create_default_checker();
  HysteresisState state;
  auto result = checker.update_departure_status(traj, ego_state, state);

  // Assert:
  EXPECT_TRUE(result.status == DepartureType::NONE);
}

// ==============================================================================
// 2. Ego Pose Alignment Tests
// ==============================================================================

TrajectoryPoints create_stacked_trajectory(const double x, const double y, const double yaw)
{
  TrajectoryPoints traj;
  for (int i = 0; i < 5; ++i) {
    TrajectoryPoint p;
    p.pose.position.x = x;
    p.pose.position.y = y;
    p.pose.orientation = autoware_utils_geometry::create_quaternion_from_yaw(yaw);
    const double time = i * 0.5;
    p.time_from_start.sec = static_cast<int32_t>(time);
    p.time_from_start.nanosec = static_cast<uint32_t>((time - p.time_from_start.sec) * 1e9);
    p.longitudinal_velocity_mps = 0.0F;
    traj.push_back(p);
  }
  return traj;
}

EgoDynamicState create_stopped_ego_state(const double x, const double y, const double yaw)
{
  EgoDynamicState state;
  state.pose_with_cov.pose.position.x = x;
  state.pose_with_cov.pose.position.y = y;
  state.pose_with_cov.pose.orientation = autoware_utils_geometry::create_quaternion_from_yaw(yaw);
  for (auto & c : state.pose_with_cov.covariance) c = 0.0;
  state.velocity = 0.0;
  state.acceleration = 0.0;
  state.current_time_s = 0.0;
  return state;
}

TEST(UncrossableBoundaryCheckerTest, TestAlignToEgoPoseRejectsGeneratorYawError)
{
  // 1-line summary: A generator yaw error on a stopped ego raises no critical departure.

  // Arrange: ego clears the boundary by 0.13 m, and the generator yaw puts a corner at Y = 2.09.
  constexpr double ego_x = 0.0;
  constexpr double ego_y = -1.45;
  constexpr double generator_yaw_error_rad = 0.06;
  auto traj = create_stacked_trajectory(ego_x, ego_y, generator_yaw_error_rad);
  auto ego_state = create_stopped_ego_state(ego_x, ego_y, 0.0);

  // Act:
  auto checker = create_default_checker();
  HysteresisState state;
  auto result = checker.update_departure_status(traj, ego_state, state);

  // Assert:
  EXPECT_NE(result.status, DepartureType::CRITICAL);
}

TEST(UncrossableBoundaryCheckerTest, TestAlignToEgoPoseDisabledKeepsGeneratorPoses)
{
  // 1-line summary: With the alignment off, the generator yaw error raises a critical departure.
  constexpr double ego_x = 0.0;
  constexpr double ego_y = -1.45;
  constexpr double generator_yaw_error_rad = 0.06;
  auto traj = create_stacked_trajectory(ego_x, ego_y, generator_yaw_error_rad);
  auto ego_state = create_stopped_ego_state(ego_x, ego_y, 0.0);

  // Act:
  auto checker = create_default_checker();
  auto param_without_alignment = create_default_param();
  param_without_alignment.enable_align_to_ego_pose = false;
  checker.update_parameters(param_without_alignment);

  HysteresisState state;
  auto result = checker.update_departure_status(traj, ego_state, state);

  // Assert:
  EXPECT_EQ(result.status, DepartureType::CRITICAL);
}

TEST(UncrossableBoundaryCheckerTest, TestAlignToEgoPoseKeepsMeasuredDeparture)
{
  // 1-line summary: A measured ego pose across the boundary still raises a critical departure.
  constexpr double ego_x = 0.0;
  constexpr double ego_y = -1.45;
  constexpr double measured_yaw_rad = 0.06;
  auto traj = create_stacked_trajectory(ego_x, ego_y, measured_yaw_rad);
  auto ego_state = create_stopped_ego_state(ego_x, ego_y, measured_yaw_rad);

  // Act:
  auto checker = create_default_checker();
  HysteresisState state;
  auto result = checker.update_departure_status(traj, ego_state, state);

  // Assert:
  EXPECT_EQ(result.status, DepartureType::CRITICAL);
}

TEST(UncrossableBoundaryCheckerTest, TestAlignToEgoPoseKeepsGeneratorPathAwayFromBoundary)
{
  // 1-line summary: An ego heading 0.2 rad off a clear trajectory raises no critical departure.
  constexpr double ego_yaw_offset_rad = 0.2;
  constexpr double safe_y = -2.5;
  auto traj = create_trajectory(0.0, safe_y, 10.0, 0.0);

  auto ego_state = create_ego_state(traj, 10.0, 0.0);
  ego_state.pose_with_cov.pose.orientation =
    autoware_utils_geometry::create_quaternion_from_yaw(ego_yaw_offset_rad);

  // Act:
  auto checker = create_default_checker();
  HysteresisState state;
  auto result = checker.update_departure_status(traj, ego_state, state);

  // Assert:
  EXPECT_NE(result.status, DepartureType::CRITICAL);
}

// ==============================================================================
// 3. Hysteresis and Time Buffering Tests
// ==============================================================================

// clang-format off
/**
 * TestTimeBufferingHysteresis:
 *
 *    Y ^
 *      |   Boundary (Uncrossable)
 *  2.0 +-------------------------------------------------
 *      |          / V_danger (Yaw=0.1, crosses at Y=2.0)
 *  1.0 |         V
 *      |        /   >>> Predicted Trajectory
 *  0.0 +-------V-----------------------------------------> X
 *              V_safe (Safe Y=0.0)
 *
 * Evaluates hysteresis logic: CRITICAL is held during OFF-buffer even if
 * the vehicle returns to Safe Zone, and delayed during ON-buffer.
 */
// clang-format on
TEST(UncrossableBoundaryCheckerTest, TestTimeBufferingHysteresis)
{
  // 1-line summary: Evaluates the hysteresis logic and time buffering (ON/OFF) for critical
  // departures.

  // Arrange:
  // Since the test vehicle has a massive left overhang (effectively 3.32m left edge),
  // we must start at Y = -2.0 so the left edge is at Y = 1.32 (safely below the Y=2.0 boundary).
  double safe_y = -2.5;         // safe lateral position [m]
  double danger_yaw = 0.2;      // yaw [rad] to steer into the boundary in the future
  double test_velocity = 10.0;  // velocity [m/s]

  // STEP 1: Safe Driving
  auto traj_safe = create_trajectory(0.0, safe_y, test_velocity, 0.0);
  auto state_safe = create_ego_state(traj_safe, test_velocity, 0.0);

  // Act:
  auto checker = create_default_checker();
  HysteresisState state;
  auto res1 = checker.update_departure_status(traj_safe, state_safe, state);

  // Assert:
  EXPECT_TRUE(res1.status == DepartureType::NONE) << "Should be NONE when far from boundary.";

  // STEP 2: Switch to Danger Trajectory.
  // Starting at Y = -2.0 with yaw = 0.2, the vehicle is safe at t=0.0, but collides at t=0.5s.
  // Because the collision is at t=0.5s (which is > the 0.15s ON buffer), the imminent bypass
  // does NOT trigger. The ON-time buffer correctly catches and debounces it.
  auto traj_danger = create_trajectory(0.0, safe_y, test_velocity, danger_yaw);
  auto state_danger = create_ego_state(traj_danger, test_velocity, 0.1);

  // Act:
  auto res2 = checker.update_departure_status(traj_danger, state_danger, state);

  // Assert:
  EXPECT_TRUE(res2.status == DepartureType::NEAR_BOUNDARY)
    << "CRITICAL is suppressed by the ON time buffer, but the advisory NEAR_BOUNDARY remains so "
       "the "
       "reported severity does not dip back to NONE.";

  // STEP 3: Wait for ON buffer to expire. Time increases by 0.2 seconds.
  // Act:
  auto res3 = checker.update_departure_status(
    traj_danger, create_ego_state(traj_danger, test_velocity, 0.2), state);

  // Assert:
  EXPECT_TRUE(res3.status == DepartureType::CRITICAL)
    << "Should trigger CRITICAL after ON buffer expires.";

  // STEP 4: Instantly teleport back to Safe Trajectory
  // Act:
  auto res4 = checker.update_departure_status(
    traj_safe, create_ego_state(traj_safe, test_velocity, 0.3), state);

  // Assert:
  EXPECT_TRUE(res4.status == DepartureType::CRITICAL)
    << "Should hold CRITICAL due to OFF time buffer.";

  // STEP 5: Wait for OFF buffer to expire (Safety is continuous)
  // Act:
  auto res5 = checker.update_departure_status(
    traj_safe, create_ego_state(traj_safe, test_velocity, 0.6), state);

  // Assert:
  EXPECT_TRUE(res5.status == DepartureType::NONE)
    << "Should return to NONE after OFF buffer expires.";
}

// clang-format off
/**
 * TestIndependentHysteresisStates:
 *
 * Verifies that two hysteresis states evaluated by the SAME checker do not contaminate each
 * other. This mirrors the validator evaluating multiple candidate trajectories (one per
 * generator) in a single frame: a CRITICAL verdict held in one state's OFF-buffer must not
 * leak into another state evaluated for a safe trajectory at the same time.
 */
// clang-format on
TEST(UncrossableBoundaryCheckerTest, TestIndependentHysteresisStates)
{
  // Arrange:
  double safe_y = -2.5;
  double danger_yaw = 0.2;
  double test_velocity = 10.0;

  auto traj_safe = create_trajectory(0.0, safe_y, test_velocity, 0.0);
  auto traj_danger = create_trajectory(0.0, safe_y, test_velocity, danger_yaw);

  auto checker = create_default_checker();

  // Drive state_a to CRITICAL: safe baseline, then continuous danger until ON buffer expires.
  HysteresisState state_a;
  checker.update_departure_status(
    traj_safe, create_ego_state(traj_safe, test_velocity, 0.0), state_a);
  checker.update_departure_status(
    traj_danger, create_ego_state(traj_danger, test_velocity, 0.1), state_a);
  auto res_a = checker.update_departure_status(
    traj_danger, create_ego_state(traj_danger, test_velocity, 0.2), state_a);

  // Assert state_a is CRITICAL.
  EXPECT_TRUE(res_a.status == DepartureType::CRITICAL)
    << "state_a should be CRITICAL after the ON buffer expires.";

  // Act: evaluate a SAFE trajectory against a fresh, independent state_b at the same time.
  HysteresisState state_b;
  auto res_b = checker.update_departure_status(
    traj_safe, create_ego_state(traj_safe, test_velocity, 0.2), state_b);

  // Assert: state_b is unaffected by state_a's critical history.
  EXPECT_TRUE(res_b.status == DepartureType::NONE)
    << "Independent state_b must stay NONE and not inherit state_a's CRITICAL holdover.";
}

// ==============================================================================
// Low Boundary Footprint Offset Tests
// ==============================================================================
TEST(UncrossableBoundaryCheckerTest, TestInvalidFootprintOffsetThrowsOnConstruction)
{
  // Verifies that an offset that removes the whole footprint width is rejected.
  // The default checker vehicle is 4.268 m wide (1.64 + 2.5 + 0.128), so this offset gives
  // -0.232 m.
  auto param = create_default_param();
  param.low_boundary.footprint_offset.left_m = -2.5;
  param.low_boundary.footprint_offset.right_m = -2.0;

  EXPECT_THROW(create_default_checker(param), std::invalid_argument);
}

TEST(UncrossableBoundaryCheckerTest, TestInvalidFootprintOffsetThrowsOnUpdate)
{
  // Verifies that a parameter update with an invalid offset is rejected.
  // The default checker vehicle is 4.89 m long (1.0 + 2.79 + 1.1), so this offset gives -0.11 m.
  auto checker = create_default_checker();
  auto param = create_default_param();
  param.low_boundary.footprint_offset.front_m = -5.0;

  EXPECT_THROW(checker.update_parameters(param), std::invalid_argument);
}

// clang-format off
/**
 * Low boundary footprint tests:
 *
 *    Y ^
 *  2.0 +----------------------------------  road border, z set by each test
 *      |  : 0.18 m from the original footprint, 0.28 m with the left offset of -0.1 m
 * 1.82 +----------------------------------  left side of the original footprint
 *      |
 * -1.5 |  >>> stopped trajectory           ---> X
 *
 * The left side is at Y = -1.5 + 0.82 + 2.5 = 1.82 (half of the tread plus the left overhang).
 * The test vehicle is 0.128 m high, and the checker skips a border that is 0.128 m or more above
 * ego. So the tall border is at z = 0.1 and the height threshold is 0.05 m.
 */
// clang-format on
TEST(UncrossableBoundaryCheckerTest, TestLowBoundaryUsesFootprintOffset)
{
  // Arrange: a border at the ego z has a height of 0.0 m, lower than the 0.05 m threshold.
  auto param = create_default_param();
  param.low_boundary.height_threshold_m = 0.05;
  param.low_boundary.footprint_offset.left_m = -0.1;
  auto checker = create_default_checker(param, 0.0);
  const auto traj = create_trajectory(0.0, -1.5, 0.0);
  const auto ego_state = create_ego_state(traj, 0.0);

  // Act:
  HysteresisState state;
  const auto result = checker.update_departure_status(traj, ego_state, state);

  // Assert: the left side moves to Y = 1.72, so the distance is 2.0 - 1.72 = 0.28.
  EXPECT_NEAR(result.lat_dist_to_uncrossable_bound, 0.28, 1e-6);
}

TEST(UncrossableBoundaryCheckerTest, TestTallBoundaryUsesOriginalFootprint)
{
  // Arrange: a border at z = 0.1 has a height of 0.1 m, not lower than the 0.05 m threshold.
  auto param = create_default_param();
  param.low_boundary.height_threshold_m = 0.05;
  param.low_boundary.footprint_offset.left_m = -0.1;
  auto checker = create_default_checker(param, 0.1);
  const auto traj = create_trajectory(0.0, -1.5, 0.0);
  const auto ego_state = create_ego_state(traj, 0.0);

  // Act:
  HysteresisState state;
  const auto result = checker.update_departure_status(traj, ego_state, state);

  // Assert: the left side stays at Y = 1.82, so the distance is 2.0 - 1.82 = 0.18.
  EXPECT_NEAR(result.lat_dist_to_uncrossable_bound, 0.18, 1e-6);
}

TEST(UncrossableBoundaryCheckerTest, TestZeroHeightThresholdUsesOriginalFootprint)
{
  // Arrange: the same border at the ego z as the low boundary test, but with a threshold of 0.0.
  auto param = create_default_param();
  param.low_boundary.height_threshold_m = 0.0;
  param.low_boundary.footprint_offset.left_m = -0.1;
  auto checker = create_default_checker(param, 0.0);
  const auto traj = create_trajectory(0.0, -1.5, 0.0);
  const auto ego_state = create_ego_state(traj, 0.0);

  // Act:
  HysteresisState state;
  const auto result = checker.update_departure_status(traj, ego_state, state);

  // Assert: the low boundary check is off, so the distance is 2.0 - 1.82 = 0.18.
  EXPECT_NEAR(result.lat_dist_to_uncrossable_bound, 0.18, 1e-6);
}
}  // namespace autoware::boundary_departure_checker
