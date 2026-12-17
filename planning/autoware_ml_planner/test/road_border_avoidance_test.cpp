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

#include "autoware/ml_planner/postprocessing/road_border_avoidance.hpp"

#include <autoware_utils/geometry/geometry.hpp>

#include <boost/geometry.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <random>
#include <vector>

namespace autoware::ml_planner::test
{
using autoware::ml_planner::postprocess::footprint_intersects;
using autoware::ml_planner::postprocess::RoadBorder;
using autoware::ml_planner::postprocess::RoadBorderAvoidance;
using autoware::ml_planner::postprocess::RoadBorderAvoidanceParams;
using autoware_planning_msgs::msg::Trajectory;
using autoware_planning_msgs::msg::TrajectoryPoint;
using autoware_utils_geometry::LinearRing2d;
using autoware_utils_geometry::LineString2d;

class RoadBorderAvoidanceTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    // Vehicle width = wheel_tread + left/right overhangs = 1.6 + 0.1 + 0.1 = 1.8 m
    // -> half width 0.9 m; with footprint_margin_m = 0.2 the required lateral
    // clearance to a parallel border is 1.1 m.
    vehicle_info_ = autoware::vehicle_info_utils::createVehicleInfo(
      0.3, 0.2, 2.75, 1.6, 1.0, 1.0, 0.1, 0.1, 2.0, 0.7);
    params_.enable = true;
    params_.footprint_margin_m = 0.2;

    ego_pose_.orientation.w = 1.0;
  }

  // Straight trajectory along +x at the given y, heading +x.
  static Trajectory make_straight_trajectory(const double y, const size_t num_points = 20)
  {
    Trajectory trajectory;
    trajectory.header.frame_id = "map";
    for (size_t i = 1; i <= num_points; ++i) {
      TrajectoryPoint point;
      point.pose.position.x = static_cast<double>(i);
      point.pose.position.y = y;
      point.pose.orientation = autoware_utils::create_quaternion_from_yaw(0.0);
      trajectory.points.push_back(point);
    }
    return trajectory;
  }

  // Border parallel to the x axis at the given y.
  static LineString2d make_parallel_border(const double y)
  {
    LineString2d border;
    border.emplace_back(-10.0, y);
    border.emplace_back(50.0, y);
    return border;
  }

  RoadBorderAvoidanceParams params_;
  autoware::vehicle_info_utils::VehicleInfo vehicle_info_;
  geometry_msgs::msg::Pose ego_pose_;
};

TEST_F(RoadBorderAvoidanceTest, NoOpWhenClear)
{
  RoadBorderAvoidance avoidance(params_, vehicle_info_);
  avoidance.set_road_borders({make_parallel_border(5.0)});

  const auto raw = make_straight_trajectory(0.0);
  const auto result = avoidance.adjust(raw, ego_pose_);

  EXPECT_EQ(result.num_shifted_points, 0U);
  EXPECT_EQ(result.num_unresolved_points, 0U);
  ASSERT_EQ(result.trajectory.points.size(), raw.points.size());
  for (size_t i = 0; i < raw.points.size(); ++i) {
    EXPECT_DOUBLE_EQ(result.trajectory.points[i].pose.position.x, raw.points[i].pose.position.x);
    EXPECT_DOUBLE_EQ(result.trajectory.points[i].pose.position.y, raw.points[i].pose.position.y);
  }
}

TEST_F(RoadBorderAvoidanceTest, ShiftsAwayFromLeftBorder)
{
  RoadBorderAvoidance avoidance(params_, vehicle_info_);
  // Border on the left at y = 1.0 < required clearance 1.1 -> overlap, shift to -y.
  avoidance.set_road_borders({make_parallel_border(1.0)});

  const auto raw = make_straight_trajectory(0.0);
  const auto result = avoidance.adjust(raw, ego_pose_);

  EXPECT_GT(result.num_shifted_points, 0U);
  EXPECT_EQ(result.num_unresolved_points, 0U);
  for (const auto & point : result.trajectory.points) {
    EXPECT_LT(point.pose.position.y, 0.0);
  }

  // The adjusted trajectory must be clear: a second pass is a no-op.
  const auto second = avoidance.adjust(result.trajectory, ego_pose_);
  EXPECT_EQ(second.num_shifted_points, 0U);
  EXPECT_EQ(second.num_unresolved_points, 0U);
}

TEST_F(RoadBorderAvoidanceTest, ShiftsAwayFromRightBorder)
{
  RoadBorderAvoidance avoidance(params_, vehicle_info_);
  avoidance.set_road_borders({make_parallel_border(-1.0)});

  const auto raw = make_straight_trajectory(0.0);
  const auto result = avoidance.adjust(raw, ego_pose_);

  EXPECT_GT(result.num_shifted_points, 0U);
  for (const auto & point : result.trajectory.points) {
    EXPECT_GT(point.pose.position.y, 0.0);
  }
}

TEST_F(RoadBorderAvoidanceTest, CapsShiftAndReportsUnresolved)
{
  params_.max_lateral_shift_m = 0.3;  // not enough to clear a deeply overlapping border
  RoadBorderAvoidance avoidance(params_, vehicle_info_);
  avoidance.set_road_borders({make_parallel_border(0.0)});  // border through the path

  const auto raw = make_straight_trajectory(0.0);
  const auto result = avoidance.adjust(raw, ego_pose_);

  EXPECT_EQ(result.num_shifted_points, 0U);
  EXPECT_GT(result.num_unresolved_points, 0U);
  // The capped shift is still applied.
  for (const auto & point : result.trajectory.points) {
    EXPECT_NEAR(std::abs(point.pose.position.y), 0.3, 1e-9);
  }
}

TEST_F(RoadBorderAvoidanceTest, IgnoresPointsBeforeStartTime)
{
  params_.start_time_s = 1.0;
  RoadBorderAvoidance avoidance(params_, vehicle_info_);
  avoidance.set_road_borders({make_parallel_border(1.0)});

  auto raw = make_straight_trajectory(0.0);
  for (size_t i = 0; i < raw.points.size(); ++i) {
    raw.points[i].time_from_start = rclcpp::Duration::from_seconds(0.1 * (i + 1));
  }
  const auto result = avoidance.adjust(raw, ego_pose_);

  for (size_t i = 0; i < raw.points.size(); ++i) {
    const double time_s = rclcpp::Duration(raw.points[i].time_from_start).seconds();
    if (time_s < params_.start_time_s) {
      EXPECT_DOUBLE_EQ(result.trajectory.points[i].pose.position.y, 0.0);
    } else {
      EXPECT_LT(result.trajectory.points[i].pose.position.y, 0.0);
    }
  }
}

TEST_F(RoadBorderAvoidanceTest, PropagatesShiftToSubsequentPoints)
{
  // Border alongside only the first part of the trajectory (ends at x = 5).
  LineString2d border;
  border.emplace_back(-10.0, 1.0);
  border.emplace_back(5.0, 1.0);

  {
    params_.propagate_shift = true;
    RoadBorderAvoidance avoidance(params_, vehicle_info_);
    avoidance.set_road_borders({border});
    const auto result = avoidance.adjust(make_straight_trajectory(0.0), ego_pose_);
    EXPECT_GT(result.num_shifted_points, 0U);
    // The offset is carried to the end of the trajectory.
    EXPECT_LT(result.trajectory.points.back().pose.position.y, 0.0);
  }
  {
    params_.propagate_shift = false;
    RoadBorderAvoidance avoidance(params_, vehicle_info_);
    avoidance.set_road_borders({border});
    const auto result = avoidance.adjust(make_straight_trajectory(0.0), ego_pose_);
    EXPECT_GT(result.num_shifted_points, 0U);
    // Without propagation the tail stays on the raw output.
    EXPECT_DOUBLE_EQ(result.trajectory.points.back().pose.position.y, 0.0);
  }
}

TEST_F(RoadBorderAvoidanceTest, BisectsAfterThreeLinearSteps)
{
  // Half-width + margin = 1.1 m. Border at y=0.73 needs ~0.37 m of shift, so the first
  // three 0.1 m probes still collide and bisection must land between 0.3 m and 0.4 m.
  params_.shift_step_m = 0.1;
  RoadBorderAvoidance avoidance(params_, vehicle_info_);
  avoidance.set_road_borders({make_parallel_border(0.73)});

  const auto result = avoidance.adjust(make_straight_trajectory(0.0), ego_pose_);
  ASSERT_GT(result.num_shifted_points, 0U);
  EXPECT_EQ(result.num_unresolved_points, 0U);
  for (const auto & point : result.trajectory.points) {
    EXPECT_LT(point.pose.position.y, -0.3);
    EXPECT_GT(point.pose.position.y, -0.4);
  }
}

TEST_F(RoadBorderAvoidanceTest, IgnoresBordersOutsideSearchRadius)
{
  params_.search_radius_m = 10.0;
  RoadBorderAvoidance avoidance(params_, vehicle_info_);
  LineString2d far_border;
  far_border.emplace_back(100.0, 1.0);
  far_border.emplace_back(150.0, 1.0);
  avoidance.set_road_borders({far_border});

  const auto raw = make_straight_trajectory(0.0);
  const auto result = avoidance.adjust(raw, ego_pose_);
  EXPECT_EQ(result.num_shifted_points, 0U);
  EXPECT_EQ(result.num_unresolved_points, 0U);
}

TEST_F(RoadBorderAvoidanceTest, IgnoresBordersOnAnotherLevel)
{
  RoadBorderAvoidance avoidance(params_, vehicle_info_);
  // Overpass borders crossing the path perpendicularly, 6 m above the ego road.
  std::vector<RoadBorder> borders;
  for (const double x : {9.0, 11.0}) {
    RoadBorder border;
    border.line.emplace_back(x, -20.0);
    border.line.emplace_back(x, 20.0);
    border.z = {6.0, 6.0};
    borders.push_back(border);
  }
  avoidance.set_road_borders(borders);

  const auto raw = make_straight_trajectory(0.0);
  const auto result = avoidance.adjust(raw, ego_pose_);
  EXPECT_EQ(result.num_shifted_points, 0U);
  EXPECT_EQ(result.num_unresolved_points, 0U);
}

TEST_F(RoadBorderAvoidanceTest, FollowsBorderHeightOnSlope)
{
  params_.propagate_shift = false;  // every point must detect the border by itself
  RoadBorderAvoidance avoidance(params_, vehicle_info_);
  // Ramp climbing 10 % while the trajectory keeps the ego height (as the model output does).
  // The left border at y = 1.0 rises 6 m over 60 m but is still on the ego road.
  RoadBorder border;
  border.line = make_parallel_border(1.0);
  border.z = {-1.0, 5.0};
  avoidance.set_road_borders(std::vector<RoadBorder>{border});

  const auto raw = make_straight_trajectory(0.0, 40);
  const auto result = avoidance.adjust(raw, ego_pose_);
  EXPECT_EQ(result.num_unresolved_points, 0U);
  for (const auto & point : result.trajectory.points) {
    EXPECT_LT(point.pose.position.y, 0.0);
  }
}

TEST_F(RoadBorderAvoidanceTest, IgnoresOverpassPartOfBorderOnEgoLevel)
{
  RoadBorderAvoidance avoidance(params_, vehicle_info_);
  // One line string: runs on the ego level at y = 1.5 (clear of the footprint), climbs, and
  // crosses over the path at x = 10 on an overpass 6 m above.
  RoadBorder border;
  border.line.emplace_back(-10.0, 1.5);
  border.line.emplace_back(9.0, 1.5);
  border.line.emplace_back(10.0, 1.5);
  border.line.emplace_back(10.0, -20.0);
  border.z = {0.0, 0.0, 6.0, 6.0};
  avoidance.set_road_borders(std::vector<RoadBorder>{border});

  const auto raw = make_straight_trajectory(0.0);
  const auto result = avoidance.adjust(raw, ego_pose_);
  EXPECT_EQ(result.num_shifted_points, 0U);
  EXPECT_EQ(result.num_unresolved_points, 0U);
}

// The inflated footprint placed at (x, y) with heading yaw, as adjust() places it.
LinearRing2d placed_footprint(
  const LinearRing2d & base, const double x, const double y, const double yaw)
{
  LinearRing2d placed;
  for (const auto & p : base) {
    placed.emplace_back(
      std::cos(yaw) * p.x() - std::sin(yaw) * p.y() + x,
      std::sin(yaw) * p.x() + std::cos(yaw) * p.y() + y);
  }
  return placed;
}

TEST_F(RoadBorderAvoidanceTest, FootprintIntersectsAgreesWithBoostOnRandomSegments)
{
  const LinearRing2d base = vehicle_info_.createFootprint(params_.footprint_margin_m);
  std::mt19937 rng(7);
  std::uniform_real_distribution<double> coordinate(-8.0, 8.0);
  std::uniform_real_distribution<double> angle(-M_PI, M_PI);
  std::uniform_real_distribution<double> length(0.05, 12.0);
  size_t hits = 0;
  for (int pose = 0; pose < 50; ++pose) {
    const LinearRing2d footprint = placed_footprint(base, 1.0, -0.5, angle(rng));
    for (int i = 0; i < 2000; ++i) {
      const double x = coordinate(rng);
      const double y = coordinate(rng);
      const double heading = angle(rng);
      const double l = length(rng);
      LineString2d segment;
      segment.emplace_back(x, y);
      segment.emplace_back(x + l * std::cos(heading), y + l * std::sin(heading));
      const bool expected = boost::geometry::intersects(footprint, segment);
      ASSERT_EQ(footprint_intersects(footprint, segment), expected)
        << "pose " << pose << " segment " << i;
      hits += expected ? 1 : 0;
    }
  }
  // Both outcomes occur often, so the agreement is not one-sided.
  EXPECT_GT(hits, 10000U);
  EXPECT_LT(hits, 90000U);
}

TEST_F(RoadBorderAvoidanceTest, FootprintIntersectsCountsTouchingAndContainedSegments)
{
  // Axis-aligned footprint, x in [-1.2, 3.95] and y in [-1.1, 1.1]; the touching cases take
  // their coordinates from its vertices, so they touch exactly.
  const LinearRing2d footprint = vehicle_info_.createFootprint(params_.footprint_margin_m);
  const double front = footprint[0].x();
  const double left = footprint[0].y();
  const double rear = footprint[3].x();
  const auto segment = [](const double x0, const double y0, const double x1, const double y1) {
    LineString2d line;
    line.emplace_back(x0, y0);
    line.emplace_back(x1, y1);
    return line;
  };
  struct Case
  {
    const char * name;
    LineString2d line;
    bool intersects;
  };
  const std::vector<Case> cases{
    {"inside", segment(0.0, 0.0, 1.0, 0.5), true},
    {"crossing", segment(-5.0, 0.0, 10.0, 0.0), true},
    {"ends on the left edge", segment(1.0, left + 3.0, 1.0, left), true},
    {"along the left edge", segment(0.0, left, 2.0, left), true},
    {"touches the front left corner", segment(front, left, front + 2.0, left + 2.0), true},
    {"collinear past the front", segment(front + 0.5, left, front + 3.0, left), false},
    {"parallel just outside", segment(rear, left + 1e-6, front, left + 1e-6), false},
    {"far away", segment(20.0, 20.0, 30.0, 25.0), false},
    {"one point inside", LineString2d{{1.0, 0.5}}, true},
    {"one point on the left edge", LineString2d{{1.0, left}}, true},
    {"one point outside", LineString2d{{1.0, left + 1e-6}}, false},
  };
  for (const auto & c : cases) {
    EXPECT_EQ(footprint_intersects(footprint, c.line), c.intersects) << c.name;
    EXPECT_EQ(boost::geometry::intersects(footprint, c.line), c.intersects) << c.name;
  }
}

}  // namespace autoware::ml_planner::test
