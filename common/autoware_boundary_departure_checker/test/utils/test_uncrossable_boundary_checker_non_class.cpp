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

#include "autoware/boundary_departure_checker/detail/boundary_segment_finder.hpp"
#include "autoware/boundary_departure_checker/detail/geometry_projection.hpp"
#include "autoware/boundary_departure_checker/detail/severity_evaluator.hpp"
#include "autoware/boundary_departure_checker/detail/type_alias.hpp"
#include "autoware/boundary_departure_checker/detail/uncrossable_boundaries_rtree.hpp"

#include <autoware/motion_utils/distance/distance.hpp>
#include <autoware_vehicle_info_utils/vehicle_info_utils.hpp>

#include <gtest/gtest.h>

#include <memory>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

namespace autoware::boundary_departure_checker
{
namespace
{
TrajectoryPoint make_trajectory_point(double x, double y, double time)
{
  TrajectoryPoint p;
  p.pose.position.x = x;
  p.pose.position.y = y;
  p.time_from_start.sec = static_cast<int32_t>(time);
  p.time_from_start.nanosec = static_cast<uint32_t>((time - p.time_from_start.sec) * 1e9);
  return p;
}

FootprintSideSegments make_footprint_sides(Segment2d left, Segment2d right)
{
  FootprintSideSegments s;
  s.left = std::move(left);
  s.right = std::move(right);
  return s;
}

BoundarySegmentsBySide make_boundaries(
  const std::vector<Segment2d> & left_segments, const std::vector<Segment2d> & right_segments = {},
  const double z = 0.0)
{
  BoundarySegmentsBySide boundaries;
  for (const auto & seg : left_segments) {
    boundaries.left.emplace_back(
      Segment3d{seg.first.to_3d(z), seg.second.to_3d(z)}, IdxForRTreeSegment{1, 0, 1});
  }
  for (const auto & seg : right_segments) {
    boundaries.right.emplace_back(
      Segment3d{seg.first.to_3d(z), seg.second.to_3d(z)}, IdxForRTreeSegment{2, 0, 1});
  }
  return boundaries;
}
}  // namespace

// clang-format off
/**
 * TestParallelSegments:
 *
 *    Y ^
 *  1.0 |       [ Boundary Segment ] (X: 1.0 to 3.0)
 *      |       +------------------+
 *      |       : <--- lat_dist=1.0
 *  0.0 | +------------------+             ---> X
 *      | [   Ego Segment    ] (X: 0.0 to 2.0)
 *
 * Verifies shortest distance between two parallel segments with overlap.
 */
// clang-format on
TEST(UncrossableBoundaryTest, TestParallelSegments)
{
  // Verifies projection distance between parallel segments with partial longitudinal overlap.

  // Arrange:
  Segment2d ego_seg{{0.0, 0.0}, {2.0, 0.0}};
  Segment2d boundary_seg{{1.0, 1.0}, {3.0, 1.0}};

  // Act:
  auto result = geometry_projection::calc_nearest_projection(ego_seg, boundary_seg, 0);

  // Assert:
  ASSERT_TRUE(result.has_value());
  EXPECT_NEAR(result->lat_dist, 1.0, 1e-6);
  EXPECT_GE(result->pt_on_ego.x(), 0.0);
  EXPECT_LE(result->pt_on_ego.x(), 2.0);
}

// clang-format off
/**
 * TestPerpendicularNonIntersecting:
 *
 *    Y ^
 *  1.0 |               | [ Boundary ]
 *      |               | (X=2.0, Y: -1 to 1)
 *  0.0 | +-------+     | lat_dist=1.0     ---> X
 *      | (Ego)         |
 * -1.0 | (X: 0 to 1)   |
 *
 * Verifies shortest distance between perpendicular segments.
 */
// clang-format on
TEST(UncrossableBoundaryTest, TestPerpendicularNonIntersecting)
{
  // Verifies that perpendicular non-intersecting segments yield correct shortest distance.

  // Arrange:
  Segment2d ego_seg{{0.0, 0.0}, {1.0, 0.0}};
  Segment2d boundary_seg{{2.0, -1.0}, {2.0, 1.0}};

  // Act:
  auto result = geometry_projection::calc_nearest_projection(ego_seg, boundary_seg, 0);

  // Assert:
  ASSERT_TRUE(result.has_value());
  EXPECT_NEAR(result->lat_dist, 1.0, 1e-6);
  EXPECT_DOUBLE_EQ(result->pt_on_ego.x(), 1.0);
  EXPECT_DOUBLE_EQ(result->pt_on_bound.x(), 2.0);
}

// clang-format off
/**
 * TestCollinearSegments:
 *
 *    Y ^
 *      |
 *  0.0 | +-------+     +-------+          ---> X
 *      |  (Ego)         (Boundary)
 *      |  (X:0 to 1)    (X:2 to 3)
 *      |         (Gap: No Projection)
 *
 * Verifies that no projection is found for collinear separated segments.
 */
// clang-format on
TEST(UncrossableBoundaryTest, TestCollinearSegments)
{
  // Verifies that no projection is found for collinear but longitudinally separated segments.

  // Arrange:
  Segment2d ego_seg{{0.0, 0.0}, {1.0, 0.0}};
  Segment2d boundary_seg{{2.0, 0.0}, {3.0, 0.0}};

  // Act:
  auto result = geometry_projection::calc_nearest_projection(ego_seg, boundary_seg, 0);

  // Assert:
  ASSERT_FALSE(result.has_value());
}

TEST(UncrossableBoundaryTest, TestMiddleOfSegmentCrossingForLonDist)
{
  // Verifies accurate longitudinal distance calculation when boundary crosses in the middle of an
  // ego segment.

  // Arrange:
  TrajectoryPoints ego_pred_traj = {
    make_trajectory_point(0.0, 0.0, 0.0), make_trajectory_point(10.0, 0.0, 1.0),
    make_trajectory_point(20.0, 0.0, 2.0)};

  FootprintSideSegmentsArray ego_sides = {
    make_footprint_sides(Segment2d{{2.0, 1.0}, {-2.0, 1.0}}, Segment2d{{2.0, -1.0}, {-2.0, -1.0}}),
    make_footprint_sides(Segment2d{{12.0, 1.0}, {8.0, 1.0}}, Segment2d{{12.0, -1.0}, {8.0, -1.0}}),
    make_footprint_sides(
      Segment2d{{22.0, 1.0}, {18.0, 1.0}}, Segment2d{{22.0, -1.0}, {18.0, -1.0}})};

  BoundarySegmentsBySide boundaries = make_boundaries({Segment2d{{10.0, 0.0}, {10.0, 2.0}}});

  // Act:
  auto result = boundary_segment_finder::get_closest_boundary_segments_from_side(
    ego_pred_traj, boundaries, ego_sides);

  // Assert:
  ASSERT_EQ(result.left.size(), 3);
  const auto & proj_at_i = result.left[1];
  EXPECT_DOUBLE_EQ(proj_at_i.lat_dist, 0.0);
  EXPECT_DOUBLE_EQ(proj_at_i.pt_on_ego.x(), 10.0);
  EXPECT_DOUBLE_EQ(proj_at_i.ego_front_to_proj_offset_m, 2.0);
  EXPECT_DOUBLE_EQ(proj_at_i.dist_along_trajectory_m, 10.0);
}

TEST(UncrossableBoundaryTest, TestRealisticLaneDeparture)
{
  // Verifies signed lateral distance transitions during a realistic left-side departure.

  // Arrange:
  TrajectoryPoints ego_pred_traj = {
    make_trajectory_point(0.0, 0.0, 0.0), make_trajectory_point(24.0, 7.0, 1.0),
    make_trajectory_point(48.0, 14.0, 2.0), make_trajectory_point(72.0, 21.0, 3.0),
    make_trajectory_point(96.0, 28.0, 4.0)};

  FootprintSideSegmentsArray ego_sides = {
    make_footprint_sides(Segment2d{{4.1, 3.8}, {-5.5, 1.0}}, Segment2d{{5.5, -1.0}, {-4.1, -3.8}}),
    make_footprint_sides(Segment2d{{28.1, 10.8}, {18.5, 8.0}}, Segment2d{{29.5, 6.0}, {19.9, 3.2}}),
    make_footprint_sides(
      Segment2d{{52.1, 17.8}, {42.5, 15.0}}, Segment2d{{53.5, 13.0}, {43.9, 10.2}}),
    make_footprint_sides(
      Segment2d{{76.1, 24.8}, {66.5, 22.0}}, Segment2d{{77.5, 20.0}, {67.9, 17.2}}),
    make_footprint_sides(
      Segment2d{{100.1, 31.8}, {90.5, 29.0}}, Segment2d{{101.5, 27.0}, {91.9, 24.2}})};

  BoundarySegmentsBySide boundaries = make_boundaries(
    {Segment2d{{-10.0, 9.4}, {120.0, 9.4}}}, {Segment2d{{-10.0, -5.0}, {120.0, -5.0}}});

  // Act:
  auto result = boundary_segment_finder::get_closest_boundary_segments_from_side(
    ego_pred_traj, boundaries, ego_sides);

  // Assert:
  EXPECT_NEAR(result.left[0].lat_dist, 5.6, 1e-6);
  EXPECT_NEAR(result.left[1].lat_dist, 0.0, 1e-6);
  EXPECT_NEAR(result.left[2].lat_dist, -5.6, 1e-6);
}

TEST(UncrossableBoundaryTest, TestRealisticRightLaneDeparture)
{
  // Verifies signed lateral distance transitions during a realistic right-side departure.

  // Arrange:
  TrajectoryPoints ego_pred_traj = {
    make_trajectory_point(0.0, 0.0, 0.0), make_trajectory_point(24.0, -7.0, 1.0),
    make_trajectory_point(48.0, -14.0, 2.0), make_trajectory_point(72.0, -21.0, 3.0),
    make_trajectory_point(96.0, -28.0, 4.0)};

  FootprintSideSegmentsArray ego_sides = {
    make_footprint_sides(Segment2d{{5.5, 1.0}, {-4.1, 3.8}}, Segment2d{{4.1, -3.8}, {-5.5, -1.0}}),
    make_footprint_sides(
      Segment2d{{29.5, -6.0}, {19.9, -3.2}}, Segment2d{{28.1, -10.8}, {18.5, -8.0}}),
    make_footprint_sides(
      Segment2d{{53.5, -13.0}, {43.9, -10.2}}, Segment2d{{52.1, -17.8}, {42.5, -15.0}}),
    make_footprint_sides(
      Segment2d{{77.5, -20.0}, {67.9, -17.2}}, Segment2d{{76.1, -24.8}, {66.5, -22.0}}),
    make_footprint_sides(
      Segment2d{{101.5, -27.0}, {91.9, -24.2}}, Segment2d{{100.1, -31.8}, {90.5, -29.0}})};

  BoundarySegmentsBySide boundaries = make_boundaries(
    {Segment2d{{-10.0, 5.0}, {120.0, 5.0}}}, {Segment2d{{-10.0, -9.4}, {120.0, -9.4}}});

  // Act:
  auto result = boundary_segment_finder::get_closest_boundary_segments_from_side(
    ego_pred_traj, boundaries, ego_sides);

  // Assert:
  EXPECT_NEAR(result.right[0].lat_dist, 5.6, 1e-6);
  EXPECT_NEAR(result.right[1].lat_dist, 0.0, 1e-6);
  EXPECT_NEAR(result.right[2].lat_dist, -5.6, 1e-6);
}

// clang-format off
/**
 * Footprints in the low boundary tests (ego at the origin, z = 0.0, threshold 0.3 m):
 *
 *    Y ^
 *  1.0 | +---------------+   original footprint side
 *  0.8 | +---------------+   low boundary footprint side (0.2 m smaller on each side)
 *  0.0 |        ego                                     ---> X
 * -0.8 | +---------------+
 * -1.0 | +---------------+
 *       -2.0           2.0
 *
 * A border with z = 0.1 is low and is measured from the low boundary footprint.
 * A border with z = 1.0 is tall and is measured from the original footprint.
 */
// clang-format on
TEST(UncrossableBoundaryTest, TestLowBoundaryMeasuredFromLowBoundaryFootprint)
{
  // Arrange: a left border at y = 1.5 and z = 0.1, so its height of 0.1 m is lower than 0.3 m.
  const TrajectoryPoints ego_pred_traj = {make_trajectory_point(0.0, 0.0, 0.0)};
  const FootprintSideSegmentsArray original_sides = {
    make_footprint_sides(Segment2d{{2.0, 1.0}, {-2.0, 1.0}}, Segment2d{{2.0, -1.0}, {-2.0, -1.0}})};
  const FootprintSideSegmentsArray low_boundary_sides = {
    make_footprint_sides(Segment2d{{2.0, 0.8}, {-2.0, 0.8}}, Segment2d{{2.0, -0.8}, {-2.0, -0.8}})};
  const auto boundaries = make_boundaries({Segment2d{{-10.0, 1.5}, {10.0, 1.5}}}, {}, 0.1);

  // Act:
  const auto result = boundary_segment_finder::get_closest_boundary_segments_from_side(
    ego_pred_traj, boundaries, original_sides, low_boundary_sides, 0.3);

  // Assert: 1.5 - 0.8 = 0.7, from the low boundary footprint side.
  ASSERT_EQ(result.left.size(), 1U);
  EXPECT_NEAR(result.left[0].lat_dist, 0.7, 1e-6);
  EXPECT_NEAR(result.left[0].pt_on_ego.y(), 0.8, 1e-6);
}

TEST(UncrossableBoundaryTest, TestTallBoundaryMeasuredFromOriginalFootprint)
{
  // Arrange: a left border at y = 1.5 and z = 1.0, so its height of 1.0 m is not lower than 0.3 m.
  const TrajectoryPoints ego_pred_traj = {make_trajectory_point(0.0, 0.0, 0.0)};
  const FootprintSideSegmentsArray original_sides = {
    make_footprint_sides(Segment2d{{2.0, 1.0}, {-2.0, 1.0}}, Segment2d{{2.0, -1.0}, {-2.0, -1.0}})};
  const FootprintSideSegmentsArray low_boundary_sides = {
    make_footprint_sides(Segment2d{{2.0, 0.8}, {-2.0, 0.8}}, Segment2d{{2.0, -0.8}, {-2.0, -0.8}})};
  const auto boundaries = make_boundaries({Segment2d{{-10.0, 1.5}, {10.0, 1.5}}}, {}, 1.0);

  // Act:
  const auto result = boundary_segment_finder::get_closest_boundary_segments_from_side(
    ego_pred_traj, boundaries, original_sides, low_boundary_sides, 0.3);

  // Assert: 1.5 - 1.0 = 0.5, from the original footprint side.
  ASSERT_EQ(result.left.size(), 1U);
  EXPECT_NEAR(result.left[0].lat_dist, 0.5, 1e-6);
  EXPECT_NEAR(result.left[0].pt_on_ego.y(), 1.0, 1e-6);
}

TEST(UncrossableBoundaryTest, TestCloserOfLowAndTallBoundaryIsKept)
{
  // Arrange: each side has one low border (z = 0.1) and one tall border (z = 1.0).
  // make_boundaries gives one z to all its segments, so the two groups are made apart and joined.
  // Left: low at y = 1.3 gives 0.5, tall at y = 1.4 gives 0.4, so the tall border is kept.
  // Right: low at y = -1.1 gives 0.3, tall at y = -1.5 gives 0.5, so the low border is kept.
  const TrajectoryPoints ego_pred_traj = {make_trajectory_point(0.0, 0.0, 0.0)};
  const FootprintSideSegmentsArray original_sides = {
    make_footprint_sides(Segment2d{{2.0, 1.0}, {-2.0, 1.0}}, Segment2d{{2.0, -1.0}, {-2.0, -1.0}})};
  const FootprintSideSegmentsArray low_boundary_sides = {
    make_footprint_sides(Segment2d{{2.0, 0.8}, {-2.0, 0.8}}, Segment2d{{2.0, -0.8}, {-2.0, -0.8}})};
  auto boundaries = make_boundaries(
    {Segment2d{{-10.0, 1.3}, {10.0, 1.3}}}, {Segment2d{{-10.0, -1.1}, {10.0, -1.1}}}, 0.1);
  const auto tall_boundaries = make_boundaries(
    {Segment2d{{-10.0, 1.4}, {10.0, 1.4}}}, {Segment2d{{-10.0, -1.5}, {10.0, -1.5}}}, 1.0);
  boundaries.left.push_back(tall_boundaries.left.front());
  boundaries.right.push_back(tall_boundaries.right.front());

  // Act:
  const auto result = boundary_segment_finder::get_closest_boundary_segments_from_side(
    ego_pred_traj, boundaries, original_sides, low_boundary_sides, 0.3);

  // Assert:
  ASSERT_EQ(result.left.size(), 1U);
  EXPECT_NEAR(result.left[0].lat_dist, 0.4, 1e-6);
  EXPECT_NEAR(result.left[0].pt_on_bound.y(), 1.4, 1e-6);
  ASSERT_EQ(result.right.size(), 1U);
  EXPECT_NEAR(result.right[0].lat_dist, 0.3, 1e-6);
  EXPECT_NEAR(result.right[0].pt_on_bound.y(), -1.1, 1e-6);
}

TEST(UncrossableBoundaryTest, TestZeroHeightThresholdMeasuresFromOriginalFootprint)
{
  // Arrange: the same low left border as the low boundary test, but with a threshold of 0.0.
  const TrajectoryPoints ego_pred_traj = {make_trajectory_point(0.0, 0.0, 0.0)};
  const FootprintSideSegmentsArray original_sides = {
    make_footprint_sides(Segment2d{{2.0, 1.0}, {-2.0, 1.0}}, Segment2d{{2.0, -1.0}, {-2.0, -1.0}})};
  const FootprintSideSegmentsArray low_boundary_sides = {
    make_footprint_sides(Segment2d{{2.0, 0.8}, {-2.0, 0.8}}, Segment2d{{2.0, -0.8}, {-2.0, -0.8}})};
  const auto boundaries = make_boundaries({Segment2d{{-10.0, 1.5}, {10.0, 1.5}}}, {}, 0.1);

  // Act:
  const auto result = boundary_segment_finder::get_closest_boundary_segments_from_side(
    ego_pred_traj, boundaries, original_sides, low_boundary_sides, 0.0);

  // Assert: the low boundary check is off, so 1.5 - 1.0 = 0.5 from the original footprint side.
  ASSERT_EQ(result.left.size(), 1U);
  EXPECT_NEAR(result.left[0].lat_dist, 0.5, 1e-6);
  EXPECT_NEAR(result.left[0].pt_on_ego.y(), 1.0, 1e-6);
}

TEST(UncrossableBoundaryUtilsTest, TestCalcJudgeLineDist)
{
  // Verifies braking distance calculation with jerk and acceleration limits.

  // Arrange:
  constexpr double acceleration = 0.0;
  constexpr double max_stop_accel = -4.0;
  constexpr double max_stop_jerk = -10.0;
  constexpr double delay_time = 1.0;
  constexpr double v_test = 10.0;

  // Act:
  const auto dist_opt = autoware::motion_utils::calculate_stop_distance(
    v_test, acceleration, max_stop_accel, max_stop_jerk, delay_time);

  // Assert:
  ASSERT_TRUE(dist_opt.has_value());
  EXPECT_GT(*dist_opt, 22.5);
}

TEST(UncrossableBoundaryUtilsTest, TestPointToSegmentProjection)
{
  // Verifies point-to-segment projection and resulting distance.

  // Arrange:
  autoware_utils_geometry::Point2d p{0.5, 1.0};
  Segment2d segment{{0.0, 0.0}, {1.0, 0.0}};

  // Act:
  auto result = geometry_projection::point_to_segment_projection(p, segment);

  // Assert:
  ASSERT_TRUE(result.has_value());
  EXPECT_DOUBLE_EQ(result->second, 1.0);
}

TEST(UncrossableBoundaryUtilsTest, TestIsUncrossableType)
{
  // Verifies boundary type filtering logic.

  // Arrange:
  lanelet::LineString3d ls(lanelet::utils::getId());
  ls.attributes()[lanelet::AttributeName::Type] = "road_border";
  std::vector<std::string> types = {"road_border", "curb"};

  // Act & Assert:
  EXPECT_TRUE(UncrossableBoundariesRTree::is_uncrossable_type(types, ls));
  ls.attributes()[lanelet::AttributeName::Type] = "lane_divider";
  EXPECT_FALSE(UncrossableBoundariesRTree::is_uncrossable_type(types, ls));
}

TEST(UncrossableBoundaryUtilsTest, TestEvaluateProjectionsSeverityBackwardBuffer)
{
  // Verifies that backward buffering correctly identifies the start of a critical departure zone.

  // Arrange:
  Side<ProjectionsToBound> input;
  UncrossableBoundaryDepartureParam param;
  param.critical_departure_lateral_th_m = 0.5;
  param.time_to_departure_cutoff_s = 2.0;
  param.longitudinal_margin_m = 1.0;
  double min_braking_dist = 10.0;

  auto create_pt = [](size_t idx, double s, double time) {
    ProjectionToBound pt(idx);
    pt.lat_dist = 0.1;
    pt.dist_along_trajectory_m = s;
    pt.ego_front_to_proj_offset_m = 0.0;
    pt.time_from_start = time;
    pt.pt_on_ego = {s, 0.1};
    pt.pt_on_bound = {s, 0.0};
    return pt;
  };

  input.left.push_back(create_pt(0, 12.0, 2.4));
  input.left.push_back(create_pt(1, 13.0, 2.6));
  input.left.push_back(create_pt(2, 14.0, 2.8));
  input.left.push_back(create_pt(3, 15.0, 1.9));

  // Act:
  auto result = input.transform_each_side([&](const auto & side_value) {
    const auto min_to_bounds =
      severity_evaluator::filter_and_assign_departure_types(side_value, param, min_braking_dist);
    return severity_evaluator::apply_backward_buffer_and_filter(min_to_bounds, param);
  });

  // Assert:
  ASSERT_TRUE(result.left.has_value());
  EXPECT_DOUBLE_EQ(result.left->physical_departure_point.dist_along_trajectory_m, 15.0);
  EXPECT_DOUBLE_EQ(result.left->safety_buffer_start.dist_along_trajectory_m, 14.0);

  // Without a critical projection there is no departure pair to buffer backwards from.
  EXPECT_FALSE(severity_evaluator::apply_backward_buffer_and_filter({}, param).has_value());
}

TEST(UncrossableBoundaryUtilsTest, TestEvaluateProjectionsSeverityNearBoundary)
{
  // Verifies that a footprint that stays outside the critical margin is reported as
  // NEAR_BOUNDARY at its closest projection.

  // Arrange:
  const auto vehicle_info = autoware::vehicle_info_utils::createVehicleInfo(
    0.383, 0.235, 2.79, 1.64, 1.0, 1.1, 2.5, 0.128, 0.128, 0.70);

  UncrossableBoundaryDepartureParam param;
  param.critical_departure_lateral_th_m = 0.01;
  param.near_boundary_lateral_th_m = 0.5;
  param.time_to_departure_cutoff_s = 2.0;
  param.longitudinal_margin_m = 1.0;

  EgoDynamicState ego_state;
  ego_state.velocity = 0.0;
  ego_state.acceleration = 0.0;

  const auto create_pt = [](size_t idx, double lat_dist) {
    ProjectionToBound pt(idx);
    pt.lat_dist = lat_dist;
    pt.dist_along_trajectory_m = 10.0 + static_cast<double>(idx);
    pt.ego_front_to_proj_offset_m = 0.0;
    pt.time_from_start = 3.0 + static_cast<double>(idx);
    pt.pt_on_ego = {pt.dist_along_trajectory_m, lat_dist};
    pt.pt_on_bound = {pt.dist_along_trajectory_m, 0.0};
    return pt;
  };

  Side<ProjectionsToBound> input;
  input.left.push_back(create_pt(0, 0.9));
  input.left.push_back(create_pt(1, 0.4));
  input.left.push_back(create_pt(2, 0.2));
  input.left.push_back(create_pt(3, 0.6));

  input.right.push_back(create_pt(0, 3.0));

  // Act:
  const auto result =
    severity_evaluator::evaluate_projections_severity(input, param, ego_state, vehicle_info);

  // Assert:
  ASSERT_TRUE(result.left.has_value());
  EXPECT_EQ(result.left->physical_departure_point.departure_type, DepartureType::NEAR_BOUNDARY);
  EXPECT_DOUBLE_EQ(result.left->physical_departure_point.lat_dist, 0.2);

  ASSERT_TRUE(result.right.has_value());
  EXPECT_EQ(result.right->physical_departure_point.departure_type, DepartureType::NONE);

  EXPECT_TRUE(severity_evaluator::is_near_boundary(result));
  EXPECT_FALSE(severity_evaluator::is_critical(result));
  EXPECT_DOUBLE_EQ(severity_evaluator::get_min_lateral_distance_to_bound(result), 0.2);
}

TEST(UncrossableBoundaryUtilsTest, TestBuildUncrossableBoundariesRTree)
{
  // Verifies the construction and querying of an R-tree for uncrossable boundary segments.

  // Arrange
  lanelet::LaneletMapPtr map = std::make_shared<lanelet::LaneletMap>();
  lanelet::Point3d p1(lanelet::utils::getId(), 0.0, 0.0, 0.0);
  lanelet::Point3d p2(lanelet::utils::getId(), 1.0, 0.0, 0.0);
  lanelet::Point3d p3(lanelet::utils::getId(), 2.0, 0.0, 0.0);
  lanelet::LineString3d ls1(lanelet::utils::getId(), {p1, p2, p3});
  ls1.attributes()[lanelet::AttributeName::Type] = "road_border";
  map->add(ls1);
  std::vector<std::string> types = {"road_border"};

  // Act:
  UncrossableBoundariesRTree rtree(map, types);

  // Assert:
  std::vector<SegmentWithIdx> results = rtree.query(Point2d{0.5, 0.0}, 1);
  ASSERT_EQ(results.size(), 1);
  EXPECT_EQ(results.front().second.linestring_id, ls1.id());
}

TEST(UncrossableBoundaryUtilsTest, TestRTreeQueryReturnsTrulyNearestSegment)
{
  // Arrange: segment A goes down to the right, from (0, 4) to (4, 0). Segment B is horizontal,
  // from (0, 4.5) to (2, 4.5). The query point (1.0, 3.5) is 0.35 m from A and 1.0 m from B.
  lanelet::LaneletMapPtr map = std::make_shared<lanelet::LaneletMap>();
  lanelet::Point3d a1(lanelet::utils::getId(), 0.0, 4.0, 0.0);
  lanelet::Point3d a2(lanelet::utils::getId(), 4.0, 0.0, 0.0);
  lanelet::LineString3d ls_a(lanelet::utils::getId(), {a1, a2});
  ls_a.attributes()[lanelet::AttributeName::Type] = "road_border";
  map->add(ls_a);
  lanelet::Point3d b1(lanelet::utils::getId(), 0.0, 4.5, 0.0);
  lanelet::Point3d b2(lanelet::utils::getId(), 2.0, 4.5, 0.0);
  lanelet::LineString3d ls_b(lanelet::utils::getId(), {b1, b2});
  ls_b.attributes()[lanelet::AttributeName::Type] = "road_border";
  map->add(ls_b);
  const std::vector<std::string> types = {"road_border"};
  const UncrossableBoundariesRTree rtree(map, types);

  // Act:
  const auto results = rtree.query(Point2d{1.0, 3.5}, 1);

  // Assert: the nearest segment is A.
  ASSERT_EQ(results.size(), 1U);
  EXPECT_EQ(results.front().second.linestring_id, ls_a.id())
    << "A id: " << ls_a.id() << ", B id: " << ls_b.id();
}

TEST(UncrossableBoundaryUtilsTest, TestFindClosestBoundarySegmentsKeepsSegmentZ)
{
  // Arrange: a road border 1.0 m to the left of the ego left side, at z = 7.5.
  lanelet::LaneletMapPtr map = std::make_shared<lanelet::LaneletMap>();
  lanelet::Point3d p1(lanelet::utils::getId(), -2.0, 2.0, 7.5);
  lanelet::Point3d p2(lanelet::utils::getId(), 2.0, 2.0, 7.5);
  lanelet::LineString3d ls(lanelet::utils::getId(), {p1, p2});
  ls.attributes()[lanelet::AttributeName::Type] = "road_border";
  map->add(ls);
  const std::vector<std::string> types = {"road_border"};
  const UncrossableBoundariesRTree rtree(map, types);

  const Segment2d ego_left_side{{1.0, 1.0}, {-1.0, 1.0}};
  const Segment2d ego_right_side{{1.0, -1.0}, {-1.0, -1.0}};
  constexpr double ego_z = 7.0;
  constexpr double ego_height = 2.5;
  std::unordered_set<IdxForRTreeSegment, IdxForRTreeSegmentHash> unique_ids;

  // Act:
  const auto result = boundary_segment_finder::find_closest_boundary_segments(
    rtree, map, UncrossableBoundaryDepartureParam{}, ego_left_side, ego_right_side, ego_z,
    ego_height, unique_ids);

  // Assert:
  ASSERT_EQ(result.size(), 1U);
  EXPECT_DOUBLE_EQ(result.front().first.first.z(), 7.5);
  EXPECT_DOUBLE_EQ(result.front().first.second.z(), 7.5);
}

TEST(UncrossableBoundaryUtilsTest, TestCalcBoundaryHeightFlatSegmentAbovePoint)
{
  // Arrange: a flat border at z = 7.5, ego at z = 7.0.
  const Segment3d segment{{0.0, 1.0, 7.5}, {10.0, 1.0, 7.5}};
  const auto ego_position = autoware_utils_geometry::create_point(5.0, 0.0, 7.0);

  // Act:
  const auto height = boundary_segment_finder::calc_boundary_height(segment, ego_position);

  // Assert:
  EXPECT_DOUBLE_EQ(height, 0.5);
}

TEST(UncrossableBoundaryUtilsTest, TestCalcBoundaryHeightInterpolatesSlopedSegment)
{
  // Arrange: the border rises 1.0 m over 8.0 m. The closest point is a quarter along it.
  const Segment3d segment{{0.0, 1.0, 7.0}, {8.0, 1.0, 8.0}};
  const auto ego_position = autoware_utils_geometry::create_point(2.0, 0.0, 7.0);

  // Act:
  const auto height = boundary_segment_finder::calc_boundary_height(segment, ego_position);

  // Assert: z on the segment is 7.25, not the 8.0 of the higher end.
  EXPECT_DOUBLE_EQ(height, 0.25);
}

TEST(UncrossableBoundaryUtilsTest, TestCalcBoundaryHeightClampsToSegmentEnd)
{
  // Arrange: ego is beyond the end of the segment.
  const Segment3d segment{{0.0, 1.0, 7.0}, {4.0, 1.0, 8.0}};
  const auto ego_position = autoware_utils_geometry::create_point(6.0, 0.0, 7.5);

  // Act:
  const auto height = boundary_segment_finder::calc_boundary_height(segment, ego_position);

  // Assert: the closest point is the end at z = 8.0.
  EXPECT_DOUBLE_EQ(height, 0.5);
}

TEST(UncrossableBoundaryUtilsTest, TestCalcBoundaryHeightSegmentBelowPointIsNegative)
{
  // Arrange: a border 0.125 m below ego.
  const Segment3d segment{{0.0, 1.0, 6.875}, {4.0, 1.0, 6.875}};
  const auto ego_position = autoware_utils_geometry::create_point(2.0, 0.0, 7.0);

  // Act:
  const auto height = boundary_segment_finder::calc_boundary_height(segment, ego_position);

  // Assert:
  EXPECT_DOUBLE_EQ(height, -0.125);
}

TEST(UncrossableBoundaryUtilsTest, TestCalcBoundaryHeightZeroLengthSegmentUsesStartPoint)
{
  // Arrange: both segment ends are at the same x and y, for example a duplicate map point.
  const Segment3d segment{{1.0, 1.0, 7.5}, {1.0, 1.0, 9.0}};
  const auto ego_position = autoware_utils_geometry::create_point(0.0, 0.0, 7.0);

  // Act:
  const auto height = boundary_segment_finder::calc_boundary_height(segment, ego_position);

  // Assert: no division by zero, the start point z is used.
  EXPECT_DOUBLE_EQ(height, 0.5);
}

TEST(UncrossableBoundaryUtilsTest, TestSeparateByHeightSplitsAtThreshold)
{
  // Arrange: ego at z = 0.0 and a threshold of 0.3 m. Each border is flat, so its height is its z.
  const auto make_flat_segment = [](const lanelet::Id id, const double z) {
    return Segment3dWithIdx{Segment3d{{0.0, 1.0, z}, {10.0, 1.0, z}}, IdxForRTreeSegment(id, 0, 1)};
  };
  const std::vector<Segment3dWithIdx> segments{
    make_flat_segment(1, 0.1),    // curb: low
    make_flat_segment(2, 1.0),    // wall: tall
    make_flat_segment(3, 0.3),    // at the threshold: tall
    make_flat_segment(4, -0.2)};  // below ego: low
  const auto ego_position = autoware_utils_geometry::create_point(5.0, 0.0, 0.0);

  // Act:
  const auto result = boundary_segment_finder::separate_by_height(segments, ego_position, 0.3);

  // Assert: each group keeps the input order.
  ASSERT_EQ(result.low.size(), 2U);
  EXPECT_EQ(result.low[0].second.linestring_id, 1);
  EXPECT_EQ(result.low[1].second.linestring_id, 4);
  ASSERT_EQ(result.tall.size(), 2U);
  EXPECT_EQ(result.tall[0].second.linestring_id, 2);
  EXPECT_EQ(result.tall[1].second.linestring_id, 3);
}

TEST(UncrossableBoundaryUtilsTest, TestSeparateByHeightZeroThresholdKeepsAllTall)
{
  // Arrange: a border 0.2 m below ego. With a threshold of 0.0, the low boundary check is off.
  const std::vector<Segment3dWithIdx> segments{
    {Segment3d{{0.0, 1.0, -0.2}, {10.0, 1.0, -0.2}}, IdxForRTreeSegment(1, 0, 1)}};
  const auto ego_position = autoware_utils_geometry::create_point(5.0, 0.0, 0.0);

  // Act:
  const auto result = boundary_segment_finder::separate_by_height(segments, ego_position, 0.0);

  // Assert:
  EXPECT_TRUE(result.low.empty());
  ASSERT_EQ(result.tall.size(), 1U);
  EXPECT_EQ(result.tall[0].second.linestring_id, 1);
}
}  // namespace autoware::boundary_departure_checker
