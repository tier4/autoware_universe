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

#include "../../../src/filters/safety/collision_check_filter/assessment.hpp"
#include "../../../src/filters/safety/collision_check_filter/parameter.hpp"
#include "../../../src/filters/safety/collision_check_filter/trajectory_utils.hpp"

#include <geometry_msgs/msg/point32.hpp>

#include <gtest/gtest.h>
#include <lanelet2_core/LaneletMap.h>
#include <tf2/utils.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace autoware::trajectory_validator::plugin::safety
{
namespace
{
constexpr double kDefaultTimeResolution = GlobalParams{}.time_resolution;

geometry_msgs::msg::Pose create_pose(const double x, const double y, const double yaw = 0.0)
{
  geometry_msgs::msg::Pose pose;
  pose.position.x = x;
  pose.position.y = y;
  pose.position.z = 0.0;
  pose.orientation = autoware::universe_utils::createQuaternionFromYaw(yaw);
  return pose;
}

geometry_msgs::msg::Twist create_twist(
  const double linear_x, const double angular_z = 0.0, const double linear_y = 0.0)
{
  geometry_msgs::msg::Twist twist;
  twist.linear.x = linear_x;
  twist.linear.y = linear_y;
  twist.angular.z = angular_z;
  return twist;
}

TrajectoryPoints create_straight_trajectory_points(const std::vector<double> & xs)
{
  TrajectoryPoints traj_points;
  traj_points.reserve(xs.size());
  for (const auto x : xs) {
    TrajectoryPoint point;
    point.pose = create_pose(x, 0.0, 0.0);
    traj_points.push_back(point);
  }
  return traj_points;
}

autoware_perception_msgs::msg::Shape create_bounding_box_shape(
  const double length = 4.0, const double width = 2.0)
{
  autoware_perception_msgs::msg::Shape shape;
  shape.type = autoware_perception_msgs::msg::Shape::BOUNDING_BOX;
  shape.dimensions.x = length;
  shape.dimensions.y = width;
  shape.dimensions.z = 1.5;
  return shape;
}

autoware_perception_msgs::msg::Shape create_cylinder_shape(const double diameter = 2.0)
{
  autoware_perception_msgs::msg::Shape shape;
  shape.type = autoware_perception_msgs::msg::Shape::CYLINDER;
  shape.dimensions.x = diameter;
  shape.dimensions.y = diameter;
  shape.dimensions.z = 1.5;
  return shape;
}

autoware_perception_msgs::msg::PredictedObject create_predicted_object(
  const geometry_msgs::msg::Pose & initial_pose, const geometry_msgs::msg::Twist & initial_twist,
  const autoware_perception_msgs::msg::Shape & shape,
  const std::vector<autoware_perception_msgs::msg::PredictedPath> & predicted_paths)
{
  autoware_perception_msgs::msg::PredictedObject object;
  object.object_id = autoware_utils_uuid::generate_uuid();
  object.kinematics.initial_pose_with_covariance.pose = initial_pose;
  object.kinematics.initial_twist_with_covariance.twist = initial_twist;
  object.kinematics.predicted_paths = predicted_paths;
  object.shape = shape;
  object.classification.resize(1);
  object.classification.front().label =
    autoware_perception_msgs::msg::ObjectClassification::UNKNOWN;
  object.classification.front().probability = 1.0F;
  return object;
}

VehicleInfo create_vehicle_info()
{
  VehicleInfo vehicle_info;
  vehicle_info.max_longitudinal_offset_m = 4.0;
  vehicle_info.min_longitudinal_offset_m = -1.0;
  vehicle_info.vehicle_width_m = 2.0;
  return vehicle_info;
}

void expect_same_polygon(const Polygon2d & actual, const Polygon2d & expected)
{
  ASSERT_EQ(actual.outer().size(), expected.outer().size());
  for (size_t i = 0; i < actual.outer().size(); ++i) {
    EXPECT_DOUBLE_EQ(actual.outer().at(i).x(), expected.outer().at(i).x());
    EXPECT_DOUBLE_EQ(actual.outer().at(i).y(), expected.outer().at(i).y());
  }
}

size_t footprint_count(const FootprintTrajectory & footprints)
{
  return std::visit([](const auto & polygons) { return polygons.size(); }, footprints);
}

Polygon2d footprint_to_polygon2d(const FootprintTrajectory & footprints, const size_t index)
{
  return std::visit(
    [&](const auto & polygons) {
      Polygon2d polygon;
      const auto & points = polygons.at(index);
      polygon.outer().reserve(points.size() + 1U);
      for (const auto & point : points) {
        polygon.outer().push_back(point);
      }
      if (!polygon.outer().empty()) {
        polygon.outer().push_back(polygon.outer().front());
      }
      return polygon;
    },
    footprints);
}

TrajectoryData create_trajectory_data(const TimeTrajectory & times)
{
  TravelDistanceTrajectory distances;
  PoseTrajectory poses;
  distances.reserve(times.size());
  poses.reserve(times.size());
  for (size_t i = 0; i < times.size(); ++i) {
    distances.push_back(static_cast<double>(i));
    poses.push_back(create_pose(static_cast<double>(i), 0.0));
  }

  auto footprints =
    trajectory::footprint::compute_footprint_trajectory(poses, create_bounding_box_shape());
  return TrajectoryData{
    TrajectoryIdentification{"test"}, times, std::move(distances), std::move(poses),
    std::move(footprints)};
}

TrajectoryData create_trajectory_data(
  const std::string & classification, const TimeTrajectory & times, const PoseTrajectory & poses,
  const autoware_perception_msgs::msg::Shape & shape)
{
  TravelDistanceTrajectory distances;
  distances.reserve(times.size());
  for (size_t i = 0; i < times.size(); ++i) {
    distances.push_back(static_cast<double>(i));
  }

  auto footprints = trajectory::footprint::compute_footprint_trajectory(poses, shape);
  return TrajectoryData{
    TrajectoryIdentification{classification}, times, std::move(distances), poses,
    std::move(footprints)};
}

DracArtifact assess_stationary_collision(
  const DracParams & drac_params, const uint8_t turn_indicator_command,
  const bool is_road_following)
{
  CandidateTrajectory candidate_trajectory;
  candidate_trajectory.points = create_straight_trajectory_points({0.0, 0.0});
  for (size_t i = 0; i < candidate_trajectory.points.size(); ++i) {
    auto & point = candidate_trajectory.points.at(i);
    point.longitudinal_velocity_mps = 0.0;
    point.time_from_start = rclcpp::Duration::from_seconds(static_cast<double>(i));
  }

  autoware_perception_msgs::msg::PredictedPath predicted_path;
  predicted_path.time_step = rclcpp::Duration::from_seconds(kDefaultTimeResolution);
  predicted_path.path = {create_pose(0.0, 0.0), create_pose(0.0, 0.0)};
  const auto object = create_predicted_object(
    create_pose(0.0, 0.0), create_twist(0.0), create_bounding_box_shape(), {predicted_path});

  nav_msgs::msg::Odometry odometry;
  odometry.pose.pose = create_pose(0.0, 0.0);
  odometry.twist.twist = create_twist(0.0);

  autoware_perception_msgs::msg::PredictedObjects predicted_objects;
  predicted_objects.objects = {object};

  const rclcpp::Time frame_stamp(predicted_objects.header.stamp);
  const trajectory::EgoTrajectoryCache ego_trajectory_cache(
    candidate_trajectory, frame_stamp, rclcpp::Time(odometry.header.stamp), kDefaultTimeResolution,
    create_vehicle_info());
  trajectory::ObjectTrajectoryCache object_trajectory_cache;
  object_trajectory_cache.update(frame_stamp, kDefaultTimeResolution);

  autoware_vehicle_msgs::msg::TurnIndicatorsCommand turn_indicator;
  turn_indicator.command = turn_indicator_command;
  StopTrackers stop_trackers;
  const DracParamMap drac_param_map{{"unknown", drac_params}};
  const lanelet::LaneletMap lanelet_map;

  return collision_timing_assessment::assess(
    ego_trajectory_cache, object_trajectory_cache, turn_indicator, is_road_following, odometry,
    predicted_objects, lanelet_map, stop_trackers, drac_param_map, GlobalParams{});
}

}  // namespace

TEST(CollisionCheckParameterTest, StoresObjectEarlierJudgementBiasPerClass)
{
  validator::Params params;
  auto & bias = params.collision_check.drac.pet_margin.object_earlier_judgement_bias;
  bias.base = 0.1;
  bias.pedestrian = 0.5;
  bias.bicycle = 0.6;

  const auto param_map = create_param_map_per_object<DracParams>(params);

  EXPECT_DOUBLE_EQ(param_map.at("car").pet_margin.object_earlier_judgement_bias, 0.1);
  EXPECT_DOUBLE_EQ(param_map.at("pedestrian").pet_margin.object_earlier_judgement_bias, 0.5);
  EXPECT_DOUBLE_EQ(param_map.at("bicycle").pet_margin.object_earlier_judgement_bias, 0.6);
}

TEST(CollisionTimingAssessmentTest, ConstantCurvatureUsesObjectEarlierJudgementBias)
{
  DracParams params;
  params.pet_margin.object_earlier_judgement_bias = -0.1;
  params.constant_curvature.enable_assessment = true;
  params.constant_curvature.ego_earlier.enable_assessment = true;
  params.constant_curvature.object_earlier.enable_assessment = false;
  params.map_based.enable_assessment = false;

  EXPECT_THROW(
    assess_stationary_collision(
      params, autoware_vehicle_msgs::msg::TurnIndicatorsCommand::DISABLE, true),
    std::invalid_argument);

  params.pet_margin.object_earlier_judgement_bias = 0.0;
  const auto artifact =
    assess_stationary_collision(
      params, autoware_vehicle_msgs::msg::TurnIndicatorsCommand::DISABLE, true);
  EXPECT_TRUE(artifact.evaluations.empty());
}

TEST(CollisionTimingAssessmentTest, EgoPrioritizedMapBasedUsesObjectEarlierJudgementBias)
{
  DracParams params;
  params.pet_margin.object_earlier_judgement_bias = -0.1;
  params.constant_curvature.enable_assessment = false;
  params.map_based.enable_assessment = true;
  params.map_based.ego_prioritized_ego_earlier.enable_assessment = true;
  params.map_based.ego_prioritized_object_earlier.enable_assessment = false;

  EXPECT_THROW(
    assess_stationary_collision(
      params, autoware_vehicle_msgs::msg::TurnIndicatorsCommand::DISABLE, true),
    std::invalid_argument);

  params.pet_margin.object_earlier_judgement_bias = 0.0;
  const auto artifact =
    assess_stationary_collision(
      params, autoware_vehicle_msgs::msg::TurnIndicatorsCommand::DISABLE, true);
  EXPECT_TRUE(artifact.evaluations.empty());
}

TEST(CollisionTimingAssessmentTest, ObjectPrioritizedMapBasedUsesObjectEarlierJudgementBias)
{
  DracParams params;
  params.pet_margin.object_earlier_judgement_bias = -0.1;
  params.constant_curvature.enable_assessment = false;
  params.map_based.enable_assessment = true;
  params.map_based.object_prioritized_ego_earlier.enable_assessment = false;
  params.map_based.object_prioritized_object_earlier.enable_assessment = true;

  const auto ego_earlier_artifact = assess_stationary_collision(
    params, autoware_vehicle_msgs::msg::TurnIndicatorsCommand::ENABLE_LEFT, false);
  EXPECT_TRUE(ego_earlier_artifact.evaluations.empty());

  params.pet_margin.object_earlier_judgement_bias = 0.0;
  const auto object_earlier_artifact = assess_stationary_collision(
    params, autoware_vehicle_msgs::msg::TurnIndicatorsCommand::ENABLE_LEFT, false);
  ASSERT_EQ(object_earlier_artifact.evaluations.size(), 1U);
  EXPECT_EQ(
    object_earlier_artifact.evaluations.front().method,
    "map_based, object prioritized, object earlier");
  EXPECT_DOUBLE_EQ(
    object_earlier_artifact.evaluations.front().detail.first_collision_timing.pet, 0.0);
}

TEST(CollisionTimingAssessmentTest, NoRoadFollowingPrioritizesObject)
{
  // The object is not a pedestrian or a bicycle, and the blinker is off. Ego does not follow the
  // road, so the object gets the priority. Ego priority has no assessment and gives no evaluation.
  DracParams params;
  params.pet_margin.object_earlier_judgement_bias = 0.0;
  params.constant_curvature.enable_assessment = false;
  params.map_based.enable_assessment = true;
  params.map_based.ego_prioritized_object_earlier.enable_assessment = false;
  params.map_based.object_prioritized_object_earlier.enable_assessment = true;

  const auto artifact = assess_stationary_collision(
    params, autoware_vehicle_msgs::msg::TurnIndicatorsCommand::DISABLE, false);

  ASSERT_EQ(artifact.evaluations.size(), 1U);
  EXPECT_EQ(artifact.evaluations.front().method, "map_based, object prioritized, object earlier");
}

TEST(CollisionTimingAssessmentTest, RoadFollowingIgnoresBlinker)
{
  // The object is not a pedestrian or a bicycle, and the blinker is on. Ego follows the road, so
  // ego gets the priority. The ego prioritized assessment is not implemented and throws.
  DracParams params;
  params.pet_margin.object_earlier_judgement_bias = 0.0;
  params.constant_curvature.enable_assessment = false;
  params.map_based.enable_assessment = true;
  params.map_based.ego_prioritized_object_earlier.enable_assessment = true;
  params.map_based.object_prioritized_object_earlier.enable_assessment = true;

  EXPECT_THROW(
    assess_stationary_collision(
      params, autoware_vehicle_msgs::msg::TurnIndicatorsCommand::ENABLE_LEFT, true),
    std::invalid_argument);
}

TEST(CollisionTimingAssessmentTest, PrefersObjectEarlierForMultipleCollisionEvents)
{
  // The ego reaches the first crossing at t=1 and the second at t=5. The same object reaches them
  // at t=2 and t=4, respectively, so the two events have opposite arrival orders.
  TimeTrajectory times;
  PoseTrajectory ego_poses;
  PoseTrajectory object_poses;
  for (size_t tick = 0U; tick <= 60U; ++tick) {
    const double time = static_cast<double>(tick) * kDefaultTimeResolution;
    times.push_back(time);

    const double ego_x = time <= 1.0 ? time - 1.0 : 2.0 * (time - 1.0);
    ego_poses.push_back(create_pose(ego_x, 0.0));

    if (time <= 2.0) {
      object_poses.push_back(create_pose(0.0, time - 2.0, M_PI_2));
    } else if (time <= 3.0) {
      object_poses.push_back(create_pose(4.0 * (time - 2.0), 4.0 * (time - 2.0)));
    } else if (time <= 4.0) {
      object_poses.push_back(create_pose(4.0 + 4.0 * (time - 3.0), 4.0 - 4.0 * (time - 3.0)));
    } else {
      object_poses.push_back(create_pose(8.0, 4.0 - time, -M_PI_2));
    }
  }

  const auto small_shape = create_bounding_box_shape(0.02, 0.02);
  const auto ego_trajectory = create_trajectory_data("EGO", times, ego_poses, small_shape);
  const auto object_trajectory =
    create_trajectory_data("unknown", times, object_poses, small_shape);
  DracParams::PetMargin pet_find_range;
  pet_find_range.ego_earlier = 1.5;
  pet_find_range.object_earlier = 1.5;

  const auto collision = collision_timing_assessment::find_collision_timing(
    ego_trajectory, object_trajectory, pet_find_range, kDefaultTimeResolution);

  ASSERT_TRUE(collision.has_value());
  EXPECT_NEAR(collision->first_collision_timing.pet, -1.0, kDefaultTimeResolution);
  EXPECT_GT(collision->worst_pet_timing.pet, 0.0);
}

TEST(TrajectoryUtilitiesTest, ResolveCoveringIndexRangeHandlesAvailableTimeRange)
{
  const auto trajectory_data = create_trajectory_data({0.0, 1.0, 2.0});

  const auto contained = trajectory_data.resolve_covering_index_range({0.5, 1.5});
  ASSERT_TRUE(contained);
  EXPECT_EQ(contained->first, 0U);
  EXPECT_EQ(contained->second, 2U);

  const auto partially_before = trajectory_data.resolve_covering_index_range({-1.0, 0.5});
  ASSERT_TRUE(partially_before);
  EXPECT_EQ(partially_before->first, 0U);
  EXPECT_EQ(partially_before->second, 1U);

  const auto partially_after = trajectory_data.resolve_covering_index_range({1.5, 3.0});
  ASSERT_TRUE(partially_after);
  EXPECT_EQ(partially_after->first, 1U);
  EXPECT_EQ(partially_after->second, 2U);
}

TEST(TrajectoryUtilitiesTest, ResolveCoveringIndexRangeRejectsUnavailableTimeRange)
{
  const auto trajectory_data = create_trajectory_data({0.0, 1.0, 2.0});

  EXPECT_FALSE(trajectory_data.resolve_covering_index_range({-2.0, -1.0}));
  EXPECT_FALSE(trajectory_data.resolve_covering_index_range({3.0, 4.0}));
}

TEST(TrajectoryUtilitiesTest, ComputePoseTrajectoryInterpolatesAndClamps)
{
  const auto traj_points = create_straight_trajectory_points({0.0, 10.0, 20.0});
  const TravelDistanceTrajectory distances = {0.0, 5.0, 15.0, 25.0};

  const auto poses = trajectory::pose::compute_pose_trajectory(traj_points, distances);

  ASSERT_EQ(poses.size(), distances.size());
  EXPECT_DOUBLE_EQ(poses.at(0).position.x, 0.0);
  EXPECT_DOUBLE_EQ(poses.at(1).position.x, 5.0);
  EXPECT_DOUBLE_EQ(poses.at(2).position.x, 15.0);
  EXPECT_DOUBLE_EQ(poses.at(3).position.x, 20.0);
  EXPECT_DOUBLE_EQ(poses.at(3).position.y, 0.0);
}

TEST(TrajectoryUtilitiesTest, ComputePoseTrajectoryInterpolatesOrientationSpherically)
{
  TrajectoryPoint start_point;
  start_point.pose = create_pose(0.0, 0.0, 0.0);

  TrajectoryPoint end_point;
  end_point.pose = create_pose(10.0, 0.0, M_PI / 3.0);

  const TrajectoryPoints traj_points = {start_point, end_point};
  const TravelDistanceTrajectory distances = {5.0};

  const auto poses = trajectory::pose::compute_pose_trajectory(traj_points, distances);

  ASSERT_EQ(poses.size(), 1u);
  EXPECT_DOUBLE_EQ(poses.at(0).position.x, 5.0);
  EXPECT_DOUBLE_EQ(poses.at(0).position.y, 0.0);
  EXPECT_NEAR(tf2::getYaw(poses.at(0).orientation), M_PI / 6.0, 1e-6);
}

TEST(TrajectoryUtilitiesTest, ComputeFootprintTrajectoryForObjectShapeMatchesUtility)
{
  const PoseTrajectory poses = {create_pose(1.0, 2.0, 0.0)};
  const auto shape = create_bounding_box_shape(4.0, 2.0);

  const auto footprints = trajectory::footprint::compute_footprint_trajectory(poses, shape);

  EXPECT_TRUE(std::holds_alternative<QuadTrajectory>(footprints));
  ASSERT_EQ(footprint_count(footprints), 1u);
  expect_same_polygon(
    footprint_to_polygon2d(footprints, 0U),
    autoware_utils_geometry::to_polygon2d(poses.front(), shape));
}

TEST(TrajectoryUtilitiesTest, ComputeFootprintTrajectoryForCylinderUsesNgonTrajectory)
{
  const PoseTrajectory poses = {create_pose(1.0, 2.0, 0.0)};
  const auto shape = create_cylinder_shape(2.0);

  const auto footprints = trajectory::footprint::compute_footprint_trajectory(poses, shape);

  EXPECT_TRUE(std::holds_alternative<QuadTrajectory>(footprints));
  ASSERT_EQ(footprint_count(footprints), 1u);
  expect_same_polygon(
    footprint_to_polygon2d(footprints, 0U), geometry::to_polygon2d(poses.front(), shape, false));
}

// DRAC propagates the object footprint over the whole predicted path and therefore uses the
// primitive outline only. The extra perception footprint must not leak into it, so the four-vertex
// fast path and the resulting polygon both have to stay unchanged.
TEST(TrajectoryUtilitiesTest, ComputeFootprintTrajectoryIgnoresTheExtraPerceptionFootprint)
{
  const PoseTrajectory poses = {create_pose(1.0, 2.0, M_PI / 6.0)};

  auto shape = create_bounding_box_shape(4.0, 2.0);
  auto plain_shape = shape;
  const std::vector<std::pair<float, float>> extra_footprint = {{5.0F, 0.0F}, {0.0F, 4.0F}};
  for (const auto & [x, y] : extra_footprint) {
    geometry_msgs::msg::Point32 point;
    point.x = x;
    point.y = y;
    point.z = 0.0F;
    shape.footprint.points.push_back(point);
  }

  const auto footprints = trajectory::footprint::compute_footprint_trajectory(poses, shape);

  EXPECT_TRUE(std::holds_alternative<QuadTrajectory>(footprints));
  ASSERT_EQ(footprint_count(footprints), 1u);
  expect_same_polygon(
    footprint_to_polygon2d(footprints, 0U),
    autoware_utils_geometry::to_polygon2d(poses.front(), plain_shape));
}

TEST(TrajectoryUtilitiesTest, ComputeFootprintTrajectoryForVehicleMatchesUtility)
{
  const PoseTrajectory poses = {create_pose(1.0, 2.0, 0.0)};
  const auto vehicle_info = create_vehicle_info();
  const trajectory::footprint::EgoDimensions ego_dimensions{
    vehicle_info.max_longitudinal_offset_m, -vehicle_info.min_longitudinal_offset_m,
    vehicle_info.vehicle_width_m};

  const auto footprints =
    trajectory::footprint::compute_footprint_trajectory(poses, ego_dimensions);

  EXPECT_TRUE(std::holds_alternative<QuadTrajectory>(footprints));
  ASSERT_EQ(footprint_count(footprints), 1u);
  expect_same_polygon(
    footprint_to_polygon2d(footprints, 0U),
    autoware_utils_geometry::to_footprint(
      poses.front(), vehicle_info.max_longitudinal_offset_m,
      -vehicle_info.min_longitudinal_offset_m, vehicle_info.vehicle_width_m));
}

TEST(TrajectoryUtilitiesTest, ComputeFootprintTrajectoryForVehicleAppliesSpecifiedDimensions)
{
  const PoseTrajectory poses = {create_pose(1.0, 2.0, 0.0)};
  const auto vehicle_info = create_vehicle_info();
  const trajectory::footprint::EgoDimensions ego_dimensions{
    vehicle_info.max_longitudinal_offset_m + 0.7, -vehicle_info.min_longitudinal_offset_m + 0.5,
    vehicle_info.vehicle_width_m + 0.6};

  const auto footprints =
    trajectory::footprint::compute_footprint_trajectory(poses, ego_dimensions);

  EXPECT_TRUE(std::holds_alternative<QuadTrajectory>(footprints));
  ASSERT_EQ(footprint_count(footprints), 1u);
  expect_same_polygon(
    footprint_to_polygon2d(footprints, 0U),
    autoware_utils_geometry::to_footprint(
      poses.front(), vehicle_info.max_longitudinal_offset_m + 0.7,
      -vehicle_info.min_longitudinal_offset_m + 0.5, vehicle_info.vehicle_width_m + 0.6));
}

TEST(TrajectoryUtilitiesTest, EgoTrajectoryCacheAppliesVehicleInfoAndFootprintMargin)
{
  CandidateTrajectory candidate_trajectory;
  candidate_trajectory.points = create_straight_trajectory_points({0.0, 1.0});
  for (size_t i = 0; i < candidate_trajectory.points.size(); ++i) {
    auto & point = candidate_trajectory.points.at(i);
    point.longitudinal_velocity_mps = 1.0;
    point.time_from_start = rclcpp::Duration::from_seconds(static_cast<double>(i));
  }

  const auto vehicle_info = create_vehicle_info();
  const rclcpp::Time reference_time(candidate_trajectory.header.stamp);
  const trajectory::EgoTrajectoryCache cache(
    candidate_trajectory, reference_time, reference_time, kDefaultTimeResolution, vehicle_info);
  const EgoFootprintMargin margin{0.3, 0.7, 0.5};

  const auto & trajectory_data = cache.get_or_compute_trajectory_data({0.0, 0.0, margin});
  const auto & cached_trajectory_data = cache.get_or_compute_trajectory_data({0.0, 0.0, margin});

  EXPECT_EQ(&trajectory_data, &cached_trajectory_data);
  expect_same_polygon(
    footprint_to_polygon2d(trajectory_data.getFootprints(), 0U),
    autoware_utils_geometry::to_footprint(
      candidate_trajectory.points.front().pose,
      vehicle_info.max_longitudinal_offset_m + margin.front,
      -vehicle_info.min_longitudinal_offset_m + margin.rear,
      vehicle_info.vehicle_width_m + 2.0 * margin.lateral));
}

// The RSS path is the only caller that merges the extra perception footprint in, so this pins that
// the footprint really reaches compute_distance_to_collision(): an object whose bounding box stays
// clear of the ego corridor but whose footprint reaches into it has to be detected.
TEST(TrajectoryUtilitiesTest, ComputeDistanceToCollisionAccountsForTheExtraPerceptionFootprint)
{
  const TimeTrajectory times = {0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0};
  PoseTrajectory poses;
  poses.reserve(times.size());
  for (size_t i = 0; i < times.size(); ++i) {
    poses.push_back(create_pose(static_cast<double>(i), 0.0));
  }

  // The ego footprint spans 4.0 x 2.0 around each pose, so the corridor it sweeps is |y| <= 1.0.
  const auto ego_trajectory =
    create_trajectory_data("EGO", times, poses, create_bounding_box_shape(4.0, 2.0));

  // A 2.0 x 2.0 box centred at (5.0, 3.0) occupies y in [2.0, 4.0], clear of that corridor.
  auto shape = create_bounding_box_shape(2.0, 2.0);
  const auto object_pose = create_pose(5.0, 3.0);
  EXPECT_FALSE(
    rss_deceleration::compute_distance_to_collision(
      ego_trajectory, create_predicted_object(object_pose, create_twist(0.0), shape, {}))
      .has_value());

  // (0.0, -2.5) in the object frame is (5.0, 0.5) in the map frame, inside the corridor.
  geometry_msgs::msg::Point32 footprint_point;
  footprint_point.x = 0.0F;
  footprint_point.y = -2.5F;
  footprint_point.z = 0.0F;
  shape.footprint.points.push_back(footprint_point);

  const auto distance = rss_deceleration::compute_distance_to_collision(
    ego_trajectory, create_predicted_object(object_pose, create_twist(0.0), shape, {}));

  ASSERT_TRUE(distance.has_value());
  EXPECT_GT(distance.value(), 0.0);
  EXPECT_LT(distance.value(), times.back());
}

TEST(TrajectoryUtilitiesTest, ObjectIdentificationClassificationConstructorSetsDefaults)
{
  const auto identification = TrajectoryIdentification{"EGO"};

  EXPECT_EQ(identification.classification, "EGO");
  EXPECT_EQ(identification.stamp.sec, 0);
  EXPECT_EQ(identification.stamp.nanosec, 0u);
  EXPECT_TRUE(identification.trajectory_type.empty());
}

TEST(TrajectoryUtilitiesTest, ObjectIdentificationObjectConstructorBuildsIdsFromObject)
{
  auto object = create_predicted_object(
    create_pose(0.0, 0.0, 0.0), create_twist(1.0), create_bounding_box_shape(), {});
  object.classification.resize(2);
  object.classification.at(0).label = autoware_perception_msgs::msg::ObjectClassification::UNKNOWN;
  object.classification.at(0).probability = 0.1F;
  object.classification.at(1).label = autoware_perception_msgs::msg::ObjectClassification::CAR;
  object.classification.at(1).probability = 0.9F;

  builtin_interfaces::msg::Time stamp;
  stamp.sec = 12;
  stamp.nanosec = 34;

  const auto identification = TrajectoryIdentification{object, stamp, "map_based_predicted_path"};

  EXPECT_EQ(identification.classification, "car");
  EXPECT_EQ(identification.stamp.sec, stamp.sec);
  EXPECT_EQ(identification.stamp.nanosec, stamp.nanosec);
  EXPECT_EQ(
    identification.object_id_string(), autoware_utils_uuid::to_hex_string(object.object_id));
}

TEST(TrajectoryUtilitiesTest, ComputeLongitudinalVelocityUsesPathYawForPathLongerThanEpsilon)
{
  // The path length is intentionally between 1e-3 and 1e3 to catch threshold typos.
  const PoseTrajectory points = {create_pose(0.0, 0.0, M_PI_2), create_pose(1.0, 0.0, M_PI_2)};
  const auto object = create_predicted_object(
    create_pose(0.5, 0.0, 0.0), create_twist(2.0), create_bounding_box_shape(), {});

  const auto longitudinal_velocity =
    rss_deceleration::compute_longitudinal_velocity(points, object);

  EXPECT_NEAR(longitudinal_velocity, 2.0, 1e-6);
}

TEST(TrajectoryUtilitiesTest, ComputeLongitudinalVelocityFallsBackToFrontPoseYawForDegeneratePath)
{
  const PoseTrajectory points = {
    create_pose(1.0, 2.0, M_PI / 3.0), create_pose(1.0, 2.0, -M_PI / 2.0)};
  const auto object = create_predicted_object(
    create_pose(1.0, 2.0, M_PI / 6.0), create_twist(2.0), create_bounding_box_shape(), {});

  const auto longitudinal_velocity =
    rss_deceleration::compute_longitudinal_velocity(points, object);

  EXPECT_NEAR(longitudinal_velocity, 2.0 * std::cos(M_PI / 6.0), 1e-6);
}

TEST(TrajectoryUtilitiesTest, ComputeLongitudinalVelocityThrowsOnEmptyPoints)
{
  const PoseTrajectory points;
  const auto object = create_predicted_object(
    create_pose(0.0, 0.0, 0.0), create_twist(2.0), create_bounding_box_shape(), {});

  EXPECT_THROW(
    rss_deceleration::compute_longitudinal_velocity(points, object), std::invalid_argument);
}

TEST(TrajectoryUtilitiesTest, GenerateConstantCurvaturePathTrajectoryMatchesPredictor)
{
  const auto shape = create_bounding_box_shape(4.0, 2.0);
  const auto initial_pose = create_pose(1.0, 2.0, 0.0);
  const auto initial_twist = create_twist(1.0, 1.0);
  const auto object = create_predicted_object(initial_pose, initial_twist, shape, {});

  const auto trajectory_data = trajectory::generate_constant_curvature_trajectory(
    object, 0.0, 0.0, 0.25, builtin_interfaces::msg::Time{}, kDefaultTimeResolution);
  const auto [expected_times, expected_distances] =
    trajectory::time_distance::compute_motion_profile_1d(
      initial_twist, 0.0, 0.0, 0.0, 0.25, kDefaultTimeResolution);
  const auto expected_poses = trajectory::pose::constant_curvature_predictor::compute(
    initial_pose, initial_twist, expected_distances);

  ASSERT_EQ(trajectory_data.size(), expected_times.size());
  EXPECT_EQ(trajectory_data.getObjectIdentification().trajectory_type, "constant_curvature_path");
  for (size_t i = 0; i < expected_times.size(); ++i) {
    EXPECT_NEAR(trajectory_data.getTimes().at(i), expected_times.at(i), 1e-6);
    EXPECT_NEAR(trajectory_data.getPoses().at(i).position.x, expected_poses.at(i).position.x, 1e-6);
    EXPECT_NEAR(trajectory_data.getPoses().at(i).position.y, expected_poses.at(i).position.y, 1e-6);
    EXPECT_NEAR(
      tf2::getYaw(trajectory_data.getPoses().at(i).orientation),
      tf2::getYaw(expected_poses.at(i).orientation), 1e-6);
  }
}

}  // namespace autoware::trajectory_validator::plugin::safety
