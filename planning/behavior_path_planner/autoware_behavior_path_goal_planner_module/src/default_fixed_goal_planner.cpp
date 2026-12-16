// Copyright 2023 TIER IV, Inc.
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

#include "autoware/behavior_path_goal_planner_module/default_fixed_goal_planner.hpp"

#include "autoware/behavior_path_planner_common/utils/utils.hpp"

#include <autoware/motion_utils/trajectory/trajectory.hpp>
#include <autoware_lanelet2_extension/utility/query.hpp>
#include <autoware_lanelet2_extension/utility/utilities.hpp>

#include <geometry_msgs/msg/quaternion.hpp>

#include <algorithm>
#include <cmath>
#include <memory>
#include <vector>

namespace autoware::behavior_path_planner
{
using Point2d = autoware_utils::Point2d;
using autoware_internal_planning_msgs::msg::PathPointWithLaneId;
using autoware_internal_planning_msgs::msg::PathWithLaneId;

namespace
{
// 0 -> 1 with zero slope at both ends, so the lateral offset leaves and joins
// the road centerline tangentially.
double smoothstep01(const double x)
{
  const double t = std::clamp(x, 0.0, 1.0);
  return t * t * (3.0 - 2.0 * t);
}

geometry_msgs::msg::Quaternion yawToQuaternion(const double yaw)
{
  geometry_msgs::msg::Quaternion q;
  q.x = 0.0;
  q.y = 0.0;
  q.z = std::sin(yaw / 2.0);
  q.w = std::cos(yaw / 2.0);
  return q;
}
}  // namespace

// set_goal() only joins a pose within 3 m of the centerline. The shoulder slots
// sit about 3.6 m off it. Spread that lateral offset over the last part of the
// approach, so the ego passes an earlier occupied slot on the lane centerline.
PathWithLaneId connectPublishedGoal(
  const PathWithLaneId & path, const Pose & goal, const int64_t goal_lane_id)
{
  constexpr double max_connection_distance = 15.0;  // [m] goal must be this close to the path
  // Keep the ramp shorter than the gap between slots (about 13 m). A longer ramp
  // reaches the previous slot, so a parked car there is treated as blocking the
  // crosswalk and the ego stops. Staying on the lane center passes that car.
  constexpr double transition_length = 12.0;        // [m] length of the lateral ramp
  const auto & pts = path.points;
  const size_t n = pts.size();
  if (n < 2) {
    return path;
  }

  std::vector<double> arc(n, 0.0);
  for (size_t i = 1; i < n; ++i) {
    arc[i] = arc[i - 1] + autoware_utils::calc_distance2d(pts[i - 1].point.pose, pts[i].point.pose);
  }

  // project the goal onto the path segment nearest to it
  const size_t seg = autoware::motion_utils::findNearestSegmentIndex(pts, goal.position);
  if (seg + 1 >= n) {
    return path;
  }
  const auto & a = pts[seg].point.pose.position;
  const auto & b = pts[seg + 1].point.pose.position;
  const double dx = b.x - a.x;
  const double dy = b.y - a.y;
  const double len2 = dx * dx + dy * dy;
  if (len2 < 1e-9) {
    return path;
  }
  const double t = std::clamp(
    ((goal.position.x - a.x) * dx + (goal.position.y - a.y) * dy) / len2, 0.0, 1.0);
  const double proj_x = a.x + t * dx;
  const double proj_y = a.y + t * dy;
  const double proj_z = a.z + t * (b.z - a.z);
  if (std::hypot(goal.position.x - proj_x, goal.position.y - proj_y) > max_connection_distance) {
    return path;
  }
  const double s_goal = arc[seg] + t * (arc[seg + 1] - arc[seg]);

  // signed lateral offset of the goal from the path (positive = left)
  const double norm = std::sqrt(len2);
  const double d_goal =
    (goal.position.x - proj_x) * (-dy / norm) + (goal.position.y - proj_y) * (dx / norm);

  const double s0 = std::max(0.0, s_goal - transition_length);
  const double length = s_goal - s0;
  if (length < 1e-3) {
    return path;
  }

  // points up to the goal projection, each shifted by its share of the ramp
  PathWithLaneId connected;
  connected.header = path.header;
  connected.left_bound = path.left_bound;
  connected.right_bound = path.right_bound;
  connected.points.reserve(seg + 2);
  for (size_t i = 0; i <= seg; ++i) {
    PathPointWithLaneId p = pts[i];
    const double w = smoothstep01((arc[i] - s0) / length);
    const size_t prev = i > 0 ? i - 1 : 0;
    const size_t next = std::min(i + 1, n - 1);
    const double tx = pts[next].point.pose.position.x - pts[prev].point.pose.position.x;
    const double ty = pts[next].point.pose.position.y - pts[prev].point.pose.position.y;
    const double tn = std::max(std::hypot(tx, ty), 1e-9);
    p.point.pose.position.x += w * d_goal * (-ty / tn);
    p.point.pose.position.y += w * d_goal * (tx / tn);
    p.point.pose.position.z += w * (goal.position.z - proj_z);
    connected.points.push_back(p);
  }

  // the goal itself, keeping the lane ids of the path point before it
  PathPointWithLaneId goal_point = connected.points.back();
  if (autoware_utils::calc_distance2d(goal_point.point.pose, goal) < 0.05) {
    connected.points.pop_back();
  }
  goal_point.point.pose = goal;
  goal_point.point.longitudinal_velocity_mps = 0.0f;
  if (goal_lane_id > 0) {
    const bool found = std::find(
                         goal_point.lane_ids.begin(), goal_point.lane_ids.end(), goal_lane_id) !=
                       goal_point.lane_ids.end();
    if (!found) {
      goal_point.lane_ids.push_back(goal_lane_id);
    }
  }
  connected.points.push_back(goal_point);

  // heading follows the shifted geometry inside the ramp; the path end uses the goal yaw
  const size_t m = connected.points.size();
  for (size_t i = 0; i + 1 < m; ++i) {
    if (arc[std::min(i, seg)] <= s0) {
      continue;
    }
    const size_t prev = i > 0 ? i - 1 : 0;
    const size_t next = std::min(i + 1, m - 1);
    const double tx = connected.points[next].point.pose.position.x -
                      connected.points[prev].point.pose.position.x;
    const double ty = connected.points[next].point.pose.position.y -
                      connected.points[prev].point.pose.position.y;
    connected.points[i].point.pose.orientation = yawToQuaternion(std::atan2(ty, tx));
  }
  connected.points.back().point.pose.orientation = goal.orientation;
  return connected;
}
BehaviorModuleOutput DefaultFixedGoalPlanner::plan(
  const std::shared_ptr<const PlannerData> & planner_data) const
{
  BehaviorModuleOutput output =
    // use planner previous module reference path
    getPreviousModuleOutput();
  const PathWithLaneId smoothed_path = modifyPathForSmoothGoalConnection(output.path, planner_data);
  output.path = smoothed_path;
  output.reference_path = getPreviousModuleOutput().reference_path;
  return output;
}

lanelet::ConstLanelets DefaultFixedGoalPlanner::extractLaneletsFromPath(
  const PathWithLaneId & refined_path,
  const std::shared_ptr<const PlannerData> & planner_data) const
{
  const auto & rh = planner_data->route_handler;
  lanelet::ConstLanelets refined_path_lanelets;
  for (size_t i = 0; i < refined_path.points.size(); ++i) {
    const auto & path_point = refined_path.points.at(i);
    int64_t lane_id = path_point.lane_ids.at(0);
    lanelet::ConstLanelet lanelet = rh->getLaneletsFromId(lane_id);
    bool is_unique =
      std::find(refined_path_lanelets.begin(), refined_path_lanelets.end(), lanelet) ==
      refined_path_lanelets.end();
    if (is_unique) {
      refined_path_lanelets.push_back(lanelet);
    }
  }
  return refined_path_lanelets;
}

bool DefaultFixedGoalPlanner::isPathValid(
  const PathWithLaneId & refined_path,
  const std::shared_ptr<const PlannerData> & planner_data) const
{
  const auto lanelets = extractLaneletsFromPath(refined_path, planner_data);
  // std::any_of detects whether any point lies outside lanelets
  bool has_points_outside_lanelet = std::any_of(
    refined_path.points.begin(), refined_path.points.end(),
    [&lanelets](const auto & refined_path_point) {
      return !utils::isInLanelets(refined_path_point.point.pose, lanelets);
    });
  return !has_points_outside_lanelet;
}

PathWithLaneId DefaultFixedGoalPlanner::modifyPathForSmoothGoalConnection(
  const PathWithLaneId & path, const std::shared_ptr<const PlannerData> & planner_data) const
{
  const auto goal = planner_data->route_handler->getGoalPose();
  const auto goal_lane_id = planner_data->route_handler->getGoalLaneId();

  // goal_selector fixes the pose. Do not pull it back onto the road centerline.
  if (!planner_data->route_handler->isAllowedGoalModification()) {
    return connectPublishedGoal(path, goal, goal_lane_id);
  }

  Pose refined_goal{};
  {
    lanelet::ConstLanelet goal_lanelet;
    if (planner_data->route_handler->getGoalLanelet(&goal_lanelet)) {
      refined_goal = utils::refineGoal(goal, goal_lanelet);
    } else {
      refined_goal = goal;
    }
  }
  double goal_search_radius{planner_data->parameters.refine_goal_search_radius_range};
  const double output_path_interval{planner_data->parameters.output_path_interval};
  // TODO(shen): define in the parameter
  constexpr double range_reduce_by{1.0};  // set a reasonable value, 10% - 20% of the
                                          // refine_goal_search_radius_range is recommended
  bool is_valid_path{false};
  autoware_internal_planning_msgs::msg::PathWithLaneId refined_path;
  while (goal_search_radius >= 0 && !is_valid_path) {
    refined_path = utils::refinePathForGoal(
      goal_search_radius, M_PI * 0.5, output_path_interval, path, refined_goal, goal_lane_id);
    if (isPathValid(refined_path, planner_data)) {
      is_valid_path = true;
    }
    goal_search_radius -= range_reduce_by;
  }
  return refined_path;
}

}  // namespace autoware::behavior_path_planner
