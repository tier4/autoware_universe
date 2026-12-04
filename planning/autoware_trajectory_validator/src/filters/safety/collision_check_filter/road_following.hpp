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

#ifndef FILTERS__SAFETY__COLLISION_CHECK_FILTER__ROAD_FOLLOWING_HPP_
#define FILTERS__SAFETY__COLLISION_CHECK_FILTER__ROAD_FOLLOWING_HPP_

#include "parameter.hpp"
#include "trajectory_utils.hpp"

#include <tl_expected/expected.hpp>

#include <autoware_planning_msgs/msg/lanelet_route.hpp>

#include <lanelet2_core/LaneletMap.h>
#include <lanelet2_core/primitives/Lanelet.h>
#include <lanelet2_core/primitives/Polygon.h>
#include <lanelet2_routing/Forward.h>

#include <cstddef>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace autoware::trajectory_validator::plugin::safety::road_following
{
using autoware_planning_msgs::msg::LaneletRoute;

/**
 * @brief One lanelet list with its combined shape.
 */
struct LaneChain
{
  lanelet::ConstLanelets lanelets;  // joined by next only, in driving order
  lanelet::ConstLanelet shape;      // combine_lanelets_shape(lanelets)
  lanelet::BasicPolygon2d polygon;  // left bounds in driving order, then right bounds back
};

/**
 * @brief Split the route lanelets into lists that "next" joins, in driving order.
 * @details A turn lanelet ends a list and is in no list. A branch point is the end of a lanelet
 * with two or more next lanelets. A branch is one route lanelet that starts at a branch point. At
 * a branch point, the list is copied for each branch. A lanelet with no previous list starts a
 * new list.
 * @return The lists, or the reason when a route lanelet id is not in the map.
 */
[[nodiscard]] tl::expected<std::vector<lanelet::ConstLanelets>, std::string> build_lanelet_lists(
  const LaneletRoute & route, const lanelet::LaneletMap & lanelet_map,
  const lanelet::routing::RoutingGraphConstPtr & routing_graph);

/**
 * @brief Combine one lanelet list into one chain with its combined shape.
 * @return The chain, or the reason when the list is empty.
 */
[[nodiscard]] tl::expected<LaneChain, std::string> build_lane_chain(
  const lanelet::ConstLanelets & lanelets);

/**
 * @brief Find the end of the window that the road following tests check.
 * @details The arc length and the time of each sample count from the first sample. The window
 * ends at the first sample with an arc length over `window_distance` and a time over
 * `window_time`. That sample is not in the window.
 * @return The index of that sample, or `trajectory.size()` when no sample is over both limits.
 */
[[nodiscard]] size_t find_window_end(
  const TrajectoryData & trajectory, const RoadFollowingParams & params);

/**
 * @brief Test if the window samples follow one chain.
 * @details The window is the samples `[0, window_end)` of `trajectory`. Each window sample must
 * pass three tests. Its footprint is within the polygon of the chain shape. Its lateral distance
 * from the chain centerline is `max_lateral_deviation` or less. Its heading differs from the
 * centerline angle by `max_heading_deviation` or less.
 * @return True when every window sample passes the three tests. An empty window gives true.
 */
[[nodiscard]] bool follows_chain(
  const LaneChain & chain, const TrajectoryData & trajectory, size_t window_end,
  const RoadFollowingParams & params);

/**
 * @brief The road following test of one route. It builds the lane chains once for one route and
 * one map.
 */
class RoadFollowingChecker
{
public:
  /**
   * @brief Build the chains once for one route and one map.
   * @return The checker, or the reason when an input is null, a step of the chain build fails, or
   * the route gives no chain.
   */
  [[nodiscard]] static tl::expected<RoadFollowingChecker, std::string> create(
    const LaneletRoute::ConstSharedPtr & route,
    const std::shared_ptr<const lanelet::LaneletMap> & lanelet_map,
    const lanelet::routing::RoutingGraphConstPtr & routing_graph);

  /**
   * @brief Test if the candidate trajectory follows the road.
   * @details The window samples of `trajectory` must follow at least one chain.
   * @return True when one chain passes follows_chain.
   */
  [[nodiscard]] bool is_road_following(
    const TrajectoryData & trajectory, const RoadFollowingParams & params) const;

  [[nodiscard]] const std::vector<LaneChain> & chains() const;  // for tests and debug markers

private:
  explicit RoadFollowingChecker(std::vector<LaneChain> chains);

  std::vector<LaneChain> chains_;
};

/**
 * @brief The checker of one route and one map, or the reason that its build failed.
 * @details The cache keeps the route and the map, so both stay alive, and a new object cannot get
 * the address of a kept one. A failed build stays in the cache until the route or the map changes.
 */
struct CheckerCache
{
  LaneletRoute::ConstSharedPtr route;
  std::shared_ptr<const lanelet::LaneletMap> lanelet_map;
  tl::expected<RoadFollowingChecker, std::string> checker;
};

/**
 * @brief Test if the cache holds the checker of this route and this map.
 * @details No cache means that the checker is not built yet. It is not a failure.
 * @return True when the cache exists and holds the same route pointer and the same map pointer.
 */
[[nodiscard]] bool is_cache_valid(
  const std::optional<CheckerCache> & cache, const LaneletRoute::ConstSharedPtr & route,
  const std::shared_ptr<const lanelet::LaneletMap> & lanelet_map);

/**
 * @brief Build the checker with RoadFollowingChecker::create, and keep the result with its inputs.
 * @return The cache. Its checker holds the reason when create fails.
 */
[[nodiscard]] CheckerCache build_cache(
  const LaneletRoute::ConstSharedPtr & route,
  const std::shared_ptr<const lanelet::LaneletMap> & lanelet_map,
  const lanelet::routing::RoutingGraphConstPtr & routing_graph);
}  // namespace autoware::trajectory_validator::plugin::safety::road_following

#endif  // FILTERS__SAFETY__COLLISION_CHECK_FILTER__ROAD_FOLLOWING_HPP_
