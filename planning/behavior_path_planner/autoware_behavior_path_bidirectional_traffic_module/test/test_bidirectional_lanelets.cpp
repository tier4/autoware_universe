// Copyright 2025 TIER IV, Inc.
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

#include "./test_helper.hpp"

#include <gtest/gtest.h>

#include <functional>
#include <iterator>
#include <memory>
#include <string_view>
#include <unordered_set>
#include <vector>

namespace
{
using autoware::behavior_path_planner::ConnectedBidirectionalLanelets;

bool is_turn_lanelet(const lanelet::ConstLanelet & lanelet)
{
  std::string_view turn_direction = lanelet.attributeOr("turn_direction", "none");
  return turn_direction == "right" || turn_direction == "left";
}

// Reference implementation: compare all pairs of lanelets in the map (O(N^2)).
std::vector<ConnectedBidirectionalLanelets::SharedConstPtr> search_by_comparing_all_pairs(
  const lanelet::LaneletMap & map,
  const std::function<lanelet::ConstLanelets(const lanelet::ConstLanelet &)> & get_next_lanelets,
  const std::function<lanelet::ConstLanelets(const lanelet::ConstLanelet &)> & get_prev_lanelets)
{
  std::vector<ConnectedBidirectionalLanelets::SharedConstPtr> result;
  std::unordered_set<lanelet::ConstLanelet> searched_lanelets;
  for (auto itr_a = map.laneletLayer.begin(); itr_a != map.laneletLayer.end(); ++itr_a) {
    for (auto itr_b = std::next(itr_a); itr_b != map.laneletLayer.end(); ++itr_b) {
      const lanelet::ConstLanelet lanelet_a = *itr_a;
      const lanelet::ConstLanelet lanelet_b = *itr_b;
      const bool is_pair = !is_turn_lanelet(lanelet_a) && !is_turn_lanelet(lanelet_b) &&
                           lanelet_a.leftBound().id() == lanelet_b.rightBound().id() &&
                           lanelet_a.rightBound().id() == lanelet_b.leftBound().id();
      if (
        !is_pair || searched_lanelets.count(lanelet_a) > 0 ||
        searched_lanelets.count(lanelet_b) > 0) {
        continue;
      }
      auto [lanes_a, lanes_b] = ConnectedBidirectionalLanelets::make_bidirectional_lane_pair(
        {lanelet_a, lanelet_b}, get_next_lanelets, get_prev_lanelets);
      searched_lanelets.insert(lanes_a->get_lanelets().begin(), lanes_a->get_lanelets().end());
      searched_lanelets.insert(lanes_b->get_lanelets().begin(), lanes_b->get_lanelets().end());
      result.emplace_back(lanes_a);
      result.emplace_back(lanes_b);
    }
  }
  return result;
}

std::vector<lanelet::Id> to_ids(const lanelet::ConstLanelets & lanelets)
{
  std::vector<lanelet::Id> ids;
  for (const auto & lanelet : lanelets) {
    ids.emplace_back(lanelet.id());
  }
  return ids;
}
}  // namespace

TEST(TestBidirectionalLanelet, create)
{
  auto bidirectional_lanelets = load_bidirectional_lanelets_from_map(
    "autoware_behavior_path_bidirectional_traffic_module", "lanelet2_map.osm");
  EXPECT_EQ(bidirectional_lanelets.size(), 8);
}

TEST(TestBidirectionalLanelet, searchResultMatchesComparingAllPairs)
{
  const auto map_bin_msg = autoware::test_utils::make_map_bin_msg(
    autoware::test_utils::get_absolute_path_to_lanelet_map(
      "autoware_behavior_path_bidirectional_traffic_module", "lanelet2_map.osm"),
    0.5);
  auto route_handler = std::make_shared<autoware::route_handler::RouteHandler>(map_bin_msg);
  const lanelet::LaneletMap & map = *route_handler->getLaneletMapPtr();
  auto get_next_lanelets = [&](const lanelet::ConstLanelet & lanelet) {
    return route_handler->getNextLanelets(lanelet);
  };
  auto get_prev_lanelets = [&](const lanelet::ConstLanelet & lanelet) {
    return route_handler->getPreviousLanelets(lanelet);
  };

  const auto actual = ConnectedBidirectionalLanelets::search_bidirectional_lanes_on_map(
    map, get_next_lanelets, get_prev_lanelets);
  const auto expected = search_by_comparing_all_pairs(map, get_next_lanelets, get_prev_lanelets);

  ASSERT_FALSE(expected.empty());
  ASSERT_EQ(actual.size(), expected.size());
  for (size_t i = 0; i < expected.size(); ++i) {
    EXPECT_EQ(to_ids(actual[i]->get_lanelets()), to_ids(expected[i]->get_lanelets()));
    EXPECT_EQ(
      to_ids(actual[i]->get_lanelets_before_entering()),
      to_ids(expected[i]->get_lanelets_before_entering()));
    EXPECT_EQ(
      to_ids(actual[i]->get_lanelets_after_exiting()),
      to_ids(expected[i]->get_lanelets_after_exiting()));
    ASSERT_NE(actual[i]->get_opposite(), nullptr);
    EXPECT_EQ(
      to_ids(actual[i]->get_opposite()->get_lanelets()),
      to_ids(expected[i]->get_opposite()->get_lanelets()));
  }
}
