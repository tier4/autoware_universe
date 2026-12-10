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

#include "autoware/qcnet/preprocess.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <string>
#include <vector>

namespace autoware::qcnet
{
namespace
{
ModelSpec spec()
{
  return ModelSpec{};
}

/// A history at a fixed position; `current_only` leaves only the last step observed.
SampledHistory agent(
  const std::string & id, const AgentType type, const double x, const double y, const double yaw,
  const bool current_only = false)
{
  SampledHistory h;
  h.id = id;
  h.type = type;
  h.z = 1.0;
  h.samples.assign(50, AgentSample{true, x, y, yaw, 0.0, 0.0});
  h.valid.assign(50, 1);
  h.valid[0] = 0;
  if (current_only) {
    for (size_t k = 0; k < 49; ++k) {
      h.samples[k] = AgentSample{};
    }
    h.valid.assign(50, 0);
  }
  return h;
}

Polygon lane(const double x0, const double x1, const double y, const PointType mark)
{
  Polygon p;
  p.id = std::to_string(static_cast<int>(x0));
  p.type = PolygonType::VEHICLE;
  p.is_intersection = IntersectionFlag::FALSE_;
  p.left = {{x0, y + 1.0}, {x1, y + 1.0}};
  p.right = {{x0, y - 1.0}, {x1, y - 1.0}};
  p.center = {{x0, y}, {x1, y}};
  p.left_mark = mark;
  p.right_mark = PointType::NONE;
  p.bbox_min = {x0, y - 1.0};
  p.bbox_max = {x1, y + 1.0};
  return p;
}

std::vector<Polygon> polygons()
{
  auto p0 = lane(0.0, 10.0, 0.0, PointType::DASHED_WHITE);
  auto p1 = lane(10.0, 20.0, 0.0, PointType::SOLID_WHITE);
  auto p2 = lane(500.0, 510.0, 0.0, PointType::NONE);
  p0.successors = {1};
  p1.predecessors = {0};
  p1.successors = {2};  // outside the crop: dropped
  p2.predecessors = {1};
  p0.left_neighbor = 2;  // outside the crop: dropped
  return {p0, p1, p2};
}
}  // namespace

TEST(Preprocess, AgentsTargetsAndOrigin)
{
  const Preprocessor pre(spec(), PreprocessParams{128, 64});
  const std::vector<SampledHistory> agents = {
    agent("ego", AgentType::VEHICLE, 100.0, 200.0, 0.0),
    agent("a", AgentType::PEDESTRIAN, 103.0, 200.0, 1.0),
    agent("new", AgentType::CYCLIST, 105.0, 200.0, 0.0, true),
    agent("hazard", AgentType::UNKNOWN, 95.0, 200.0, 0.0),
  };
  auto agents_with_hazard = agents;
  agents_with_hazard[3].predictable = false;
  const auto result = pre.process(agents_with_hazard, 0, polygons(), {0, 1});
  const auto & in = result.input;
  EXPECT_DOUBLE_EQ(result.origin.x(), 100.0);
  EXPECT_DOUBLE_EQ(result.origin.y(), 200.0);
  EXPECT_EQ(in.num_agents, 4);  // the unpredictable object is still context
  ASSERT_EQ(in.num_targets, 2);
  EXPECT_EQ(in.target_index[0], 1);  // the ego is not a target; the new agent is
  EXPECT_EQ(in.target_index[1], 2);
  ASSERT_EQ(result.agents.size(), 4U);
  EXPECT_FALSE(result.agents[0].is_target);
  EXPECT_TRUE(result.agents[1].is_target);
  EXPECT_TRUE(result.agents[2].is_target);
  EXPECT_FALSE(result.agents[3].is_target);
  EXPECT_EQ(in.agent_type[3], 9);
  EXPECT_EQ(result.agents[1].id, "a");
  EXPECT_DOUBLE_EQ(result.agents[1].x, 103.0);
  EXPECT_DOUBLE_EQ(result.agents[1].yaw, 1.0);
  EXPECT_DOUBLE_EQ(result.agents[1].z, 1.0);

  ASSERT_EQ(in.agent_position.size(), 4U * 50U * 2U);
  EXPECT_FLOAT_EQ(in.agent_position[(1 * 50 + 49) * 2], 3.0F);
  EXPECT_FLOAT_EQ(in.agent_position[(1 * 50 + 49) * 2 + 1], 0.0F);
  EXPECT_FLOAT_EQ(in.agent_heading[1 * 50 + 49], 1.0F);
  EXPECT_EQ(in.agent_valid[1 * 50 + 49], 1);
  EXPECT_EQ(in.agent_valid[1 * 50 + 0], 0);
  EXPECT_EQ(in.agent_valid[2 * 50 + 49], 0);
  // Unobserved steps of the new agent are zero padding, not the origin shifted to (-100, -200).
  EXPECT_FLOAT_EQ(in.agent_position[(2 * 50 + 0) * 2], 0.0F);
  EXPECT_FLOAT_EQ(in.agent_position[(2 * 50 + 0) * 2 + 1], 0.0F);
  EXPECT_FLOAT_EQ(in.agent_position[(2 * 50 + 49) * 2], 5.0F);
  EXPECT_EQ(in.agent_type[1], 1);
  EXPECT_EQ(in.agent_type[2], 3);
  EXPECT_EQ(result.num_dropped_agents, 0U);
}

TEST(Preprocess, MapTensors)
{
  const Preprocessor pre(spec(), PreprocessParams{128, 64});
  const std::vector<SampledHistory> agents = {agent("ego", AgentType::VEHICLE, 100.0, 200.0, 0.0)};
  const auto result = pre.process(agents, 0, polygons(), {0, 1});
  const auto & in = result.input;
  EXPECT_EQ(in.num_targets, 0);
  ASSERT_EQ(in.num_polygons, 2);
  ASSERT_EQ(in.num_points, 3);  // one vector per bound and centerline
  EXPECT_FLOAT_EQ(in.polygon_position[0], -100.0F);
  EXPECT_FLOAT_EQ(in.polygon_position[1], -200.0F);
  EXPECT_FLOAT_EQ(in.polygon_position[2], -90.0F);
  EXPECT_FLOAT_EQ(in.polygon_orientation[0], 0.0F);
  EXPECT_EQ(in.polygon_type[0], 0);
  EXPECT_EQ(in.polygon_is_intersection[0], 1);
  // Edges [dst, src]: 0 -> 1 is a successor of 0, 1 <- 0 a predecessor of 1; links to 2 dropped.
  ASSERT_EQ(in.polygon_edge_type.size(), 4U);
  EXPECT_EQ(in.polygon_edge_type[0 * 2 + 1], 2);
  EXPECT_EQ(in.polygon_edge_type[1 * 2 + 0], 1);
  EXPECT_EQ(in.polygon_edge_type[0 * 2 + 0], 0);
  EXPECT_EQ(in.polygon_edge_type[1 * 2 + 1], 0);
  // Points of polygon 0: left, right, center.
  EXPECT_FLOAT_EQ(in.point_position[0], -100.0F);
  EXPECT_FLOAT_EQ(in.point_position[1], -199.0F);
  EXPECT_FLOAT_EQ(in.point_orientation[0], 0.0F);
  EXPECT_FLOAT_EQ(in.point_magnitude[0], 10.0F);
  EXPECT_EQ(in.point_type[0], static_cast<int32_t>(PointType::DASHED_WHITE));
  EXPECT_EQ(in.point_side[0], 0);
  EXPECT_FLOAT_EQ(in.point_position[1 * 2 + 1], -201.0F);
  EXPECT_EQ(in.point_type[1], static_cast<int32_t>(PointType::NONE));
  EXPECT_EQ(in.point_side[1], 1);
  EXPECT_EQ(in.point_type[2], 16);
  EXPECT_EQ(in.point_side[2], 2);
  for (size_t i = 0; i < 6; ++i) {
    EXPECT_EQ(in.point_valid[i], 1) << i;
  }
  EXPECT_EQ(result.num_truncated_polygons, 0U);
}

TEST(Preprocess, CapsAgentsAndPoints)
{
  const Preprocessor pre(spec(), PreprocessParams{2, 2});
  const std::vector<SampledHistory> agents = {
    agent("far", AgentType::VEHICLE, 150.0, 200.0, 0.0),
    agent("ego", AgentType::VEHICLE, 100.0, 200.0, 0.0),
    agent("near", AgentType::VEHICLE, 103.0, 200.0, 0.0),
  };
  const auto result = pre.process(agents, 1, polygons(), {0, 1});
  const auto & in = result.input;
  EXPECT_EQ(in.num_agents, 2);
  EXPECT_EQ(result.num_dropped_agents, 1U);
  ASSERT_EQ(result.agents.size(), 2U);
  EXPECT_EQ(result.agents[0].id, "ego");
  EXPECT_EQ(result.agents[1].id, "near");
  ASSERT_EQ(in.num_targets, 1);
  EXPECT_EQ(in.target_index[0], 1);
  EXPECT_EQ(in.num_points, 2);
  EXPECT_EQ(result.num_truncated_polygons, 2U);
  EXPECT_EQ(in.point_valid.size(), 4U);
  EXPECT_EQ(in.point_side[1], 1);  // the centerline vector was cut
}
}  // namespace autoware::qcnet
