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

#include <algorithm>
#include <cmath>
#include <numeric>
#include <unordered_map>
#include <utility>
#include <vector>

namespace autoware::qcnet
{
Preprocessor::Preprocessor(const ModelSpec & spec, const PreprocessParams & params)
: spec_(spec), params_(params)
{
}

PreprocessResult Preprocessor::process(
  const std::vector<SampledHistory> & agents, const size_t ego_index,
  const std::vector<Polygon> & polygons, const std::vector<size_t> & polygon_indices) const
{
  PreprocessResult result;
  const auto & ego_now = agents.at(ego_index).current();
  const Eigen::Vector2d origin(ego_now.x, ego_now.y);
  fill_agents(agents, ego_index, origin, result);
  fill_map(polygons, polygon_indices, origin, result);
  return result;
}

void Preprocessor::fill_agents(
  const std::vector<SampledHistory> & agents, const size_t ego_index,
  const Eigen::Vector2d & origin, PreprocessResult & result) const
{
  const auto num_steps = static_cast<size_t>(spec_.num_historical_steps);
  result.origin = origin;
  result.agents.clear();
  result.num_dropped_agents = 0;

  // Agents: keep the ego and the ones nearest to it (to the origin without an ego), in their
  // original order.
  const Eigen::Vector2d center =
    ego_index < agents.size()
      ? Eigen::Vector2d(agents[ego_index].current().x, agents[ego_index].current().y)
      : origin;
  std::vector<size_t> rows(agents.size());
  std::iota(rows.begin(), rows.end(), 0);
  if (rows.size() > params_.max_num_agents) {
    const auto distance = [&](const size_t i) {
      const auto & s = agents[i].current();
      return i == ego_index ? -1.0 : std::hypot(s.x - center.x(), s.y - center.y());
    };
    std::stable_sort(rows.begin(), rows.end(), [&](const size_t a, const size_t b) {
      return distance(a) < distance(b);
    });
    result.num_dropped_agents = rows.size() - params_.max_num_agents;
    rows.resize(params_.max_num_agents);
    std::sort(rows.begin(), rows.end());
  }

  auto & in = result.input;
  const auto num_agents = rows.size();
  in.num_agents = static_cast<int32_t>(num_agents);
  in.agent_position.assign(num_agents * num_steps * 2, 0.0F);
  in.agent_heading.assign(num_agents * num_steps, 0.0F);
  in.agent_velocity.assign(num_agents * num_steps * 2, 0.0F);
  in.agent_valid.assign(num_agents * num_steps, 0);
  in.agent_type.assign(num_agents, 0);
  in.target_index.clear();
  const double ox = result.origin.x();
  const double oy = result.origin.y();
  for (size_t n = 0; n < num_agents; ++n) {
    const auto & agent = agents[rows[n]];
    const bool is_ego = rows[n] == ego_index;
    for (size_t t = 0; t < num_steps; ++t) {
      in.agent_valid[n * num_steps + t] = agent.valid[t];
      const auto & s = agent.samples[t];
      if (!s.observed) {
        // Padding stays zero in the ego-centered frame: the sample's map-frame (0, 0) shifted by
        // the origin would be a large spurious coordinate.
        continue;
      }
      in.agent_position[(n * num_steps + t) * 2] = static_cast<float>(s.x - ox);
      in.agent_position[(n * num_steps + t) * 2 + 1] = static_cast<float>(s.y - oy);
      in.agent_heading[n * num_steps + t] = static_cast<float>(s.yaw);
      in.agent_velocity[(n * num_steps + t) * 2] = static_cast<float>(s.vx);
      in.agent_velocity[(n * num_steps + t) * 2 + 1] = static_cast<float>(s.vy);
    }
    in.agent_type[n] = static_cast<int32_t>(agent.type);
    AgentMeta meta;
    meta.id = agent.id;
    meta.is_target = !is_ego && agent.predictable && agent.current().observed;
    meta.x = agent.current().x;
    meta.y = agent.current().y;
    meta.yaw = agent.current().yaw;
    meta.z = agent.z;
    if (meta.is_target) {
      in.target_index.push_back(static_cast<int32_t>(n));
    }
    result.agents.push_back(std::move(meta));
  }
  in.num_targets = static_cast<int32_t>(in.target_index.size());
}

void Preprocessor::fill_map(
  const std::vector<Polygon> & polygons, const std::vector<size_t> & polygon_indices,
  const Eigen::Vector2d & origin, PreprocessResult & result) const
{
  auto & in = result.input;
  result.num_truncated_polygons = 0;

  // Map polygons.
  const auto num_polygons = polygon_indices.size();
  size_t num_points = 0;
  for (const auto i : polygon_indices) {
    num_points = std::max(num_points, polygons[i].num_points());
  }
  if (num_points > params_.max_num_points) {
    for (const auto i : polygon_indices) {
      result.num_truncated_polygons += polygons[i].num_points() > params_.max_num_points ? 1 : 0;
    }
    num_points = params_.max_num_points;
  }
  in.num_polygons = static_cast<int32_t>(num_polygons);
  in.num_points = static_cast<int32_t>(num_points);
  in.polygon_position.assign(num_polygons * 2, 0.0F);
  in.polygon_orientation.assign(num_polygons, 0.0F);
  in.polygon_type.assign(num_polygons, 0);
  in.polygon_is_intersection.assign(num_polygons, 0);
  in.polygon_edge_type.assign(num_polygons * num_polygons, 0);
  in.point_position.assign(num_polygons * num_points * 2, 0.0F);
  in.point_orientation.assign(num_polygons * num_points, 0.0F);
  in.point_magnitude.assign(num_polygons * num_points, 0.0F);
  in.point_type.assign(num_polygons * num_points, 0);
  in.point_side.assign(num_polygons * num_points, 0);
  in.point_valid.assign(num_polygons * num_points, 0);

  std::unordered_map<size_t, size_t> row_of;  // original polygon index -> row
  for (size_t m = 0; m < num_polygons; ++m) {
    row_of.emplace(polygon_indices[m], m);
  }
  for (size_t m = 0; m < num_polygons; ++m) {
    const auto & polygon = polygons[polygon_indices[m]];
    const Eigen::Vector2d position = polygon.position() - origin;
    in.polygon_position[m * 2] = static_cast<float>(position.x());
    in.polygon_position[m * 2 + 1] = static_cast<float>(position.y());
    in.polygon_orientation[m] = static_cast<float>(polygon.orientation());
    in.polygon_type[m] = static_cast<int32_t>(polygon.type);
    in.polygon_is_intersection[m] = static_cast<int32_t>(polygon.is_intersection);

    // Edges [dst = m, src]: later kinds overwrite earlier ones, as in the training code.
    const auto set_edge = [&](const size_t src, const EdgeType type) {
      if (const auto it = row_of.find(src); it != row_of.end()) {
        in.polygon_edge_type[m * num_polygons + it->second] = static_cast<int32_t>(type);
      }
    };
    for (const auto p : polygon.predecessors) {
      set_edge(p, EdgeType::PRED);
    }
    for (const auto s : polygon.successors) {
      set_edge(s, EdgeType::SUCC);
    }
    if (polygon.left_neighbor) {
      set_edge(*polygon.left_neighbor, EdgeType::LEFT);
    }
    if (polygon.right_neighbor) {
      set_edge(*polygon.right_neighbor, EdgeType::RIGHT);
    }

    // Points: the segment vectors of the left bound, the right bound, then the centerline.
    size_t p = 0;
    const auto add_polyline = [&](
                                const std::vector<Eigen::Vector2d> & polyline, const PointType type,
                                const PointSide side) {
      for (size_t i = 0; i + 1 < polyline.size() && p < num_points; ++i, ++p) {
        const Eigen::Vector2d v = polyline[i + 1] - polyline[i];
        const Eigen::Vector2d start = polyline[i] - origin;
        const auto idx = m * num_points + p;
        in.point_position[idx * 2] = static_cast<float>(start.x());
        in.point_position[idx * 2 + 1] = static_cast<float>(start.y());
        in.point_orientation[idx] = static_cast<float>(std::atan2(v.y(), v.x()));
        in.point_magnitude[idx] = static_cast<float>(v.norm());
        in.point_type[idx] = static_cast<int32_t>(type);
        in.point_side[idx] = static_cast<int32_t>(side);
        in.point_valid[idx] = 1;
      }
    };
    add_polyline(polygon.left, polygon.left_mark, PointSide::LEFT);
    add_polyline(polygon.right, polygon.right_mark, PointSide::RIGHT);
    add_polyline(polygon.center, PointType::CENTERLINE, PointSide::CENTER);
  }
}
}  // namespace autoware::qcnet
