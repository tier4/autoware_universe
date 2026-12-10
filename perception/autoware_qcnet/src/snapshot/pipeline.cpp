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

#include "autoware/qcnet/snapshot/pipeline.hpp"

#include "autoware/qcnet/conversion.hpp"

#include <rclcpp/time.hpp>

#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace autoware::qcnet::snapshot
{
Pipeline::Pipeline(
  const ModelSpec & spec, const PipelineParams & params, std::unique_ptr<Runtime> runtime)
: spec_(spec),
  params_(params),
  runtime_(std::move(runtime)),
  map_converter_(params.lane_point_spacing, params.max_lane_length),
  preprocessor_(spec, params.preprocess),
  postprocessor_(spec, params.postprocess),
  histories_(spec, params.max_interpolation_gap, params.history_timeout, params.heading)
{
}

void Pipeline::set_map(const lanelet::LaneletMapConstPtr & map)
{
  map_converter_.convert(map);
}

tl::expected<PipelineResult, std::string> Pipeline::run(
  const TrackedObjects & objects, const Odometry & odometry)
{
  PipelineResult result;
  PipelineStats & st = result.stats;
  const double stamp = rclcpp::Time(objects.header.stamp).seconds();

  // Histories: ego from odometry, objects from this message; forget stale ids.
  histories_.update(objects, odometry, stamp);

  // Agents on the grid: the ego first, then the objects of this message.
  std::vector<SampledHistory> agents;
  agents.reserve(objects.objects.size() + 1);
  agents.push_back(histories_.ego().sample(
    spec_, stamp, params_.max_interpolation_gap, params_.interpolation_tolerance));
  if (!agents.front().current().observed) {
    return tl::make_unexpected(std::string("ego odometry is not available at the objects' stamp"));
  }
  for (const auto & object : objects.objects) {
    agents.push_back(
      histories_.at(to_agent_id(object))
        .sample(spec_, stamp, params_.max_interpolation_gap, params_.interpolation_tolerance));
  }

  // Map polygons around the ego.
  const auto polygons = map_converter_.polygons();
  if (!polygons) {
    return tl::make_unexpected(std::string("no map"));
  }
  const auto & ego_now = agents.front().current();
  const auto indices = crop_polygons(
    *polygons, Eigen::Vector2d(ego_now.x, ego_now.y), params_.map_radius, params_.max_num_polygons);
  if (indices.empty()) {
    return tl::make_unexpected(std::string("no map polygon within map_radius of the ego"));
  }

  auto pre = preprocessor_.process(agents, 0, *polygons, indices);
  st.num_agents = pre.input.num_agents;
  st.num_targets = pre.input.num_targets;
  st.num_polygons = pre.input.num_polygons;
  st.num_points = pre.input.num_points;
  st.num_dropped_agents = pre.num_dropped_agents;
  st.num_truncated_polygons = pre.num_truncated_polygons;
  if (pre.input.num_targets == 0) {
    // Only objects that are never predicted: publish them without paths, nothing to run.
    result.objects = postprocessor_.without_paths(objects);
    return result;
  }

  const auto output = runtime_->infer(pre.input);
  last_input_ = pre.input;
  if (!output) {
    return tl::make_unexpected(output.error());
  }
  result.objects = postprocessor_.process(*output, pre, objects);
  return result;
}
}  // namespace autoware::qcnet::snapshot
