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

#include "autoware/qcnet/stream/pipeline.hpp"

#include "autoware/qcnet/conversion.hpp"

#include <rclcpp/time.hpp>

#include <algorithm>
#include <cmath>
#include <memory>
#include <numeric>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

namespace autoware::qcnet::stream
{
Pipeline::Pipeline(
  const ModelSpec & spec, const PipelineParams & params, std::unique_ptr<Runtime> runtime)
: spec_(spec),
  params_(params),
  runtime_(std::move(runtime)),
  map_converter_(params.lane_point_spacing, params.max_lane_length),
  preprocessor_(spec, params.preprocess),
  postprocessor_(spec, params.postprocess),
  histories_(spec, params.max_interpolation_gap, params.history_timeout, params.heading),
  state_(static_cast<size_t>(runtime_->num_slots()), static_cast<size_t>(spec.num_historical_steps))
{
}

void Pipeline::set_map(const lanelet::LaneletMapConstPtr & map)
{
  map_converter_.convert(map);  // re-encoded on the next step (the polygons pointer changes)
}

void Pipeline::reset_stream()
{
  state_.reset();
  runtime_->reset();
  last_step_stamp_.reset();
  step_agents_.clear();
  step_slots_.clear();
}

tl::expected<void, std::string> Pipeline::update_map(const Eigen::Vector2d & ego)
{
  const auto polygons = map_converter_.polygons();
  if (!polygons) {
    return tl::make_unexpected(std::string("no map"));
  }
  if (
    polygons == encoded_polygons_ && map_center_ &&
    (ego - *map_center_).norm() <= params_.stream.map_update_distance) {
    return {};
  }
  const auto indices =
    crop_polygons(*polygons, ego, params_.stream.map_radius, params_.max_num_polygons);
  if (indices.empty()) {
    return tl::make_unexpected(std::string("no map polygon within map_radius of the ego"));
  }
  PreprocessResult pre;
  preprocessor_.fill_map(*polygons, indices, ego, pre);
  if (const auto ok = runtime_->encode_map(pre.input); !ok) {
    return tl::make_unexpected(ok.error());
  }
  ++num_map_encodings_;
  encoded_polygons_ = polygons;
  map_center_ = ego;
  num_polygons_ = pre.input.num_polygons;
  num_points_ = pre.input.num_points;
  num_truncated_polygons_ = pre.num_truncated_polygons;
  return {};
}

tl::expected<void, std::string> Pipeline::encode_step(
  const double t, const double dt, PipelineStats & stats)
{
  const auto gap = params_.max_interpolation_gap;
  const auto tol = params_.interpolation_tolerance;

  // Agents observed at t: the ego first, then the tracked objects (sorted by id for determinism).
  std::vector<StepAgent> agents;
  const auto ego = histories_.ego().sample_at(t, gap, tol);
  if (ego.observed) {
    agents.push_back(
      {TrackHistories::kEgoId, AgentType::VEHICLE, false, 0.0, ego.x, ego.y, ego.yaw});
    if (const auto ok = update_map(Eigen::Vector2d(ego.x, ego.y)); !ok) {
      return ok;
    }
  } else if (!map_center_) {
    return tl::make_unexpected(std::string("ego odometry is not available at the objects' stamp"));
  }
  std::vector<const AgentHistory *> tracks;
  for (const auto & [id, history] : histories_.tracks()) {
    tracks.push_back(&history);
  }
  std::sort(
    tracks.begin(), tracks.end(), [](const auto * a, const auto * b) { return a->id() < b->id(); });
  for (const auto * history : tracks) {
    const auto s = history->sample_at(t, gap, tol);
    if (s.observed) {
      agents.push_back(
        {history->id(), history->type(), history->predictable(), history->latest_z(), s.x, s.y,
         s.yaw, s.vx, s.vy});
    }
  }

  // Cap: the ego and the agents nearest to it (to the map center without an ego).
  const auto max_agents = params_.preprocess.max_num_agents;
  stats.num_dropped_agents = 0;
  if (agents.size() > max_agents) {
    const Eigen::Vector2d center = ego.observed ? Eigen::Vector2d(ego.x, ego.y) : *map_center_;
    const auto first = agents.begin() + (ego.observed ? 1 : 0);
    std::stable_sort(first, agents.end(), [&](const StepAgent & a, const StepAgent & b) {
      return std::hypot(a.x - center.x(), a.y - center.y()) <
             std::hypot(b.x - center.x(), b.y - center.y());
    });
    stats.num_dropped_agents = agents.size() - max_agents;
    agents.resize(max_agents);
  }

  const auto slots = state_.step(agents, dt);
  step_agents_.clear();
  step_slots_.clear();
  step_ego_index_ = agents.size();  // none
  for (size_t k = 0; k < agents.size(); ++k) {
    if (slots[k] < 0) {
      ++stats.num_dropped_agents;  // no free slot
      continue;
    }
    if (ego.observed && k == 0) {
      step_ego_index_ = step_agents_.size();
    }
    step_agents_.push_back(state_.history(slots[k]));
    step_slots_.push_back(slots[k]);
  }
  ++num_steps_;
  if (step_agents_.empty()) {
    return {};  // nothing observed: the caches only age, which the next window reflects
  }

  PreprocessResult pre;
  preprocessor_.fill_agents(step_agents_, step_ego_index_, *map_center_, pre);
  if (const auto ok = runtime_->step(pre.input, step_slots_); !ok) {
    reset_stream();  // the caches no longer match the history
    return ok;
  }
  return {};
}

tl::expected<PipelineResult, std::string> Pipeline::run(
  const TrackedObjects & objects, const Odometry & odometry)
{
  PipelineResult result;
  PipelineStats & st = result.stats;
  const double stamp = rclcpp::Time(objects.header.stamp).seconds();
  const double dt = spec_.time_step;

  for (const auto & id : histories_.update(objects, odometry, stamp)) {
    state_.forget(id);  // its cached encodings used the old heading convention
  }
  if (!map_converter_.polygons()) {
    return tl::make_unexpected(std::string("no map"));
  }
  if (!histories_.ego()
         .sample_at(stamp, params_.max_interpolation_gap, params_.interpolation_tolerance)
         .observed) {
    return tl::make_unexpected(std::string("ego odometry is not available at the objects' stamp"));
  }

  // Grid steps since the last one: the skipped ones, then this message's.
  const double window = spec_.num_historical_steps * dt;
  if (
    !last_step_stamp_ || stamp < *last_step_stamp_ - 0.5 * dt ||
    stamp - *last_step_stamp_ > window) {
    reset_stream();
  }
  const int64_t num_new_steps =
    last_step_stamp_ ? std::llround((stamp - *last_step_stamp_) / dt) : 1;
  for (int64_t j = 0; j < num_new_steps; ++j) {
    const double t = stamp - static_cast<double>(num_new_steps - 1 - j) * dt;
    const double step_dt = last_step_stamp_ ? t - *last_step_stamp_ : dt;
    if (const auto ok = encode_step(t, step_dt, st); !ok) {
      return tl::make_unexpected(ok.error());
    }
    last_step_stamp_ = t;
  }
  // num_new_steps == 0: within half a step of the previous message; decode the current state.

  st.num_agents = static_cast<int32_t>(step_agents_.size());
  st.num_polygons = num_polygons_;
  st.num_points = num_points_;
  st.num_truncated_polygons = num_truncated_polygons_;

  // Targets: predictable objects of this message observed at the current step (`fill_agents`),
  // even one seen for the first time (its history is then all invalid, as in the snapshot
  // pipeline). An object of the step that is not in this message (within half a step of the
  // previous one) is context only.
  PreprocessResult pre;
  preprocessor_.fill_agents(step_agents_, step_ego_index_, *map_center_, pre);
  std::unordered_set<std::string> message_ids;
  for (const auto & object : objects.objects) {
    message_ids.insert(to_agent_id(object));
  }
  auto & targets = pre.input.target_index;
  targets.erase(
    std::remove_if(
      targets.begin(), targets.end(),
      [&](const int32_t n) {
        return message_ids.count(step_agents_[static_cast<size_t>(n)].id) == 0;
      }),
    targets.end());
  pre.input.num_targets = static_cast<int32_t>(targets.size());
  st.num_targets = pre.input.num_targets;
  if (pre.input.num_targets == 0) {
    result.objects = postprocessor_.without_paths(objects);
    return result;
  }

  const auto output = runtime_->decode(pre.input, step_slots_);
  if (!output) {
    return tl::make_unexpected(output.error());
  }
  result.objects = postprocessor_.process(*output, pre, objects);
  return result;
}
}  // namespace autoware::qcnet::stream
