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

#include "autoware/qcnet/agent_history.hpp"

#include <autoware_utils_math/normalization.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <utility>

namespace autoware::qcnet
{
double lerp_yaw(const double from, const double to, const double ratio)
{
  const auto diff = autoware_utils_math::normalize_radian(to - from);
  return autoware_utils_math::normalize_radian(from + ratio * diff);
}

AgentHistory::AgentHistory(std::string id, const AgentType type, const double keep_duration)
: id_(std::move(id)), type_(type), keep_duration_(keep_duration)
{
}

void AgentHistory::push(const AgentObservation & observation)
{
  if (!buffer_.empty() && observation.stamp <= buffer_.back().stamp) {
    return;
  }
  buffer_.push_back(observation);
  const auto oldest_kept = observation.stamp - keep_duration_;
  while (buffer_.front().stamp < oldest_kept) {
    buffer_.pop_front();
  }
}

void AgentHistory::reverse_headings()
{
  for (auto & observation : buffer_) {
    observation.yaw = autoware_utils_math::normalize_radian(observation.yaw + M_PI);
  }
}

double AgentHistory::latest_stamp() const
{
  return buffer_.empty() ? -std::numeric_limits<double>::infinity() : buffer_.back().stamp;
}

AgentSample AgentHistory::sample_at(
  const double t, const double max_gap, const double tolerance) const
{
  AgentSample sample;

  // First observation strictly newer than t.
  const auto next = std::upper_bound(
    buffer_.begin(), buffer_.end(), t,
    [](const double value, const AgentObservation & obs) { return value < obs.stamp; });

  if (next != buffer_.begin() && next != buffer_.end()) {
    const auto & a = *std::prev(next);
    const auto & b = *next;
    const auto gap = b.stamp - a.stamp;
    if (gap <= max_gap) {
      const double f = (t - a.stamp) / gap;
      sample.observed = true;
      sample.x = a.x + f * (b.x - a.x);
      sample.y = a.y + f * (b.y - a.y);
      sample.yaw = lerp_yaw(a.yaw, b.yaw, f);
      sample.vx = a.vx + f * (b.vx - a.vx);
      sample.vy = a.vy + f * (b.vy - a.vy);
      return sample;
    }
  }

  // Not between two observations: copy the nearest one if it is close enough.
  const AgentObservation * nearest = nullptr;
  double best = tolerance;
  for (const auto * candidate :
       {next != buffer_.begin() ? &*std::prev(next) : nullptr,
        next != buffer_.end() ? &*next : nullptr}) {
    if (candidate != nullptr && std::abs(candidate->stamp - t) <= best) {
      best = std::abs(candidate->stamp - t);
      nearest = candidate;
    }
  }
  if (nearest != nullptr) {
    sample.observed = true;
    sample.x = nearest->x;
    sample.y = nearest->y;
    sample.yaw = autoware_utils_math::normalize_radian(nearest->yaw);
    sample.vx = nearest->vx;
    sample.vy = nearest->vy;
  }
  return sample;
}

SampledHistory AgentHistory::sample(
  const ModelSpec & spec, const double current_stamp, const double max_gap,
  const double tolerance) const
{
  const auto num_steps = static_cast<size_t>(spec.num_historical_steps);
  SampledHistory out;
  out.id = id_;
  out.type = type_;
  out.predictable = predictable_;
  out.z = buffer_.empty() ? 0.0 : buffer_.back().z;
  out.samples.assign(num_steps, AgentSample{});
  out.valid.assign(num_steps, 0);

  for (size_t k = 0; k < num_steps; ++k) {
    const double t = current_stamp - static_cast<double>(num_steps - 1 - k) * spec.time_step;
    out.samples[k] = sample_at(t, max_gap, tolerance);
  }

  // Velocity: backward difference where both steps are observed; the first step of an observed
  // run copies the following step. A current step that starts a run (e.g. an object seen for the
  // first time) has neither and keeps the tracker's velocity estimate from `sample_at`. Backwards,
  // so that step k + 1 is final when step k copies it.
  const auto dt = spec.time_step;
  for (size_t k = num_steps; k-- > 0;) {
    auto & cur = out.samples[k];
    const bool is_current = k + 1 == num_steps;
    if (cur.observed && k > 0 && out.samples[k - 1].observed) {
      cur.vx = (cur.x - out.samples[k - 1].x) / dt;
      cur.vy = (cur.y - out.samples[k - 1].y) / dt;
    } else if (cur.observed && !is_current && out.samples[k + 1].observed) {
      cur.vx = out.samples[k + 1].vx;
      cur.vy = out.samples[k + 1].vy;
    } else if (!(cur.observed && is_current)) {
      cur.vx = 0.0;  // unobserved, or an isolated past step
      cur.vy = 0.0;
    }
  }

  // QCNet's valid mask (vector representation): observed at t and t-1; never at t = 0.
  for (size_t k = 1; k < num_steps; ++k) {
    out.valid[k] = (out.samples[k].observed && out.samples[k - 1].observed) ? 1 : 0;
  }
  return out;
}
}  // namespace autoware::qcnet
