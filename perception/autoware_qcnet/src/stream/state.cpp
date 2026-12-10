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

#include "autoware/qcnet/stream/state.hpp"

#include <stdexcept>
#include <string>
#include <vector>

namespace autoware::qcnet::stream
{
State::State(const size_t num_slots, const size_t num_steps)
: num_slots_(num_slots), num_steps_(num_steps)
{
  if (num_slots == 0 || num_steps < 2) {
    throw std::invalid_argument("State needs at least one slot and two steps");
  }
  reset();
}

void State::reset()
{
  step_index_ = -1;
  head_ = 0;
  samples_.assign(num_slots_ * num_steps_, AgentSample{});
  slot_agent_.assign(num_slots_, StepAgent{});
  last_seen_.assign(num_slots_, -1);
  slot_of_.clear();
  free_ = {};
  for (size_t s = 0; s < num_slots_; ++s) {
    free_.push(static_cast<int32_t>(s));
  }
  current_slots_.clear();
}

AgentSample & State::at(const size_t slot, const size_t t)
{
  return samples_[slot * num_steps_ + (head_ + 1 + t) % num_steps_];
}

const AgentSample & State::at(const size_t slot, const size_t t) const
{
  return samples_[slot * num_steps_ + (head_ + 1 + t) % num_steps_];
}

void State::release(const int32_t slot)
{
  slot_of_.erase(slot_agent_[slot].id);
  last_seen_[slot] = -1;
  for (size_t t = 0; t < num_steps_; ++t) {
    at(slot, t) = AgentSample{};
  }
  free_.push(slot);
}

void State::forget(const std::string & id)
{
  if (const auto it = slot_of_.find(id); it != slot_of_.end()) {
    release(it->second);
  }
}

std::vector<int32_t> State::step(const std::vector<StepAgent> & agents, const double dt)
{
  ++step_index_;
  head_ = (head_ + 1) % num_steps_;
  const auto cur = num_steps_ - 1;
  for (size_t s = 0; s < num_slots_; ++s) {
    at(s, cur) = AgentSample{};
    // Not written for num_steps steps: no longer in any window.
    if (last_seen_[s] >= 0 && step_index_ - last_seen_[s] >= static_cast<int64_t>(num_steps_)) {
      release(static_cast<int32_t>(s));
    }
  }

  std::vector<int32_t> slots(agents.size(), -1);
  current_slots_.clear();
  for (size_t k = 0; k < agents.size(); ++k) {
    const auto & agent = agents[k];
    int32_t slot = -1;
    if (const auto it = slot_of_.find(agent.id); it != slot_of_.end()) {
      slot = it->second;
    } else if (!free_.empty()) {
      slot = free_.top();
      free_.pop();
      slot_of_.emplace(agent.id, slot);
    } else {
      continue;
    }
    slots[k] = slot;
    current_slots_.push_back(slot);
    last_seen_[slot] = step_index_;
    slot_agent_[slot] = agent;

    auto & sample = at(slot, cur);
    sample.observed = true;
    sample.x = agent.x;
    sample.y = agent.y;
    sample.yaw = agent.yaw;
    const auto & prev = at(slot, cur - 1);
    if (prev.observed && dt > 0.0) {
      sample.vx = (agent.x - prev.x) / dt;
      sample.vy = (agent.y - prev.y) / dt;
    } else {
      sample.vx = agent.vx;
      sample.vy = agent.vy;
    }
  }
  return slots;
}

SampledHistory State::history(const int32_t slot) const
{
  const auto s = static_cast<size_t>(slot);
  const auto & agent = slot_agent_.at(s);
  SampledHistory out;
  out.id = agent.id;
  out.type = agent.type;
  out.predictable = agent.predictable;
  out.z = agent.z;
  out.samples.resize(num_steps_);
  out.valid.assign(num_steps_, 0);
  for (size_t t = 0; t < num_steps_; ++t) {
    out.samples[t] = at(s, t);
    if (t > 0 && out.samples[t].observed && out.samples[t - 1].observed) {
      out.valid[t] = 1;
    }
  }
  return out;
}

std::vector<int32_t> State::window_slots() const
{
  std::vector<int32_t> slots;
  for (size_t s = 0; s < num_slots_; ++s) {
    if (last_seen_[s] >= 0) {
      slots.push_back(static_cast<int32_t>(s));
    }
  }
  return slots;
}
}  // namespace autoware::qcnet::stream
