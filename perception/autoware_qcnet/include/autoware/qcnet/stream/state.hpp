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

#ifndef AUTOWARE__QCNET__STREAM__STATE_HPP_
#define AUTOWARE__QCNET__STREAM__STATE_HPP_

#include "autoware/qcnet/agent_history.hpp"
#include "autoware/qcnet/types.hpp"

#include <cstddef>
#include <cstdint>
#include <functional>
#include <queue>
#include <string>
#include <unordered_map>
#include <vector>

namespace autoware::qcnet::stream
{
/// An agent observed at a grid step, as encoded by the step graph.
struct StepAgent
{
  std::string id;
  AgentType type{AgentType::UNKNOWN};
  bool predictable{true};
  double z{0.0};
  double x{0.0};  // map frame
  double y{0.0};
  double yaw{0.0};
  double vx{0.0};  // [m/s] map frame: the tracker's velocity estimate, for the first step of a run
  double vy{0.0};
};

/**
 * Host-side state of streaming inference, mirroring `qcnet_stream_io.StreamSession` of the training
 * sandbox: every agent holds a fixed slot (a row of the device caches) while it is tracked, and the
 * history of each slot is kept on the grid exactly as it was encoded.
 *
 * - A new track takes the lowest free slot. A slot is freed once its track has not been encoded for
 *   `num_steps` steps (it is then in no window), or by `forget`.
 * - A grid sample is final once written: the step graph cached the encodings computed from it, so
 *   later windows must carry the same values.
 * - Velocity is the backward difference to the previous step; the first step of an observed run
 *   has none and takes the tracker's velocity estimate (`StepAgent::vx`, `vy`).
 */
class State
{
public:
  State(size_t num_slots, size_t num_steps);

  /// Forget every track and its history.
  void reset();

  /**
   * Advance one grid step and write `agents` (distinct ids) into it.
   * @param dt [s] since the previous step, for the velocities.
   * @return The slot of each agent, or -1 when no slot is free (the agent is not encoded).
   */
  std::vector<int32_t> step(const std::vector<StepAgent> & agents, double dt);

  /// Free the slot of `id` now and drop its history (e.g. after its heading was reversed).
  void forget(const std::string & id);

  /// The history window of `slot`, oldest first, with QCNet's valid mask.
  SampledHistory history(int32_t slot) const;

  /// Slots written at the current step, in the order of the last `step` call (without -1).
  const std::vector<int32_t> & current_slots() const { return current_slots_; }

  /// Slots of every track observed within the window (what a full-window graph would see).
  std::vector<int32_t> window_slots() const;

  size_t num_slots() const { return num_slots_; }
  size_t num_steps() const { return num_steps_; }
  /// Steps since the last reset; -1 before the first step.
  int64_t step_index() const { return step_index_; }

private:
  AgentSample & at(size_t slot, size_t t);  // t: 0 = oldest, num_steps - 1 = current
  const AgentSample & at(size_t slot, size_t t) const;
  void release(int32_t slot);

  size_t num_slots_;
  size_t num_steps_;
  int64_t step_index_{-1};
  size_t head_{0};  // ring index of the current step

  std::vector<AgentSample> samples_;   // [slot][ring step]
  std::vector<StepAgent> slot_agent_;  // latest agent written into each slot
  std::vector<int64_t> last_seen_;     // step index of the latest write, -1 if free
  std::unordered_map<std::string, int32_t> slot_of_;
  std::priority_queue<int32_t, std::vector<int32_t>, std::greater<int32_t>> free_;
  std::vector<int32_t> current_slots_;
};
}  // namespace autoware::qcnet::stream

#endif  // AUTOWARE__QCNET__STREAM__STATE_HPP_
