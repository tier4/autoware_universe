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

#ifndef AUTOWARE__QCNET__AGENT_HISTORY_HPP_
#define AUTOWARE__QCNET__AGENT_HISTORY_HPP_

#include "autoware/qcnet/types.hpp"

#include <deque>
#include <string>
#include <vector>

namespace autoware::qcnet
{
/// One observation of an agent in the map frame.
struct AgentObservation
{
  double stamp{0.0};  // [s]
  double x{0.0};
  double y{0.0};
  double z{0.0};
  double yaw{0.0};  // [rad], any range; normalized on use
  double vx{0.0};   // [m/s] map frame: the tracker's velocity estimate (zero for the ego)
  double vy{0.0};
};

/// Agent state at one history step of the sampling grid.
struct AgentSample
{
  bool observed{false};
  double x{0.0};  // map frame; cast to float only after shifting to the ego origin
  double y{0.0};
  double yaw{0.0};
  double vx{0.0};
  double vy{0.0};
};

/// An agent's history resampled onto the model's time grid.
struct SampledHistory
{
  std::string id;
  AgentType type{AgentType::UNKNOWN};
  bool predictable{true};            // false: fed to the network as context only, never a target
  double z{0.0};                     // of the latest observation
  std::vector<AgentSample> samples;  // T_h steps, oldest first
  std::vector<uint8_t> valid;        // QCNet's valid mask: observed at t and t-1

  /// Whether the agent is valid at the current step (last index), i.e. can be a target.
  bool is_current() const { return !valid.empty() && valid.back() != 0; }
  const AgentSample & current() const { return samples.back(); }
};

/**
 * Timestamped observations of one agent with resampling onto a uniform grid.
 *
 * Mirrors the training preprocessing (`t4_motion.scenario.load_scenario`): a grid step is observed
 * when it lies between two observations (linear position, shortest-arc yaw interpolation), velocity
 * is the backward finite difference of the sampled positions, and QCNet's valid mask requires the
 * step and the previous step to be observed.
 */
class AgentHistory
{
public:
  AgentHistory(std::string id, AgentType type, double keep_duration);

  /// Append an observation; observations not newer than the latest one are ignored.
  void push(const AgentObservation & observation);

  /// Turn every buffered heading by pi, after the agent's heading convention was reversed.
  void reverse_headings();

  bool empty() const { return buffer_.empty(); }
  double latest_stamp() const;
  /// z of the latest observation (0 without any).
  double latest_z() const { return buffer_.empty() ? 0.0 : buffer_.back().z; }
  const std::string & id() const { return id_; }
  AgentType type() const { return type_; }
  void set_type(AgentType type) { type_ = type; }
  bool predictable() const { return predictable_; }
  void set_predictable(bool predictable) { predictable_ = predictable; }

  /**
   * Resample onto the grid `t_k = current_stamp - (T_h - 1 - k) * time_step`.
   *
   * @param max_gap Longest interval [s] between two observations that is bridged by interpolation.
   * @param tolerance A step within this distance [s] of an observation copies it when it cannot be
   *   interpolated (the newest and oldest observations).
   */
  SampledHistory sample(
    const ModelSpec & spec, double current_stamp, double max_gap, double tolerance) const;

  /// Position and heading at one time `t` with the rules of `sample`; the velocity is the
  /// observations' velocity estimate (interpolated the same way), not a finite difference.
  AgentSample sample_at(double t, double max_gap, double tolerance) const;

private:
  std::string id_;
  AgentType type_;
  bool predictable_{true};
  double keep_duration_;
  std::deque<AgentObservation> buffer_;
};

/// Shortest-arc interpolation between two angles, result in [-pi, pi).
double lerp_yaw(double from, double to, double ratio);
}  // namespace autoware::qcnet

#endif  // AUTOWARE__QCNET__AGENT_HISTORY_HPP_
