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

#ifndef AUTOWARE__QCNET__PREPROCESS_HPP_
#define AUTOWARE__QCNET__PREPROCESS_HPP_

#include "autoware/qcnet/agent_history.hpp"
#include "autoware/qcnet/lanelet_map.hpp"
#include "autoware/qcnet/types.hpp"

#include <Eigen/Core>

#include <cstddef>
#include <string>
#include <vector>

namespace autoware::qcnet
{
struct PreprocessParams
{
  size_t max_num_agents{128};  // N is capped to this (nearest to the ego are kept)
  size_t max_num_points{64};   // P is capped to this (longer polygons are truncated)
};

/// What the network knows about agent row `n`, needed to interpret the outputs.
struct AgentMeta
{
  std::string id;
  bool is_target{false};
  double x{0.0};  // current position in the map frame
  double y{0.0};
  double yaw{0.0};  // current heading as fed to the network
  double z{0.0};
};

struct PreprocessResult
{
  QCNetInput input;
  std::vector<AgentMeta> agents;  // one per agent row (N)
  Eigen::Vector2d origin{0.0, 0.0};
  size_t num_dropped_agents{0};      // beyond max_num_agents
  size_t num_truncated_polygons{0};  // with more than max_num_points points
};

/**
 * Builds the network inputs from resampled agent histories and cropped map polygons, in a frame
 * centered on the ego's current position (the model is translation invariant; this keeps float32
 * precision). Mirrors `t4_motion.adapters.qcnet` and `qcnet_io.onnx_inputs`.
 */
class Preprocessor
{
public:
  Preprocessor(const ModelSpec & spec, const PreprocessParams & params);

  /**
   * @param agents Histories of the agents observed in the current frame; `agents[ego_index]` is
   *   the ego, which is never a target. Every other predictable agent is a target, even one seen
   *   for the first time (its history is then all invalid and the network predicts from its
   *   current pose only).
   * @param polygons All map polygons; `polygon_indices` selects the cropped ones.
   */
  PreprocessResult process(
    const std::vector<SampledHistory> & agents, size_t ego_index,
    const std::vector<Polygon> & polygons, const std::vector<size_t> & polygon_indices) const;

  /**
   * The agent part of `process` (`agent_*`, `target_index`, `agents`, `num_dropped_agents`) with
   * positions relative to `origin`. `ego_index >= agents.size()` means no ego: no agent is
   * excluded from the targets and the cap keeps the agents nearest to `origin`.
   */
  void fill_agents(
    const std::vector<SampledHistory> & agents, size_t ego_index, const Eigen::Vector2d & origin,
    PreprocessResult & result) const;

  /// The map part of `process` (`polygon_*`, `point_*`, `num_truncated_polygons`).
  void fill_map(
    const std::vector<Polygon> & polygons, const std::vector<size_t> & polygon_indices,
    const Eigen::Vector2d & origin, PreprocessResult & result) const;

private:
  ModelSpec spec_;
  PreprocessParams params_;
};
}  // namespace autoware::qcnet

#endif  // AUTOWARE__QCNET__PREPROCESS_HPP_
