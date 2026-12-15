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

#ifndef AUTOWARE__SPARSEDRIVE__MOTION__POSTPROCESS_HPP_
#define AUTOWARE__SPARSEDRIVE__MOTION__POSTPROCESS_HPP_

#include "autoware/sparsedrive/motion/head_config.hpp"
#include "autoware/sparsedrive/utils.hpp"

#include <vector>

namespace autoware::sparsedrive::motion
{

/// One predicted future of an agent: its positions at every step and how likely it is.
struct TrajectoryMode
{
  float confidence{0.0F};
  std::vector<BevPoint> positions;
};

/// The motion head outputs of one frame: the modes of every detected box, in box order, by
/// descending confidence.
struct Result
{
  std::vector<std::vector<TrajectoryMode>> agents;
};

/**
 * @brief Host decoding of the motion head outputs.
 *
 * Agent positions are offsets of the box center of their query at every step from the current
 * position.
 */
class Postprocess
{
public:
  explicit Postprocess(const HeadConfig & config);

  /**
   * @brief The modes of every box, placed at its center.
   *
   * @param mode_logits Agent mode logits [num_anchor, agent_modes].
   * @param trajectories Agent trajectories [num_anchor, agent_modes, agent_steps, 2].
   * @param boxes Detected boxes, each with the query it was decoded from.
   * @return Modes of every box in box order, by descending confidence.
   * @throws std::invalid_argument If a box carries no query.
   */
  [[nodiscard]] std::vector<std::vector<TrajectoryMode>> agent_modes(
    const float * mode_logits, const float * trajectories, const std::vector<Box3D> & boxes) const;

private:
  HeadConfig config_;
};

}  // namespace autoware::sparsedrive::motion

#endif  // AUTOWARE__SPARSEDRIVE__MOTION__POSTPROCESS_HPP_
