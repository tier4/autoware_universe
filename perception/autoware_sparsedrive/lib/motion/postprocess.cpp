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

#include "autoware/sparsedrive/motion/postprocess.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <utility>
#include <vector>

namespace autoware::sparsedrive::motion
{
namespace
{

float sigmoid(const float logit)
{
  return 1.0F / (1.0F + std::exp(-logit));
}

}  // namespace

Postprocess::Postprocess(const HeadConfig & config) : config_(config)
{
}

std::vector<std::vector<TrajectoryMode>> Postprocess::agent_modes(
  const float * mode_logits, const float * trajectories, const std::vector<Box3D> & boxes) const
{
  const auto modes = static_cast<std::size_t>(config_.agent_modes());
  const auto steps = static_cast<std::size_t>(config_.agent_steps());
  std::vector<std::vector<TrajectoryMode>> agents;
  agents.reserve(boxes.size());
  for (const auto & box : boxes) {
    if (box.query_index < 0) {
      throw std::invalid_argument("A box without its query has no trajectory.");
    }
    const auto query = static_cast<std::size_t>(box.query_index);
    std::vector<TrajectoryMode> box_modes(modes);
    for (std::size_t mode = 0; mode < modes; ++mode) {
      auto & entry = box_modes[mode];
      entry.confidence = sigmoid(mode_logits[query * modes + mode]);
      const float * offsets = trajectories + (query * modes + mode) * steps * 2;
      entry.positions.resize(steps);
      for (std::size_t step = 0; step < steps; ++step) {
        entry.positions[step] = {box.x + offsets[step * 2], box.y + offsets[step * 2 + 1]};
      }
    }
    std::stable_sort(
      box_modes.begin(), box_modes.end(),
      [](const TrajectoryMode & lhs, const TrajectoryMode & rhs) {
        return lhs.confidence > rhs.confidence;
      });
    agents.push_back(std::move(box_modes));
  }
  return agents;
}

}  // namespace autoware::sparsedrive::motion
