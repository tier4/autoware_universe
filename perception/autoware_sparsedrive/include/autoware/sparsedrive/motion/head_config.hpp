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

#ifndef AUTOWARE__SPARSEDRIVE__MOTION__HEAD_CONFIG_HPP_
#define AUTOWARE__SPARSEDRIVE__MOTION__HEAD_CONFIG_HPP_

#include "autoware/sparsedrive/visibility_control.hpp"

#include <cstdint>

namespace autoware::sparsedrive::motion
{

/// The motion head the model carries and the layout of its outputs.
///
/// Every query of the Sparse4D detection head gets agent_modes trajectories of agent_steps
/// positions, consecutive positions step_seconds apart. The head carries queue_length past entries
/// of every query from frame to frame and stores a new entry every queue_stride frames.
class SPARSEDRIVE_PUBLIC HeadConfig
{
public:
  HeadConfig(
    double step_seconds, std::int64_t agent_modes, std::int64_t agent_steps,
    std::int64_t queue_length, std::int64_t queue_stride);

  double step_seconds() const { return step_seconds_; }
  std::int64_t agent_modes() const { return agent_modes_; }
  std::int64_t agent_steps() const { return agent_steps_; }
  std::int64_t queue_length() const { return queue_length_; }
  std::int64_t queue_stride() const { return queue_stride_; }

private:
  double step_seconds_;
  std::int64_t agent_modes_;
  std::int64_t agent_steps_;
  std::int64_t queue_length_;
  std::int64_t queue_stride_;
};

}  // namespace autoware::sparsedrive::motion

#endif  // AUTOWARE__SPARSEDRIVE__MOTION__HEAD_CONFIG_HPP_
