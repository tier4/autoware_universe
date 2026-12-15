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

#include "autoware/sparsedrive/motion/head_config.hpp"

#include <stdexcept>

namespace autoware::sparsedrive::motion
{

HeadConfig::HeadConfig(
  const double step_seconds, const std::int64_t agent_modes, const std::int64_t agent_steps,
  const std::int64_t queue_length, const std::int64_t queue_stride)
: step_seconds_(step_seconds),
  agent_modes_(agent_modes),
  agent_steps_(agent_steps),
  queue_length_(queue_length),
  queue_stride_(queue_stride)
{
  if (!(step_seconds_ > 0.0)) {
    throw std::invalid_argument("motion.step_seconds must be positive.");
  }
  if (agent_modes_ <= 0 || agent_steps_ <= 0) {
    throw std::invalid_argument("motion.agent_modes and motion.agent_steps must be positive.");
  }
  if (queue_length_ <= 0 || queue_stride_ <= 0) {
    throw std::invalid_argument("motion.queue_length and motion.queue_stride must be positive.");
  }
}

}  // namespace autoware::sparsedrive::motion
