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

#ifndef AUTOWARE__QCNET__STREAM__RUNTIME_HPP_
#define AUTOWARE__QCNET__STREAM__RUNTIME_HPP_

#include "autoware/qcnet/types.hpp"

#include <tl_expected/expected.hpp>

#include <cstdint>
#include <string>
#include <vector>

namespace autoware::qcnet::stream
{
/**
 * Runs the three streaming graphs (`qcnet_map`, `qcnet_step`, `qcnet_decoder`) and keeps their
 * state (map encoding and agent caches) between calls; implemented by `QCNetTRT` and by test
 * doubles.
 *
 * Inputs reuse `QCNetInput`; each call reads only its part. All positions of a step or decode call
 * must be in the frame of the last `encode_map` call.
 */
class Runtime
{
public:
  virtual ~Runtime() = default;

  /// Number of cache rows; slots passed to `step` / `decode` are below it.
  virtual int32_t num_slots() const = 0;

  /// Encode the map (`polygon_*`, `point_*`); later calls use it until the next `encode_map`.
  virtual tl::expected<void, std::string> encode_map(const QCNetInput & input) = 0;

  /// Encode the newest grid step of the `agent_*` rows (row n holds slot `slots[n]`) and advance
  /// the caches by one step.
  virtual tl::expected<void, std::string> step(
    const QCNetInput & input, const std::vector<int32_t> & slots) = 0;

  /// Decode `target_index` of the `agent_*` rows from the caches (no state change).
  virtual tl::expected<QCNetOutput, std::string> decode(
    const QCNetInput & input, const std::vector<int32_t> & slots) = 0;

  /// Clear the agent caches (the map encoding is kept).
  virtual void reset() = 0;
};
}  // namespace autoware::qcnet::stream

#endif  // AUTOWARE__QCNET__STREAM__RUNTIME_HPP_
