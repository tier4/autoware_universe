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

#include "autoware/sparsedrive/online_map/head_config.hpp"

#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace autoware::sparsedrive::online_map
{

HeadConfig::HeadConfig(
  const std::vector<std::string> & class_names, const std::int64_t num_anchor,
  const std::int64_t num_output, const std::int64_t num_temp_instances,
  const std::int64_t num_points, const std::int64_t embed_dims, const float default_time_interval,
  const float min_time_interval, const float max_time_interval)
{
  if (class_names.empty()) {
    throw std::runtime_error("online_map.class_names must not be empty.");
  }
  if (num_anchor < 1 || num_points < 2 || embed_dims < 1) {
    throw std::runtime_error(
      "online_map.num_anchor and online_map.embed_dims must be positive and online_map.num_points "
      "at least 2.");
  }
  if (num_temp_instances < 1 || num_temp_instances >= num_anchor) {
    throw std::runtime_error("online_map.num_temp_instances must be in [1, num_anchor).");
  }
  const auto num_pairs = num_anchor * static_cast<std::int64_t>(class_names.size());
  if (num_output < 1 || num_output > num_pairs) {
    throw std::runtime_error(
      "online_map.num_output must be in [1, num_anchor x number of classes = " +
      std::to_string(num_pairs) + "].");
  }
  if (
    min_time_interval <= 0.0F || default_time_interval < min_time_interval ||
    max_time_interval < default_time_interval) {
    throw std::runtime_error(
      "The online_map time intervals must satisfy 0 < min <= default <= max.");
  }
  class_names_ = class_names;
  num_anchor_ = static_cast<std::size_t>(num_anchor);
  num_output_ = static_cast<std::size_t>(num_output);
  num_temp_instances_ = static_cast<std::size_t>(num_temp_instances);
  num_points_ = static_cast<std::size_t>(num_points);
  embed_dims_ = static_cast<std::size_t>(embed_dims);
  default_time_interval_ = default_time_interval;
  min_time_interval_ = min_time_interval;
  max_time_interval_ = max_time_interval;
}

}  // namespace autoware::sparsedrive::online_map
