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

#ifndef AUTOWARE__SPARSEDRIVE__ONLINE_MAP__HEAD_CONFIG_HPP_
#define AUTOWARE__SPARSEDRIVE__ONLINE_MAP__HEAD_CONFIG_HPP_

#include "autoware/sparsedrive/visibility_control.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace autoware::sparsedrive::online_map
{

/// Classes and layout of the SparseDrive online map head.
///
/// The head has num_anchor polyline queries of embed_dims channels and num_points points each, the
/// num_temp_instances most confident of them carried to the next frame. A frame decodes the
/// num_output best scored (query, class) pairs. The time intervals are those of the detection
/// head, whose temporal state the map head shares.
class SPARSEDRIVE_PUBLIC HeadConfig
{
public:
  HeadConfig(
    const std::vector<std::string> & class_names, std::int64_t num_anchor, std::int64_t num_output,
    std::int64_t num_temp_instances, std::int64_t num_points, std::int64_t embed_dims,
    float default_time_interval, float min_time_interval, float max_time_interval);

  /// Channels of a polyline anchor: the x and y of every point.
  [[nodiscard]] std::size_t anchor_dim() const { return num_points_ * 2; }

  std::vector<std::string> class_names_;
  std::size_t num_anchor_{};
  std::size_t num_output_{};
  std::size_t num_temp_instances_{};
  std::size_t num_points_{};
  std::size_t embed_dims_{};
  float default_time_interval_{};
  float min_time_interval_{};
  float max_time_interval_{};
};

}  // namespace autoware::sparsedrive::online_map

#endif  // AUTOWARE__SPARSEDRIVE__ONLINE_MAP__HEAD_CONFIG_HPP_
