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

#ifndef AUTOWARE__SPARSEDRIVE__LIDAR__POINT_FEATURE_KERNEL_HPP_
#define AUTOWARE__SPARSEDRIVE__LIDAR__POINT_FEATURE_KERNEL_HPP_

#include "autoware/sparsedrive/lidar/point_type.hpp"

#include <cuda_runtime_api.h>

#include <cstddef>
#include <cstdint>

namespace autoware::sparsedrive::lidar
{

/// Number of network features of a point: x, y, z and intensity.
constexpr std::int64_t num_point_features{4};

/**
 * @brief Write the network features of every point of a lidar frame.
 *
 * Every input point produces one `(x, y, z, intensity)` row of `output_points`. Intensity keeps
 * the format specific normalization used in training: `/255` for the 8-bit intensity formats and
 * raw for the float intensity formats.
 *
 * @throws std::runtime_error If the input format is not supported.
 */
void generate_point_features_launch(
  const void * input_data, CloudFormat input_format, std::size_t num_points, float * output_points,
  std::uint32_t threads_per_block, cudaStream_t stream);

}  // namespace autoware::sparsedrive::lidar

#endif  // AUTOWARE__SPARSEDRIVE__LIDAR__POINT_FEATURE_KERNEL_HPP_
