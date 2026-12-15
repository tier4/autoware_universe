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

#ifndef AUTOWARE__SPARSE_DEFORMABLE_AGGREGATION_OPS__SPARSE_DEFORMABLE_AGGREGATION_HPP_
#define AUTOWARE__SPARSE_DEFORMABLE_AGGREGATION_OPS__SPARSE_DEFORMABLE_AGGREGATION_HPP_

#include <cuda_runtime.h>

#include <cstddef>
#include <cstdint>

namespace autoware::sparse_deformable_aggregation_ops
{

constexpr std::int32_t kMaxLevels = 4;

// Sampled sparse encoder levels: the (V + 1, C) features of every level, and the dense grid that
// holds the feature row of every cell. Rows 1 to V hold the voxel features, any other row (0 for an
// empty cell) reads as empty, so row 0 of the features is never read. The grid of a level is laid
// out as [Z, Y, X], so cell (x, y, z) is at (z * Y + y) * X + x. All grids share one metric origin.
template <typename T>
struct SparseLevels
{
  const T * features[kMaxLevels];
  std::int32_t num_voxels[kMaxLevels];
  const std::int32_t * grids[kMaxLevels];
  std::int32_t grid_dims[kMaxLevels][3];
  float voxel_sizes[kMaxLevels];
  float grid_origin[3];
  std::int32_t num_levels;
};

// Dynamic shared memory of one block: the feature row and the interpolation weight of the 8
// corners of every sample, and the sampling weights of every sample and group.
std::size_t sparse_deformable_aggregation_shared_bytes(
  std::int32_t num_levels, std::int32_t num_points, std::int32_t num_groups);

// Aggregate the features of every anchor: every key point interpolates the 8 voxels around it on
// every level, the samples are summed with their weights and divided by the weight that landed
// on occupied voxels (at least min_occupancy).
template <typename T>
cudaError_t sparse_deformable_aggregation_launch(
  const float * key_points, const float * weights, const SparseLevels<T> & levels,
  std::int32_t num_anchors, std::int32_t num_points, std::int32_t num_groups,
  std::int32_t num_channels, float min_occupancy, T * output, cudaStream_t stream);

}  // namespace autoware::sparse_deformable_aggregation_ops

#endif  // AUTOWARE__SPARSE_DEFORMABLE_AGGREGATION_OPS__SPARSE_DEFORMABLE_AGGREGATION_HPP_
