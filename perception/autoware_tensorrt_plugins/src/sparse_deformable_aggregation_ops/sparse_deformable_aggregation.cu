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

#include "autoware/sparse_deformable_aggregation_ops/sparse_deformable_aggregation.hpp"

#include <cuda_fp16.h>

#include <cstddef>
#include <cstdint>

namespace autoware::sparse_deformable_aggregation_ops
{
namespace
{

constexpr std::int32_t kCorners = 8;
constexpr std::int32_t kThreadsPerBlock = 256;

__device__ inline float to_float(float value)
{
  return value;
}

__device__ inline float to_float(half value)
{
  return __half2float(value);
}

template <typename T>
__device__ inline T from_float(float value);

template <>
__device__ inline float from_float<float>(float value)
{
  return value;
}

template <>
__device__ inline half from_float<half>(float value)
{
  return __float2half(value);
}

// One block per anchor. The block first resolves the feature row and the interpolation weight of
// the 8 corners of every sample, then every thread accumulates one channel over all samples.
template <typename T>
__global__ void sparse_deformable_aggregation_kernel(
  const float * key_points, const float * weights, SparseLevels<T> levels, std::int32_t num_points,
  std::int32_t num_groups, std::int32_t num_channels, float min_occupancy, T * output)
{
  extern __shared__ unsigned char shared[];
  const std::int32_t num_samples = levels.num_levels * num_points;
  auto * feature_rows = reinterpret_cast<std::int32_t *>(shared);
  auto * corner_weights = reinterpret_cast<float *>(feature_rows + num_samples * kCorners);
  auto * sample_weights = corner_weights + num_samples * kCorners;

  const std::int64_t anchor = blockIdx.x;
  for (std::int32_t i = threadIdx.x; i < num_samples * kCorners; i += blockDim.x) {
    const std::int32_t sample = i / kCorners;
    const std::int32_t corner = i % kCorners;
    const std::int32_t level = sample / num_points;
    const std::int32_t point = sample % num_points;
    const float * key_point = key_points + (anchor * num_points + point) * 3;
    const float voxel_size = levels.voxel_sizes[level];
    const std::int32_t shift[3] = {(corner >> 2) & 1, (corner >> 1) & 1, corner & 1};
    float corner_weight = 1.0f;
    bool inside = true;
    std::int32_t cell[3] = {0, 0, 0};
    for (std::int32_t axis = 0; axis < 3; ++axis) {
      const float continuous = (key_point[axis] - levels.grid_origin[axis]) / voxel_size - 0.5f;
      const float base = floorf(continuous);
      const float fraction = continuous - base;
      corner_weight *= shift[axis] ? fraction : 1.0f - fraction;
      // The range check runs in float, so a far or non-finite key point is empty before any cast
      const float corner_cell = base + static_cast<float>(shift[axis]);
      inside = inside && corner_cell >= 0.0f &&
               corner_cell < static_cast<float>(levels.grid_dims[level][axis]);
      cell[axis] = inside ? static_cast<std::int32_t>(corner_cell) : 0;
    }
    corner_weights[i] = corner_weight;
    std::int32_t row = 0;
    if (inside) {
      const std::int32_t size_x = levels.grid_dims[level][0];
      const std::int32_t size_y = levels.grid_dims[level][1];
      const std::int64_t cell_index =
        (static_cast<std::int64_t>(cell[2]) * size_y + cell[1]) * size_x + cell[0];
      row = levels.grids[level][cell_index];
    }
    // Rows outside 1 to V do not hold a voxel and read as empty
    feature_rows[i] = row >= 1 && row <= levels.num_voxels[level] ? row : 0;
  }
  const float * anchor_weights = weights + anchor * num_samples * num_groups;
  for (std::int32_t i = threadIdx.x; i < num_samples * num_groups; i += blockDim.x) {
    sample_weights[i] = anchor_weights[i];
  }
  __syncthreads();

  const std::int32_t group_channels = num_channels / num_groups;
  for (std::int32_t channel = threadIdx.x; channel < num_channels; channel += blockDim.x) {
    const std::int32_t group = channel / group_channels;
    float sum = 0.0f;
    float occupied_weight = 0.0f;
    for (std::int32_t sample = 0; sample < num_samples; ++sample) {
      const T * features = levels.features[sample / num_points];
      float sample_sum = 0.0f;
      float sample_occupied_weight = 0.0f;
      for (std::int32_t corner = 0; corner < kCorners; ++corner) {
        const std::int32_t row = feature_rows[sample * kCorners + corner];
        if (row != 0) {
          const float corner_weight = corner_weights[sample * kCorners + corner];
          sample_sum += corner_weight *
                        to_float(features[static_cast<std::int64_t>(row) * num_channels + channel]);
          sample_occupied_weight += corner_weight;
        }
      }
      const float sample_weight = sample_weights[sample * num_groups + group];
      sum += sample_weight * sample_sum;
      occupied_weight += sample_weight * sample_occupied_weight;
    }
    output[anchor * num_channels + channel] =
      from_float<T>(sum / fmaxf(occupied_weight, min_occupancy));
  }
}

}  // namespace

std::size_t sparse_deformable_aggregation_shared_bytes(
  const std::int32_t num_levels, const std::int32_t num_points, const std::int32_t num_groups)
{
  const auto num_samples = static_cast<std::size_t>(num_levels) * num_points;
  return num_samples * kCorners * (sizeof(std::int32_t) + sizeof(float)) +
         num_samples * num_groups * sizeof(float);
}

template <typename T>
cudaError_t sparse_deformable_aggregation_launch(
  const float * key_points, const float * weights, const SparseLevels<T> & levels,
  std::int32_t num_anchors, std::int32_t num_points, std::int32_t num_groups,
  std::int32_t num_channels, float min_occupancy, T * output, cudaStream_t stream)
{
  // A launch without blocks is an invalid configuration, while no anchor simply has nothing to do
  if (num_anchors == 0) {
    return cudaSuccess;
  }
  const std::size_t shared_bytes =
    sparse_deformable_aggregation_shared_bytes(levels.num_levels, num_points, num_groups);
  sparse_deformable_aggregation_kernel<T><<<num_anchors, kThreadsPerBlock, shared_bytes, stream>>>(
    key_points, weights, levels, num_points, num_groups, num_channels, min_occupancy, output);
  return cudaGetLastError();
}

template cudaError_t sparse_deformable_aggregation_launch<float>(
  const float *, const float *, const SparseLevels<float> &, std::int32_t, std::int32_t,
  std::int32_t, std::int32_t, float, float *, cudaStream_t);
template cudaError_t sparse_deformable_aggregation_launch<half>(
  const float *, const float *, const SparseLevels<half> &, std::int32_t, std::int32_t,
  std::int32_t, std::int32_t, float, half *, cudaStream_t);

}  // namespace autoware::sparse_deformable_aggregation_ops
