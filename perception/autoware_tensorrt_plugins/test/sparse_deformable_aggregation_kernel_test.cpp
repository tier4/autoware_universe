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
#include "test_utils.hpp"

#include <autoware/cuda_utils/cuda_gtest_utils.hpp>

#include <cuda_fp16.h>
#include <cuda_runtime_api.h>
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <ostream>
#include <random>
#include <string>
#include <vector>

namespace
{

using autoware::sparse_deformable_aggregation_ops::sparse_deformable_aggregation_launch;
using autoware::sparse_deformable_aggregation_ops::SparseLevels;
using autoware::tensorrt_plugins::test::copy_to_device;
using autoware::tensorrt_plugins::test::copy_to_host;
using autoware::tensorrt_plugins::test::CudaStreamGuard;
using autoware::tensorrt_plugins::test::DeviceBuffer;

// One sampled level on the host: features whose row 0 is never read and the dense grid of feature
// rows
struct HostLevel
{
  std::array<std::int32_t, 3> grid_dims;
  float voxel_size;
  std::vector<float> features;
  std::vector<std::int32_t> grid;
};

HostLevel make_level(
  const std::array<std::int32_t, 3> & grid_dims, const float voxel_size,
  const std::int32_t num_channels, const float occupied_fraction, const bool half_features,
  std::mt19937 & rng)
{
  HostLevel level{grid_dims, voxel_size, {}, {}};
  const auto cells = static_cast<std::size_t>(grid_dims[0]) * grid_dims[1] * grid_dims[2];
  level.grid.assign(cells, 0);
  level.features.assign(static_cast<std::size_t>(num_channels), 0.0F);
  std::uniform_real_distribution<float> unit(0.0F, 1.0F);
  std::normal_distribution<float> normal(0.0F, 1.0F);
  std::int32_t rows = 0;
  for (std::size_t cell = 0; cell < cells; ++cell) {
    if (unit(rng) < occupied_fraction) {
      level.grid[cell] = ++rows;
      for (std::int32_t channel = 0; channel < num_channels; ++channel) {
        // 16-bit features are rounded here so that the reference reads the same values
        const float value = normal(rng);
        level.features.push_back(half_features ? __half2float(__float2half(value)) : value);
      }
    }
  }
  return level;
}

// Same math as the training head: trilinear corners, zeros on empty cells, the weighted sum divided
// by the weight on occupied voxels. Corners outside the grid, including those of non-finite
// key points, and rows outside 1 to V are empty.
std::vector<float> reference(
  const std::vector<float> & key_points, const std::vector<float> & weights,
  const std::vector<HostLevel> & levels, const std::array<float, 3> & grid_origin,
  const std::int32_t num_anchors, const std::int32_t num_points, const std::int32_t num_groups,
  const std::int32_t num_channels, const float min_occupancy)
{
  const auto num_levels = static_cast<std::int32_t>(levels.size());
  const std::int32_t num_samples = num_levels * num_points;
  const std::int32_t group_channels = num_channels / num_groups;
  std::vector<float> output(static_cast<std::size_t>(num_anchors) * num_channels, 0.0F);
  for (std::int32_t anchor = 0; anchor < num_anchors; ++anchor) {
    std::vector<float> sums(static_cast<std::size_t>(num_channels), 0.0F);
    std::vector<float> occupied_weight(static_cast<std::size_t>(num_groups), 0.0F);
    for (std::int32_t sample = 0; sample < num_samples; ++sample) {
      const auto & level = levels[sample / num_points];
      const float * point = &key_points[(anchor * num_points + sample % num_points) * 3];
      std::array<float, 3> base{};
      std::array<float, 3> fraction{};
      for (std::int32_t axis = 0; axis < 3; ++axis) {
        const float continuous = (point[axis] - grid_origin[axis]) / level.voxel_size - 0.5F;
        base[axis] = std::floor(continuous);
        fraction[axis] = continuous - base[axis];
      }
      for (std::int32_t corner = 0; corner < 8; ++corner) {
        const std::array<std::int32_t, 3> shift{(corner >> 2) & 1, (corner >> 1) & 1, corner & 1};
        float corner_weight = 1.0F;
        bool inside = true;
        std::array<std::int32_t, 3> cell{};
        for (std::int32_t axis = 0; axis < 3; ++axis) {
          corner_weight *= shift[axis] ? fraction[axis] : 1.0F - fraction[axis];
          const float corner_cell = base[axis] + static_cast<float>(shift[axis]);
          inside = inside && corner_cell >= 0.0F &&
                   corner_cell < static_cast<float>(level.grid_dims[axis]);
          cell[axis] = inside ? static_cast<std::int32_t>(corner_cell) : 0;
        }
        if (!inside) {
          continue;
        }
        const std::size_t cell_index =
          (static_cast<std::size_t>(cell[2]) * level.grid_dims[1] + cell[1]) * level.grid_dims[0] +
          cell[0];
        const std::int32_t row = level.grid[cell_index];
        const auto num_voxels = static_cast<std::int32_t>(level.features.size() / num_channels) - 1;
        if (row < 1 || row > num_voxels) {
          continue;
        }
        for (std::int32_t channel = 0; channel < num_channels; ++channel) {
          const float sample_weight =
            weights[(anchor * num_samples + sample) * num_groups + channel / group_channels];
          sums[channel] += sample_weight * corner_weight *
                           level.features[static_cast<std::size_t>(row) * num_channels + channel];
        }
        for (std::int32_t group = 0; group < num_groups; ++group) {
          occupied_weight[group] +=
            weights[(anchor * num_samples + sample) * num_groups + group] * corner_weight;
        }
      }
    }
    for (std::int32_t channel = 0; channel < num_channels; ++channel) {
      output[anchor * num_channels + channel] =
        sums[channel] / std::max(occupied_weight[channel / group_channels], min_occupancy);
    }
  }
  return output;
}

struct LevelSpec
{
  std::array<std::int32_t, 3> grid_dims;
  float voxel_size;
  float occupied_fraction;
};

// Key points of the first anchor. Far and non-finite key points leave all its samples empty, so the
// division falls back to min_occupancy and the output is zero.
enum class FirstAnchor { kRegular, kFar, kNaN };

struct AggregationCase
{
  std::string name;
  std::vector<LevelSpec> levels;
  std::int32_t num_points;
  std::int32_t num_groups;
  std::int32_t num_channels;
  bool half_features;
  FirstAnchor first_anchor;
  // Some cells hold a negative row or a row past V, which read as empty
  bool out_of_range_rows;
};

std::ostream & operator<<(std::ostream & stream, const AggregationCase & test_case)
{
  return stream << test_case.name;
}

const std::vector<LevelSpec> kTwoLevels{{{16, 16, 4}, 0.4F, 0.3F}, {{8, 8, 2}, 0.8F, 0.5F}};
const std::vector<LevelSpec> kOneLevel{{{16, 16, 4}, 0.4F, 0.3F}};
const std::vector<LevelSpec> kThreeLevels{
  {{16, 16, 4}, 0.4F, 0.3F}, {{8, 8, 2}, 0.8F, 0.5F}, {{4, 4, 1}, 1.6F, 0.7F}};

class SparseDeformableAggregationKernelTest : public ::testing::TestWithParam<AggregationCase>
{
};

template <typename T>
std::vector<float> run_kernel(
  const AggregationCase & test_case, const std::vector<float> & key_points,
  const std::vector<float> & weights, const std::vector<HostLevel> & levels,
  const std::array<float, 3> & grid_origin, const std::int32_t num_anchors,
  const float min_occupancy)
{
  CudaStreamGuard stream;
  DeviceBuffer<float> key_points_d(key_points.size());
  DeviceBuffer<float> weights_d(weights.size());
  const auto output_size = static_cast<std::size_t>(num_anchors) * test_case.num_channels;
  DeviceBuffer<T> output_d(output_size);
  copy_to_device(key_points_d.get(), key_points);
  copy_to_device(weights_d.get(), weights);

  std::vector<std::unique_ptr<DeviceBuffer<T>>> features_d;
  std::vector<std::unique_ptr<DeviceBuffer<std::int32_t>>> grids_d;
  SparseLevels<T> sparse_levels{};
  sparse_levels.num_levels = static_cast<std::int32_t>(levels.size());
  std::copy(grid_origin.begin(), grid_origin.end(), sparse_levels.grid_origin);
  for (std::size_t index = 0; index < levels.size(); ++index) {
    const auto & level = levels[index];
    std::vector<T> features(level.features.size());
    std::transform(level.features.begin(), level.features.end(), features.begin(), [](float v) {
      return static_cast<T>(v);
    });
    features_d.push_back(std::make_unique<DeviceBuffer<T>>(features.size()));
    grids_d.push_back(std::make_unique<DeviceBuffer<std::int32_t>>(level.grid.size()));
    copy_to_device(features_d.back()->get(), features);
    copy_to_device(grids_d.back()->get(), level.grid);
    sparse_levels.features[index] = features_d.back()->get();
    sparse_levels.num_voxels[index] =
      static_cast<std::int32_t>(level.features.size() / test_case.num_channels) - 1;
    sparse_levels.grids[index] = grids_d.back()->get();
    std::copy(level.grid_dims.begin(), level.grid_dims.end(), sparse_levels.grid_dims[index]);
    sparse_levels.voxel_sizes[index] = level.voxel_size;
  }

  EXPECT_EQ(
    sparse_deformable_aggregation_launch<T>(
      key_points_d.get(), weights_d.get(), sparse_levels, num_anchors, test_case.num_points,
      test_case.num_groups, test_case.num_channels, min_occupancy, output_d.get(), stream.get()),
    cudaSuccess);
  EXPECT_EQ(cudaStreamSynchronize(stream.get()), cudaSuccess);

  const auto output = copy_to_host(output_d.get(), output_size);
  std::vector<float> actual(output_size);
  std::transform(
    output.begin(), output.end(), actual.begin(), [](T v) { return static_cast<float>(v); });
  return actual;
}

TEST_P(SparseDeformableAggregationKernelTest, MatchesCpuReference)
{
  SKIP_TEST_IF_CUDA_UNAVAILABLE();

  const auto & test_case = GetParam();
  constexpr std::int32_t num_anchors = 37;
  constexpr float min_occupancy = 0.05F;
  const std::array<float, 3> grid_origin{-3.2F, -3.2F, -1.0F};
  std::mt19937 rng(7);

  std::vector<HostLevel> levels;
  for (const auto & spec : test_case.levels) {
    levels.push_back(make_level(
      spec.grid_dims, spec.voxel_size, test_case.num_channels, spec.occupied_fraction,
      test_case.half_features, rng));
    if (test_case.out_of_range_rows) {
      auto & level = levels.back();
      const auto num_voxels =
        static_cast<std::int32_t>(level.features.size() / test_case.num_channels) - 1;
      for (std::size_t cell = 0; cell < level.grid.size(); cell += 3) {
        level.grid[cell] = cell % 2 == 0 ? -5 : num_voxels + 7;
      }
    }
  }
  const auto num_levels = static_cast<std::int32_t>(levels.size());

  // Key points spread past the grid border so that some corners fall outside
  std::uniform_real_distribution<float> xy(-3.6F, 3.6F);
  std::uniform_real_distribution<float> z(-1.2F, 0.8F);
  std::vector<float> key_points;
  for (std::int32_t i = 0; i < num_anchors * test_case.num_points; ++i) {
    if (test_case.first_anchor == FirstAnchor::kFar && i < test_case.num_points) {
      key_points.insert(key_points.end(), {1e30F, -100.0F, 50.0F});
    } else if (test_case.first_anchor == FirstAnchor::kNaN && i < test_case.num_points) {
      key_points.insert(key_points.end(), {std::nanf(""), 0.0F, 0.0F});
    } else {
      key_points.insert(key_points.end(), {xy(rng), xy(rng), z(rng)});
    }
  }
  std::uniform_real_distribution<float> unit(0.0F, 1.0F);
  std::vector<float> weights(
    static_cast<std::size_t>(num_anchors) * num_levels * test_case.num_points *
    test_case.num_groups);
  std::generate(weights.begin(), weights.end(), [&] { return unit(rng); });

  const auto actual =
    test_case.half_features
      ? run_kernel<half>(
          test_case, key_points, weights, levels, grid_origin, num_anchors, min_occupancy)
      : run_kernel<float>(
          test_case, key_points, weights, levels, grid_origin, num_anchors, min_occupancy);
  const auto expected = reference(
    key_points, weights, levels, grid_origin, num_anchors, test_case.num_points,
    test_case.num_groups, test_case.num_channels, min_occupancy);

  // The kernel accumulates in float either way, a 16-bit output only adds its own rounding
  const float tolerance = test_case.half_features ? 2e-3F : 1e-4F;
  ASSERT_EQ(actual.size(), expected.size());
  for (std::size_t index = 0; index < expected.size(); ++index) {
    ASSERT_TRUE(std::isfinite(actual[index])) << "index=" << index;
    EXPECT_NEAR(actual[index], expected[index], tolerance * (1.0F + std::abs(expected[index])))
      << "index=" << index;
  }
  if (test_case.first_anchor != FirstAnchor::kRegular) {
    for (std::int32_t channel = 0; channel < test_case.num_channels; ++channel) {
      EXPECT_EQ(actual[channel], 0.0F) << "channel=" << channel;
    }
  }
}

INSTANTIATE_TEST_SUITE_P(
  Configurations, SparseDeformableAggregationKernelTest,
  ::testing::Values(
    AggregationCase{"TwoLevels", kTwoLevels, 5, 4, 32, false, FirstAnchor::kRegular, false},
    AggregationCase{"TwoLevelsHalf", kTwoLevels, 5, 4, 32, true, FirstAnchor::kRegular, false},
    AggregationCase{"SingleLevel", kOneLevel, 5, 4, 32, false, FirstAnchor::kRegular, false},
    AggregationCase{
      "OneChannelPerGroup", kTwoLevels, 3, 32, 32, false, FirstAnchor::kRegular, false},
    AggregationCase{"SingleGroup", kTwoLevels, 5, 1, 32, false, FirstAnchor::kRegular, false},
    AggregationCase{"EmptyAnchor", kTwoLevels, 5, 4, 32, false, FirstAnchor::kFar, false},
    AggregationCase{"EmptyAnchorHalf", kTwoLevels, 5, 4, 32, true, FirstAnchor::kFar, false},
    AggregationCase{"NaNAnchor", kTwoLevels, 5, 4, 32, false, FirstAnchor::kNaN, false},
    AggregationCase{"OutOfRangeRows", kTwoLevels, 5, 4, 32, false, FirstAnchor::kRegular, true},
    // 3 * 13 * 8 = 312 corner samples and 256 or 512 channels take the strided loops of the block
    AggregationCase{
      "DeploymentShape", kThreeLevels, 13, 8, 256, false, FirstAnchor::kRegular, false},
    AggregationCase{
      "DeploymentShapeWide", kThreeLevels, 13, 8, 512, false, FirstAnchor::kRegular, false},
    AggregationCase{
      "DeploymentShapeHalf", kThreeLevels, 13, 8, 256, true, FirstAnchor::kRegular, false}),
  [](const ::testing::TestParamInfo<AggregationCase> & info) { return info.param.name; });

TEST(SparseDeformableAggregationKernel, NoAnchorsIsANoOp)
{
  SKIP_TEST_IF_CUDA_UNAVAILABLE();

  SparseLevels<float> levels{};
  levels.num_levels = 1;
  EXPECT_EQ(
    sparse_deformable_aggregation_launch<float>(
      nullptr, nullptr, levels, 0, 13, 8, 256, 0.05F, nullptr, nullptr),
    cudaSuccess);
}

}  // namespace
