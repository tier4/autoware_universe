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

#ifndef AUTOWARE__SPARSEDRIVE__LIDAR__ENCODER_CONFIG_HPP_
#define AUTOWARE__SPARSEDRIVE__LIDAR__ENCODER_CONFIG_HPP_

#include "autoware/sparsedrive/lidar/point_feature_kernel.hpp"

#include <cuda_runtime_api.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace autoware::sparsedrive::lidar
{

// The attention-window padding rule, shared by EncoderConfig::padded_voxel_count and
// fill_patch_order_kernel.
__host__ __device__ constexpr std::int64_t round_up_to_multiple(
  const std::int64_t value, const std::int64_t multiple)
{
  return (value + multiple - 1) / multiple * multiple;
}

/// Layout of the PTv3 lidar encoder: the voxel grid, the serialization and the pooling stages of
/// the graph and the capacity of one lidar frame.
class EncoderConfig
{
public:
  EncoderConfig(
    const std::int64_t cloud_capacity, const std::vector<std::int64_t> & voxels_num,
    const std::vector<std::int64_t> & pooled_voxels_num_max,
    const std::vector<float> & point_cloud_range, const std::vector<float> & voxel_size,
    const std::int64_t max_points_per_voxel, const std::vector<std::string> & point_features,
    const std::vector<std::string> & serialization_orders,
    const std::vector<std::int64_t> & pooling_strides,
    const std::vector<std::int64_t> & enc_channels, const std::vector<std::int64_t> & patch_sizes)
  {
    if (cloud_capacity <= 0) {
      throw std::runtime_error("cloud_capacity must be positive.");
    }
    cloud_capacity_ = cloud_capacity;

    if (voxels_num.size() != 3) {
      throw std::runtime_error("voxels_num must contain 3 elements [min, opt, max].");
    }
    if (point_cloud_range.size() != 6) {
      throw std::runtime_error("point_cloud_range must contain 6 elements.");
    }
    if (voxel_size.size() != 3) {
      throw std::runtime_error("voxel_size must contain 3 elements.");
    }
    min_num_voxels_ = voxels_num[0];
    max_num_voxels_ = voxels_num[2];
    voxels_num_[0] = voxels_num[0];
    voxels_num_[1] = voxels_num[1];
    voxels_num_[2] = voxels_num[2];

    min_x_range_ = point_cloud_range[0];
    min_y_range_ = point_cloud_range[1];
    min_z_range_ = point_cloud_range[2];
    max_x_range_ = point_cloud_range[3];
    max_y_range_ = point_cloud_range[4];
    max_z_range_ = point_cloud_range[5];

    voxel_x_size_ = voxel_size[0];
    voxel_y_size_ = voxel_size[1];
    voxel_z_size_ = voxel_size[2];

    if (max_points_per_voxel <= 0) {
      throw std::runtime_error("max_points_per_voxel must be positive.");
    }
    max_points_per_voxel_ = max_points_per_voxel;
    num_point_feature_size_ = validate_point_features(point_features);

    // Cells per axis of the training voxelizer grid: cells count from the lower range border and
    // the range holds round(extent / size) of them, the crop drops the rows past the last one.
    // Point coordinates use floor instead (see grid_coord) to select the containing cell.
    const auto grid_cells = [](const float min_range, const float max_range, const float size) {
      return static_cast<std::int64_t>(std::lround((max_range - min_range) / size));
    };
    grid_x_size_ = grid_cells(min_x_range_, max_x_range_, voxel_x_size_);
    grid_y_size_ = grid_cells(min_y_range_, max_y_range_, voxel_y_size_);
    grid_z_size_ = grid_cells(min_z_range_, max_z_range_, voxel_z_size_);
    const auto max_grid_size = std::max({grid_x_size_, grid_y_size_, grid_z_size_});
    serialization_depth_ =
      static_cast<std::int32_t>(std::ceil(std::log2(static_cast<float>(max_grid_size))));
    auto max_voxels_depth =
      static_cast<std::int32_t>(std::ceil(std::log2(static_cast<float>(max_num_voxels_))));
    if (serialization_depth_ * 3 + max_voxels_depth >= 64) {
      throw std::runtime_error("Serialization depth is too large");
    }

    serialization_orders_ = validate_serialization_orders(serialization_orders);
    pooling_strides_ = validate_pooling_strides(pooling_strides);
    pooled_voxels_num_max_ = validate_pooled_voxels_num_max(
      pooled_voxels_num_max, max_num_voxels_, pooling_strides_.size());
    enc_channels_ = validate_enc_channels(enc_channels, pooling_strides_.size() + 1);
    patch_sizes_ = validate_patch_sizes(patch_sizes, pooling_strides_.size() + 1);
  }

  // The point layout the encoder reads: one lidar frame, the features
  // generate_point_features_launch writes.
  static std::int64_t validate_point_features(const std::vector<std::string> & point_features)
  {
    if (point_features != std::vector<std::string>{"x", "y", "z", "intensity"}) {
      throw std::runtime_error("point_features must be ['x', 'y', 'z', 'intensity'].");
    }
    return num_point_features;
  }

  static std::vector<std::string> validate_serialization_orders(
    const std::vector<std::string> & serialization_orders)
  {
    if (serialization_orders.empty()) {
      throw std::runtime_error("serialization_orders must not be empty.");
    }
    if (
      serialization_orders.size() != 2 || serialization_orders[0] != "z" ||
      serialization_orders[1] != "z-trans") {
      throw std::runtime_error(
        "The current PTv3 preprocessing path supports serialization_orders: ['z', 'z-trans'].");
    }
    return serialization_orders;
  }

  static std::vector<std::int64_t> validate_pooling_strides(
    const std::vector<std::int64_t> & pooling_strides)
  {
    if (pooling_strides.empty()) {
      throw std::runtime_error("pooling_strides must not be empty.");
    }
    for (const auto stride : pooling_strides) {
      if (stride < 1 || (stride & (stride - 1)) != 0) {
        throw std::runtime_error("Each pooling stride must be a positive power of two.");
      }
    }
    return pooling_strides;
  }

  static std::vector<std::int64_t> validate_enc_channels(
    const std::vector<std::int64_t> & enc_channels, const std::size_t expected_size)
  {
    if (enc_channels.size() != expected_size) {
      throw std::runtime_error(
        "enc_channels must contain one entry per encoder stage (pooling_strides size + 1 = " +
        std::to_string(expected_size) + "), got " + std::to_string(enc_channels.size()) + ".");
    }
    for (const auto channels : enc_channels) {
      if (channels < 1) {
        throw std::runtime_error("Each enc_channels entry must be positive.");
      }
    }
    return enc_channels;
  }

  static std::vector<std::int64_t> validate_patch_sizes(
    const std::vector<std::int64_t> & patch_sizes, const std::size_t expected_size)
  {
    if (patch_sizes.size() != expected_size) {
      throw std::runtime_error(
        "patch_sizes must contain one entry per encoder stage (pooling_strides size + 1 = " +
        std::to_string(expected_size) + "), got " + std::to_string(patch_sizes.size()) + ".");
    }
    for (const auto patch_size : patch_sizes) {
      if (patch_size < 1) {
        throw std::runtime_error("Each patch_sizes entry must be positive.");
      }
    }
    return patch_sizes;
  }

  // Extent of a stage's patch_order input for `count` voxels: rounded up to whole windows.
  [[nodiscard]] std::int64_t padded_voxel_count(
    const std::int64_t count, const std::size_t stage_index) const
  {
    return round_up_to_multiple(count, patch_sizes_[stage_index]);
  }

  // One entry per pooled stage, positive and non-increasing from the input level's maximum.
  static std::vector<std::int64_t> validate_pooled_voxels_num_max(
    const std::vector<std::int64_t> & pooled_voxels_num_max, const std::int64_t max_num_voxels,
    const std::size_t num_pooling_stages)
  {
    if (pooled_voxels_num_max.size() != num_pooling_stages) {
      throw std::runtime_error(
        "pooled_voxels_num_max must contain one entry per pooling stage (pooling_strides size = " +
        std::to_string(num_pooling_stages) + "), got " +
        std::to_string(pooled_voxels_num_max.size()) + ".");
    }
    auto previous = max_num_voxels;
    for (const auto max : pooled_voxels_num_max) {
      if (max < 1 || max > previous) {
        throw std::runtime_error(
          "Each pooled_voxels_num_max entry must be positive and at most the previous stage's "
          "maximum (" +
          std::to_string(previous) + "), got " + std::to_string(max) + ".");
      }
      previous = max;
    }
    return pooled_voxels_num_max;
  }

  // Voxel-count bound of one encoder stage: the smaller of its configured maximum (voxels_num[2],
  // then pooled_voxels_num_max) and its grid cell count. Sizes buffers and profiles.
  [[nodiscard]] std::int64_t stage_voxel_capacity(const std::size_t stage_index) const
  {
    std::int64_t cumulative_depth = 0;
    for (std::size_t stage = 0; stage < stage_index; ++stage) {
      for (auto value = pooling_strides_[stage]; value > 1; value >>= 1) {
        ++cumulative_depth;
      }
    }
    const auto ceil_shift = [cumulative_depth](const std::int64_t size) {
      return (size + (std::int64_t{1} << cumulative_depth) - 1) >> cumulative_depth;
    };
    const auto grid_cells =
      ceil_shift(grid_x_size_) * ceil_shift(grid_y_size_) * ceil_shift(grid_z_size_);
    const auto configured_max =
      stage_index == 0 ? max_num_voxels_ : pooled_voxels_num_max_.at(stage_index - 1);
    return std::min(configured_max, grid_cells);
  }

  // [min, opt, max] TensorRT profile of one encoder stage: voxels_num for the input level; pooled
  // levels use min 1, opt halved per stage, and the stage capacity as max.
  [[nodiscard]] std::array<std::int64_t, 3> stage_profile_counts(
    const std::size_t stage_index) const
  {
    const std::int64_t max_count = stage_voxel_capacity(stage_index);
    const std::int64_t min_count =
      std::min(stage_index == 0 ? min_num_voxels_ : std::int64_t{1}, max_count);
    const std::int64_t opt_count = std::clamp(voxels_num_[1] >> stage_index, min_count, max_count);
    return {min_count, opt_count, max_count};
  }

  // stage_profile_counts padded to whole attention windows: the profile of a level's patch_order.
  [[nodiscard]] std::array<std::int64_t, 3> padded_stage_profile_counts(
    const std::size_t stage_index) const
  {
    const auto counts = stage_profile_counts(stage_index);
    return {
      padded_voxel_count(counts[0], stage_index), padded_voxel_count(counts[1], stage_index),
      padded_voxel_count(counts[2], stage_index)};
  }

  // CUDA parameters
  const std::uint32_t threads_per_block_{256};  // threads number for a block

  // Preprocess parameters
  std::int32_t serialization_depth_{};

  // Encoder graph
  std::vector<std::string> serialization_orders_;
  std::vector<std::int64_t> pooling_strides_;
  std::vector<std::int64_t> enc_channels_;  // per encoder stage, finest to deepest
  std::vector<std::int64_t> patch_sizes_;   // attention window per encoder stage, finest to deepest

  std::int64_t cloud_capacity_{};  // capacity of one lidar frame
  std::int64_t min_num_voxels_{};
  std::int64_t max_num_voxels_{};
  std::int64_t max_points_per_voxel_{};    // padded voxel slots, matches the training voxelizer
  std::int64_t num_point_feature_size_{};  // x, y, z and intensity

  // Pointcloud range in meters
  float min_x_range_{};
  float max_x_range_{};
  float min_y_range_{};
  float max_y_range_{};
  float min_z_range_{};
  float max_z_range_{};

  // Voxel size in meters
  float voxel_x_size_{};
  float voxel_y_size_{};
  float voxel_z_size_{};

  // Grid size (cells the device grid mapping can emit, see the constructor)
  std::int64_t grid_x_size_{};
  std::int64_t grid_y_size_{};
  std::int64_t grid_z_size_{};

  ///// RUNTIME DIMENSIONS /////
  std::array<std::int64_t, 3> voxels_num_{};
  std::vector<std::int64_t> pooled_voxels_num_max_;  // one per pooling stage
};

}  // namespace autoware::sparsedrive::lidar

#endif  // AUTOWARE__SPARSEDRIVE__LIDAR__ENCODER_CONFIG_HPP_
