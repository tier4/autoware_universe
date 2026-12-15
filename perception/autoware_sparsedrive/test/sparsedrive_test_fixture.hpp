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

#ifndef SPARSEDRIVE_TEST_FIXTURE_HPP_
#define SPARSEDRIVE_TEST_FIXTURE_HPP_

#include "autoware/sparsedrive/detection3d/head_config.hpp"
#include "autoware/sparsedrive/lidar/encoder_config.hpp"
#include "autoware/sparsedrive/segmentation3d/head_config.hpp"

#include <autoware/cuda_utils/cuda_gtest_utils.hpp>
#include <autoware/cuda_utils/cuda_unique_ptr.hpp>

#include <cuda_runtime_api.h>
#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace autoware::sparsedrive
{
namespace test
{
using autoware::cuda_utils::CudaUniquePtr;

// Shared config defaults of the encoder and the heads; each test overrides only the fields it
// needs.
struct ConfigParams
{
  std::int64_t cloud_capacity = 8;
  std::vector<std::int64_t> voxels_num = {1, 4, 8};
  std::vector<std::int64_t> pooled_voxels_num_max = {8, 8};
  std::vector<float> point_cloud_range = {-1.0F, -1.0F, -1.0F, 3.0F, 3.0F, 3.0F};
  std::vector<float> voxel_size = {1.0F, 1.0F, 1.0F};
  std::int64_t max_points_per_voxel = 2;
  std::vector<std::string> point_features = {"x", "y", "z", "intensity"};
  std::vector<std::string> segmentation_class_names = {"noise", "car"};
  std::vector<std::uint8_t> segmentation_class_ids = {0, 1};
  std::vector<std::string> serialization_orders = {"z", "z-trans"};
  std::vector<std::int64_t> pooling_strides = {2, 2};
  std::vector<std::int64_t> enc_channels = {8, 16, 32};
  std::vector<std::int64_t> patch_sizes = {4, 4, 4};
  std::vector<std::int64_t> palette = {0, 0, 0, 255, 0, 0};
  std::vector<std::string> filter_classes = {};
  std::string filter_output_format = "xyzi";
  bool filter_apply_to_segmentation = false;
  std::string source_reconstruction = "partial";
  std::vector<std::int64_t> dec_depths = {0, 0};
  std::vector<std::string> detection_class_names = {"CAR", "PEDESTRIAN"};
  std::vector<float> distance_bin_upper_limits = {10.0F, 20.0F};
  std::vector<float> detection_score_thresholds = {0.1F, 0.2F, 0.3F, 0.4F};
  // Sparse4D detection head
  std::int64_t num_anchor = 8;
  std::int64_t num_temp_instances = 4;
  std::int64_t embed_dims = 16;
  float default_time_interval = 0.1F;
  float min_time_interval = 0.05F;
  float max_time_interval = 2.0F;
  float track_birth_score = 0.2F;
};

// Host reimplementation of the device-side serialized (Morton / Z-order) encoding. `transposed`
// selects the "z-trans" order, which swaps the x and y planes.
inline std::int64_t serialize_coord(
  const std::int64_t x, const std::int64_t y, const std::int64_t z, const std::int32_t depth,
  const bool transposed)
{
  std::int64_t code = 0;
  for (std::int32_t bit = 0; bit < depth; ++bit) {
    const std::int64_t mask = 1LL << bit;
    code |= (((transposed ? y : x) & mask) << (2 * bit + 2));
    code |= (((transposed ? x : y) & mask) << (2 * bit + 1));
    code |= ((z & mask) << (2 * bit));
  }
  return code;
}

inline lidar::EncoderConfig make_encoder_config(const ConfigParams & params = {})
{
  return lidar::EncoderConfig(
    params.cloud_capacity, params.voxels_num, params.pooled_voxels_num_max,
    params.point_cloud_range, params.voxel_size, params.max_points_per_voxel, params.point_features,
    params.serialization_orders, params.pooling_strides, params.enc_channels, params.patch_sizes);
}

inline segmentation3d::HeadConfig make_segmentation_config(const ConfigParams & params = {})
{
  const auto encoder = make_encoder_config(params);
  return segmentation3d::HeadConfig(
    params.segmentation_class_names, params.segmentation_class_ids, params.palette,
    params.filter_classes, params.filter_output_format, params.filter_apply_to_segmentation,
    params.source_reconstruction, params.dec_depths, encoder.pooling_strides_.size(),
    encoder.cloud_capacity_, encoder.max_num_voxels_);
}

inline detection3d::HeadConfig make_detection_config(const ConfigParams & params = {})
{
  return detection3d::HeadConfig(
    params.detection_class_names, params.distance_bin_upper_limits,
    params.detection_score_thresholds, params.num_anchor, params.num_temp_instances,
    params.embed_dims, params.default_time_interval, params.min_time_interval,
    params.max_time_interval, params.track_birth_score);
}

// Base fixture for all autoware_sparsedrive CUDA unit tests: owns a CUDA stream and the
// device-buffer / host<->device copy operations shared across kernels.
// Inherits cuda_utils::CudaTest so the suite is skipped when CUDA is unavailable.
class SparseDriveCudaTest : public autoware::cuda_utils::CudaTest
{
protected:
  void SetUp() override
  {
    SKIP_TEST_IF_CUDA_UNAVAILABLE();  // returns before stream creation when no CUDA
    ASSERT_EQ(cudaStreamCreate(&stream_), cudaSuccess);
  }

  void TearDown() override
  {
    if (stream_ != nullptr) {
      EXPECT_EQ(cudaStreamDestroy(stream_), cudaSuccess);
    }
  }

  // Allocate a device buffer of `count` elements. Delegates to cuda_utils::make_unique,
  // which owns its own error checking, so no assertion is added here.
  template <typename T>
  CudaUniquePtr<T[]> make_device_buffer(const std::size_t count)
  {
    return autoware::cuda_utils::make_unique<T[]>(count);
  }

  // Host<->device copies. No assertion: cudaMemcpy correctness is covered by the
  // cuda_utils package, per review discussion.
  template <typename T>
  void copy_to_device(T * device, const std::vector<T> & host)
  {
    cudaMemcpy(device, host.data(), host.size() * sizeof(T), cudaMemcpyHostToDevice);
  }

  template <typename T>
  std::vector<T> copy_to_host(const T * device, const std::size_t count)
  {
    std::vector<T> host(count);
    cudaMemcpy(host.data(), device, count * sizeof(T), cudaMemcpyDeviceToHost);
    return host;
  }

  cudaStream_t stream_{nullptr};
};

}  // namespace test
}  // namespace autoware::sparsedrive

#endif  // SPARSEDRIVE_TEST_FIXTURE_HPP_
