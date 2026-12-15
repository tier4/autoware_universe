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
#include "autoware/sparsedrive/lidar/preprocess_kernel.hpp"

#include "autoware/sparsedrive/lidar/encoder_config.hpp"
#include "autoware/sparsedrive/lidar/point_type.hpp"
#include "sparsedrive_test_fixture.hpp"

#include <autoware/cuda_utils/cuda_unique_ptr.hpp>

#include <cuda_runtime_api.h>
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace autoware::sparsedrive::lidar
{
namespace test
{
using namespace autoware::sparsedrive::test;  // NOLINT

// Input rows (x, y, z, intensity) of one lidar frame.
constexpr std::size_t kNumFeatures = 4;
static const float kNaN = std::numeric_limits<float>::quiet_NaN();

class PreprocessKernelTest : public SparseDriveCudaTest
{
protected:
  // The message points of a frame, and their input rows below.
  static inline const std::vector<CloudPointTypeXYZI> kSourcePoints{
    {0.10F, 0.20F, 0.30F, 1.5F},
    {0.80F, 0.20F, 0.30F, 2.5F},  // Same voxel as the previous point.
    {1.10F, 1.20F, 1.30F, 3.5F},
    {4.00F, 0.00F, 0.00F, 4.5F},  // Out of range.
    {-1.00F, -1.00F, -1.00F, 5.5F},
    {kNaN, kNaN, kNaN, 6.5F},  // A NaN coordinate fails the range test.
    {2.10F, 2.20F, 2.30F, 7.5F},
  };

  static std::vector<float> to_rows(const std::vector<CloudPointTypeXYZI> & points)
  {
    std::vector<float> rows;
    for (const auto & point : points) {
      rows.insert(rows.end(), {point.x, point.y, point.z, point.intensity});
    }
    return rows;
  }

  struct GenerateVoxelsResult
  {
    CudaUniquePtr<float[]> voxels_d;
    CudaUniquePtr<std::int32_t[]> num_points_per_voxel_d;
    CudaUniquePtr<std::int32_t[]> voxel_coords_d;
    CudaUniquePtr<std::int64_t[]> serialized_code_d;
    CudaUniquePtr<std::int64_t[]> inverse_map_d;
    std::size_t num_cropped_points{};
    std::size_t num_voxels{};
  };

  void TearDown() override
  {
    preprocess_.reset();
    SparseDriveCudaTest::TearDown();
  }

  void initialize_preprocess(const ConfigParams & params)
  {
    config_.emplace(make_encoder_config(params));
    preprocess_ = std::make_unique<PreprocessCuda>(*config_, stream_);
  }

  void expect_float_vector_eq(
    const std::vector<float> & actual, const std::vector<float> & expected) const
  {
    ASSERT_EQ(actual.size(), expected.size());
    for (std::size_t i = 0; i < expected.size(); ++i) {
      EXPECT_FLOAT_EQ(actual[i], expected[i]) << "at index " << i;
    }
  }

  void expect_point_eq(const CloudPointTypeXYZI & actual, const CloudPointTypeXYZI & expected) const
  {
    EXPECT_FLOAT_EQ(actual.x, expected.x);
    EXPECT_FLOAT_EQ(actual.y, expected.y);
    EXPECT_FLOAT_EQ(actual.z, expected.z);
    EXPECT_FLOAT_EQ(actual.intensity, expected.intensity);
  }

  GenerateVoxelsResult run_generate_voxels(const std::vector<float> & host_points)
  {
    return run_generate_voxels(ConfigParams{}, host_points);
  }

  GenerateVoxelsResult run_generate_voxels(
    const ConfigParams & params, const std::vector<float> & host_points)
  {
    initialize_preprocess(params);
    const auto & config = *config_;
    const auto num_features = static_cast<std::size_t>(config.num_point_feature_size_);
    const auto num_points = host_points.size() / num_features;
    auto input_points_d = make_device_buffer<float>(host_points.size());
    copy_to_device(input_points_d.get(), host_points);

    GenerateVoxelsResult result;
    result.voxels_d = make_device_buffer<float>(
      config.max_num_voxels_ * config.max_points_per_voxel_ * num_features);
    result.num_points_per_voxel_d = make_device_buffer<std::int32_t>(config.max_num_voxels_);
    result.voxel_coords_d = make_device_buffer<std::int32_t>(config.max_num_voxels_ * 3);
    result.serialized_code_d = make_device_buffer<std::int64_t>(config.max_num_voxels_ * 2);
    result.inverse_map_d = make_device_buffer<std::int64_t>(config.cloud_capacity_);

    result.num_voxels = preprocess_->generate_voxels(
      input_points_d.get(), num_points, result.voxels_d.get(), result.num_points_per_voxel_d.get(),
      result.voxel_coords_d.get(), result.serialized_code_d.get(), result.inverse_map_d.get(),
      &result.num_cropped_points);
    EXPECT_EQ(cudaStreamSynchronize(stream_), cudaSuccess);
    return result;
  }

  /// The original point index of the source point of every retained voxel.
  std::vector<std::uint32_t> voxel_sources(const GenerateVoxelsResult & result)
  {
    const auto mapping = preprocess_->voxel_point_mapping();
    const auto retained =
      std::min(result.num_voxels, static_cast<std::size_t>(config_->max_num_voxels_));
    const auto starts = copy_to_host(mapping.voxel_starts, retained);
    const auto sorted = copy_to_host(mapping.sorted_point_indices, result.num_cropped_points);
    std::vector<std::uint32_t> sources;
    for (const auto start : starts) {
      sources.push_back(sorted[start]);
    }
    return sources;
  }

  // Returns the (x, y, z, intensity) row of one padded voxel slot.
  static std::vector<float> voxel_slot(
    const std::vector<float> & voxels, const std::size_t voxel_idx, const std::size_t slot,
    const std::size_t max_points_per_voxel)
  {
    const auto begin = (voxel_idx * max_points_per_voxel + slot) * kNumFeatures;
    return std::vector<float>(voxels.begin() + begin, voxels.begin() + begin + kNumFeatures);
  }

  std::optional<lidar::EncoderConfig> config_;
  std::unique_ptr<PreprocessCuda> preprocess_;
};

TEST_F(PreprocessKernelTest, CropDropsOutOfRangeAndNaNPoints)
{
  const auto result = run_generate_voxels(to_rows(kSourcePoints));
  EXPECT_EQ(result.num_cropped_points, 5U);
  EXPECT_EQ(result.num_voxels, 4U);

  const auto crop_mask = copy_to_host(preprocess_->crop_mask(), kSourcePoints.size());
  const auto crop_indices = copy_to_host(preprocess_->crop_indices(), kSourcePoints.size());
  EXPECT_EQ(crop_mask, (std::vector<std::uint32_t>{1, 1, 1, 0, 1, 0, 1}));
  EXPECT_EQ(crop_indices, (std::vector<std::uint32_t>{1, 2, 3, 3, 4, 4, 5}));
}

TEST_F(PreprocessKernelTest, CroppedFeaturesKeepTheInputOrder)
{
  const auto result = run_generate_voxels(to_rows(kSourcePoints));
  ASSERT_EQ(result.num_cropped_points, 5U);

  const auto cropped_features =
    copy_to_host(preprocess_->cropped_features(), result.num_cropped_points * kNumFeatures);
  const std::vector<float> expected_cropped_features{
    0.10F,  0.20F,  0.30F,  1.5F,  //
    0.80F,  0.20F,  0.30F,  2.5F,  //
    1.10F,  1.20F,  1.30F,  3.5F,  //
    -1.00F, -1.00F, -1.00F, 5.5F,  //
    2.10F,  2.20F,  2.30F,  7.5F,  //
  };
  expect_float_vector_eq(cropped_features, expected_cropped_features);
}

TEST_F(PreprocessKernelTest, ExtractCroppedSourcePointsCompactsInRangePoints)
{
  const auto result = run_generate_voxels(to_rows(kSourcePoints));
  ASSERT_EQ(result.num_cropped_points, 5U);

  auto source_points_d = make_device_buffer<CloudPointTypeXYZI>(kSourcePoints.size());
  copy_to_device(source_points_d.get(), kSourcePoints);
  auto cropped_source_points_d = make_device_buffer<CloudPointTypeXYZI>(config_->cloud_capacity_);
  preprocess_->extract_cropped_source_points(
    source_points_d.get(), CloudFormat::XYZI, kSourcePoints.size(), cropped_source_points_d.get());
  EXPECT_EQ(cudaStreamSynchronize(stream_), cudaSuccess);

  const auto cropped_source_points =
    copy_to_host(cropped_source_points_d.get(), result.num_cropped_points);
  expect_point_eq(cropped_source_points[0], kSourcePoints[0]);
  expect_point_eq(cropped_source_points[1], kSourcePoints[1]);
  expect_point_eq(cropped_source_points[2], kSourcePoints[2]);
  expect_point_eq(cropped_source_points[3], kSourcePoints[4]);
  expect_point_eq(cropped_source_points[4], kSourcePoints[6]);
}

TEST_F(PreprocessKernelTest, InverseMapCoversCroppedPoints)
{
  const auto result = run_generate_voxels(to_rows(kSourcePoints));
  EXPECT_EQ(result.num_cropped_points, 5U);
  EXPECT_EQ(result.num_voxels, 4U);

  const auto inverse_map = copy_to_host(result.inverse_map_d.get(), result.num_cropped_points);
  EXPECT_EQ(inverse_map[0], inverse_map[1]);
  EXPECT_NE(inverse_map[0], inverse_map[2]);
  EXPECT_NE(inverse_map[0], inverse_map[3]);
  EXPECT_NE(inverse_map[2], inverse_map[3]);
  EXPECT_NE(inverse_map[3], inverse_map[4]);
  EXPECT_TRUE(std::all_of(inverse_map.begin(), inverse_map.end(), [&result](const auto value) {
    return value >= 0 && static_cast<std::size_t>(value) < result.num_voxels;
  }));
}

// The voxel shared by two points holds both rows in cropped order, every other voxel holds its
// single row in slot 0 with zero padding behind it.
TEST_F(PreprocessKernelTest, PaddedVoxelsHoldPointsInCroppedOrder)
{
  const auto result = run_generate_voxels(to_rows(kSourcePoints));
  ASSERT_EQ(result.num_voxels, 4U);
  const auto max_points_per_voxel = static_cast<std::size_t>(config_->max_points_per_voxel_);
  ASSERT_EQ(max_points_per_voxel, 2U);

  const auto voxels =
    copy_to_host(result.voxels_d.get(), result.num_voxels * max_points_per_voxel * kNumFeatures);
  const auto num_points_per_voxel =
    copy_to_host(result.num_points_per_voxel_d.get(), result.num_voxels);
  const auto inverse_map = copy_to_host(result.inverse_map_d.get(), result.num_cropped_points);

  const auto shared_voxel = static_cast<std::size_t>(inverse_map[0]);
  EXPECT_EQ(num_points_per_voxel[shared_voxel], 2);
  expect_float_vector_eq(
    voxel_slot(voxels, shared_voxel, 0, max_points_per_voxel), {0.10F, 0.20F, 0.30F, 1.5F});
  expect_float_vector_eq(
    voxel_slot(voxels, shared_voxel, 1, max_points_per_voxel), {0.80F, 0.20F, 0.30F, 2.5F});

  const std::vector<std::vector<float>> single_rows{
    {1.10F, 1.20F, 1.30F, 3.5F},
    {-1.00F, -1.00F, -1.00F, 5.5F},
    {2.10F, 2.20F, 2.30F, 7.5F},
  };
  for (std::size_t voxel_idx = 0; voxel_idx < result.num_voxels; ++voxel_idx) {
    if (voxel_idx == shared_voxel) {
      continue;
    }
    EXPECT_EQ(num_points_per_voxel[voxel_idx], 1) << "voxel " << voxel_idx;
    const auto first = voxel_slot(voxels, voxel_idx, 0, max_points_per_voxel);
    EXPECT_NE(std::find(single_rows.begin(), single_rows.end(), first), single_rows.end())
      << "voxel " << voxel_idx;
    expect_float_vector_eq(
      voxel_slot(voxels, voxel_idx, 1, max_points_per_voxel), {0.0F, 0.0F, 0.0F, 0.0F});
  }
}

// A voxel with more points than slots keeps its first points and reports the saturated count,
// like the training-time voxelizer.
TEST_F(PreprocessKernelTest, PaddedVoxelsSaturateAtMaxPointsPerVoxel)
{
  ConfigParams params;
  params.max_points_per_voxel = 2;
  const std::vector<float> host_points{
    0.10F, 0.10F, 0.10F, 1.0F,  //
    0.20F, 0.20F, 0.20F, 2.0F,  // Same voxel.
    1.50F, 1.50F, 1.50F, 3.0F,  // Another voxel.
    0.90F, 0.90F, 0.90F, 5.0F,  // First voxel, beyond the two slots.
  };

  const auto result = run_generate_voxels(params, host_points);
  ASSERT_EQ(result.num_cropped_points, 4U);
  ASSERT_EQ(result.num_voxels, 2U);

  const auto inverse_map = copy_to_host(result.inverse_map_d.get(), result.num_cropped_points);
  const auto crowded_voxel = static_cast<std::size_t>(inverse_map[0]);
  EXPECT_EQ(inverse_map[3], inverse_map[0]);
  const auto num_points_per_voxel =
    copy_to_host(result.num_points_per_voxel_d.get(), result.num_voxels);
  EXPECT_EQ(num_points_per_voxel[crowded_voxel], 2);
  EXPECT_EQ(num_points_per_voxel[1 - crowded_voxel], 1);

  const auto voxels = copy_to_host(result.voxels_d.get(), result.num_voxels * 2 * kNumFeatures);
  expect_float_vector_eq(voxel_slot(voxels, crowded_voxel, 0, 2), {0.10F, 0.10F, 0.10F, 1.0F});
  expect_float_vector_eq(voxel_slot(voxels, crowded_voxel, 1, 2), {0.20F, 0.20F, 0.20F, 2.0F});
}

// The source point of a voxel is its first point by original index, despite cropping, sorting and
// saturation.
TEST_F(PreprocessKernelTest, VoxelMappingPreservesOriginalPointIndices)
{
  ConfigParams params;
  params.source_reconstruction = "none";
  params.max_points_per_voxel = 1;
  auto points = kSourcePoints;
  points.push_back({0.5F, 0.2F, 0.3F, 8.5F});  // The shared voxel once more.

  for (const std::int64_t voxel_limit : {8, 2}) {
    params.voxels_num = {1, 2, voxel_limit};
    params.pooled_voxels_num_max = {voxel_limit, voxel_limit};
    const auto result = run_generate_voxels(params, to_rows(points));
    const auto retained = std::min(result.num_voxels, static_cast<std::size_t>(voxel_limit));
    const auto sources = voxel_sources(result);
    const auto inverse = copy_to_host(result.inverse_map_d.get(), result.num_cropped_points);
    const auto voxels = copy_to_host(result.voxels_d.get(), retained * kNumFeatures);
    ASSERT_EQ(result.num_voxels, 4U);
    // Cropped order: original indices 0, 1, 2, 4, 6 and 7.
    const std::vector<std::uint32_t> expected_sources{0, 0, 2, 4, 6, 0};
    for (std::size_t i = 0; i < inverse.size(); ++i) {
      const auto voxel = static_cast<std::size_t>(inverse[i]);
      if (voxel >= retained) continue;
      EXPECT_EQ(sources[voxel], expected_sources[i]);
      EXPECT_FLOAT_EQ(voxels[voxel * kNumFeatures], points[sources[voxel]].x);
    }
  }
}

TEST_F(PreprocessKernelTest, VoxelCoordsMatchTheOccupiedCells)
{
  const auto result = run_generate_voxels(to_rows(kSourcePoints));
  EXPECT_EQ(result.num_voxels, 4U);

  const auto voxel_coords = copy_to_host(result.voxel_coords_d.get(), result.num_voxels * 3);
  for (std::size_t voxel_idx = 0; voxel_idx < result.num_voxels; ++voxel_idx) {
    const auto x = voxel_coords[voxel_idx * 3 + 0];
    const auto y = voxel_coords[voxel_idx * 3 + 1];
    const auto z = voxel_coords[voxel_idx * 3 + 2];
    EXPECT_TRUE(
      (x == 0 && y == 0 && z == 0) || (x == 1 && y == 1 && z == 1) ||
      (x == 2 && y == 2 && z == 2) || (x == 3 && y == 3 && z == 3));
  }
}

TEST_F(PreprocessKernelTest, CroppedVoxelCoordsStayInsideGridBounds)
{
  ConfigParams params;
  params.point_cloud_range = {0.0F, 0.0F, 0.0F, 4.0F, 4.0F, 4.0F};
  const std::vector<float> host_points{
    0.000F,  0.000F, 0.000F, 1.0F,  //
    3.999F,  3.999F, 3.999F, 2.0F,  //
    4.000F,  0.000F, 0.000F, 3.0F,  //
    0.000F,  4.000F, 0.000F, 4.0F,  //
    0.000F,  0.000F, 4.000F, 5.0F,  //
    -0.001F, 0.000F, 0.000F, 6.0F,  //
  };

  const auto result = run_generate_voxels(params, host_points);
  EXPECT_EQ(result.num_cropped_points, 2U);
  EXPECT_EQ(result.num_voxels, 2U);

  const auto crop_mask = copy_to_host(preprocess_->crop_mask(), host_points.size() / kNumFeatures);
  EXPECT_EQ(crop_mask, (std::vector<std::uint32_t>{1, 1, 0, 0, 0, 0}));

  const auto & config = *config_;
  const auto voxel_coords = copy_to_host(result.voxel_coords_d.get(), result.num_voxels * 3);
  for (std::size_t voxel_idx = 0; voxel_idx < result.num_voxels; ++voxel_idx) {
    const auto x = voxel_coords[voxel_idx * 3 + 0];
    const auto y = voxel_coords[voxel_idx * 3 + 1];
    const auto z = voxel_coords[voxel_idx * 3 + 2];
    EXPECT_GE(x, 0);
    EXPECT_GE(y, 0);
    EXPECT_GE(z, 0);
    EXPECT_LT(x, config.grid_x_size_);
    EXPECT_LT(y, config.grid_y_size_);
    EXPECT_LT(z, config.grid_z_size_);
  }
}

// generate_serialized_pooling_metadata requires the order-0 serialized-code ordering produced by
// generate_voxels; this pins that postcondition down at its source.
TEST_F(PreprocessKernelTest, VoxelsAreOrderedByOrder0SerializedCode)
{
  ConfigParams params;
  params.cloud_capacity = 64;
  params.voxels_num = {1, 32, 64};
  params.point_cloud_range = {0.0F, 0.0F, 0.0F, 8.0F, 8.0F, 8.0F};
  params.voxel_size = {1.0F, 1.0F, 1.0F};

  // Scrambled relative to the serialization curve, with one duplicated voxel, so that neither
  // input order nor deduplication can accidentally satisfy the assertions below.
  const std::vector<float> host_points{
    7.5F, 7.5F, 7.5F, 1.0F,  //
    0.5F, 0.5F, 0.5F, 2.0F,  //
    3.5F, 1.5F, 0.5F, 3.0F,  //
    0.5F, 6.5F, 2.5F, 4.0F,  //
    3.5F, 1.5F, 0.5F, 5.0F,  //
    6.5F, 0.5F, 4.5F, 6.0F,  //
  };

  const auto result = run_generate_voxels(params, host_points);
  ASSERT_EQ(result.num_cropped_points, 6U);
  ASSERT_EQ(result.num_voxels, 5U);

  const auto depth = config_->serialization_depth_;
  const auto voxel_coords = copy_to_host(result.voxel_coords_d.get(), result.num_voxels * 3);
  const auto serialized_code = copy_to_host(result.serialized_code_d.get(), result.num_voxels * 2);

  for (std::size_t voxel_idx = 1; voxel_idx < result.num_voxels; ++voxel_idx) {
    EXPECT_LT(serialized_code[voxel_idx - 1], serialized_code[voxel_idx]) << "voxel " << voxel_idx;
  }
  for (std::size_t voxel_idx = 0; voxel_idx < result.num_voxels; ++voxel_idx) {
    const std::int64_t x = voxel_coords[voxel_idx * 3 + 0];
    const std::int64_t y = voxel_coords[voxel_idx * 3 + 1];
    const std::int64_t z = voxel_coords[voxel_idx * 3 + 2];
    EXPECT_EQ(serialized_code[voxel_idx], serialize_coord(x, y, z, depth, false));
    EXPECT_EQ(
      serialized_code[result.num_voxels + voxel_idx], serialize_coord(x, y, z, depth, true));
  }
}

// Cells count from the lower range border as in the training voxelizer: with the border at 0.5,
// the points at 0.6 and 1.4 share the first cell and 16.4 falls into the last of 16.
TEST_F(PreprocessKernelTest, UnalignedRangeCountsCellsFromTheLowerBorder)
{
  ConfigParams params;
  params.cloud_capacity = 64;
  params.voxels_num = {1, 32, 64};
  params.point_cloud_range = {0.5F, 0.5F, 0.5F, 16.5F, 16.5F, 16.5F};
  params.voxel_size = {1.0F, 1.0F, 1.0F};
  const std::vector<float> host_points{
    0.6F,  0.6F,  0.6F,  1.0F,  // grid coord (0, 0, 0)
    1.4F,  1.4F,  1.4F,  1.0F,  // grid coord (0, 0, 0)
    16.4F, 16.4F, 16.4F, 2.0F,  // grid coord (15, 15, 15)
  };

  const auto result = run_generate_voxels(params, host_points);
  ASSERT_EQ(result.num_cropped_points, 3U);
  ASSERT_EQ(result.num_voxels, 2U);

  const auto depth = config_->serialization_depth_;
  EXPECT_EQ(depth, 4);
  const auto voxel_coords = copy_to_host(result.voxel_coords_d.get(), result.num_voxels * 3);
  const auto serialized_code = copy_to_host(result.serialized_code_d.get(), result.num_voxels * 2);
  EXPECT_EQ(voxel_coords, (std::vector<std::int32_t>{0, 0, 0, 15, 15, 15}));
  EXPECT_EQ(serialized_code[0], serialize_coord(0, 0, 0, depth, false));
  EXPECT_EQ(serialized_code[1], serialize_coord(15, 15, 15, depth, false));
}

// Decimal-aligned borders (neither 102.4 nor 0.1 is a binary float) rely on the config using the
// same float arithmetic as the device mapping: depth stays 11, a point one ULP below the border
// lands in the last cell, and a point exactly on the border is cropped.
TEST_F(PreprocessKernelTest, Base10AlignedBordersStayWithinSerializationDepth)
{
  ConfigParams params;
  params.cloud_capacity = 64;
  params.voxels_num = {1, 32, 64};
  params.point_cloud_range = {-102.4F, -102.4F, -102.4F, 102.4F, 102.4F, 102.4F};
  params.voxel_size = {0.1F, 0.1F, 0.1F};
  const float below_max = std::nextafter(102.4F, 0.0F);
  const std::vector<float> host_points{
    -102.4F,   -102.4F,   -102.4F,   1.0F,  // exactly on the min border: grid coord (0, 0, 0)
    below_max, below_max, below_max, 2.0F,  // last cell: grid coord (2047, 2047, 2047)
    102.4F,    102.4F,    102.4F,    3.0F,  // exactly on the max border: cropped
  };

  const auto result = run_generate_voxels(params, host_points);
  ASSERT_EQ(result.num_cropped_points, 2U);
  ASSERT_EQ(result.num_voxels, 2U);

  const auto depth = config_->serialization_depth_;
  EXPECT_EQ(depth, 11);
  const auto voxel_coords = copy_to_host(result.voxel_coords_d.get(), result.num_voxels * 3);
  const auto serialized_code = copy_to_host(result.serialized_code_d.get(), result.num_voxels * 2);
  EXPECT_EQ(voxel_coords, (std::vector<std::int32_t>{0, 0, 0, 2047, 2047, 2047}));
  EXPECT_EQ(serialized_code[0], serialize_coord(0, 0, 0, depth, false));
  EXPECT_EQ(serialized_code[1], serialize_coord(2047, 2047, 2047, depth, false));
}

TEST_F(PreprocessKernelTest, ReusedOutputBuffersDoNotLeakBetweenFrames)
{
  // The node hands the same output buffers to every frame without clearing them.
  initialize_preprocess(ConfigParams{});
  const auto & config = *config_;
  const auto max_voxels = static_cast<std::size_t>(config.max_num_voxels_);
  constexpr auto kMax32 = std::numeric_limits<std::int32_t>::max();
  constexpr auto kMax64 = std::numeric_limits<std::int64_t>::max();

  // Eight cells of the bottom slab, then two cells the big frame leaves empty.
  std::vector<float> big;
  for (int i = 0; i < 8; ++i) {
    big.insert(
      big.end(), {-0.5F + static_cast<float>(i % 4), -0.5F + static_cast<float>(i / 4), -0.5F,
                  1.0F + static_cast<float>(i)});
  }
  const std::vector<float> small{
    1.5F, 1.5F, 1.5F, 9.0F,  //
    2.5F, 2.5F, 2.5F, 10.0F,
  };

  // Output buffers filled with a poison instead of zeros, so that stale entries stay visible.
  const auto poisoned = [&](auto value, const std::size_t count) {
    auto buffer = make_device_buffer<decltype(value)>(count);
    copy_to_device(buffer.get(), std::vector<decltype(value)>(count, value));
    return buffer;
  };
  const auto allocate = [&] {
    GenerateVoxelsResult r;
    r.voxels_d = poisoned(kNaN, max_voxels * config.max_points_per_voxel_ * kNumFeatures);
    r.num_points_per_voxel_d = poisoned(kMax32, max_voxels);
    r.voxel_coords_d = poisoned(kMax32, max_voxels * 3);
    r.serialized_code_d = poisoned(kMax64, max_voxels * 2);
    r.inverse_map_d = poisoned(kMax64, config.cloud_capacity_);
    return r;
  };
  const auto generate = [&](const std::vector<float> & points, GenerateVoxelsResult & r) {
    auto points_d = make_device_buffer<float>(points.size());
    copy_to_device(points_d.get(), points);
    const auto n = points.size() / kNumFeatures;
    r.num_voxels = preprocess_->generate_voxels(
      points_d.get(), n, r.voxels_d.get(), r.num_points_per_voxel_d.get(), r.voxel_coords_d.get(),
      r.serialized_code_d.get(), r.inverse_map_d.get(), &r.num_cropped_points);
    return cudaStreamSynchronize(stream_) == cudaSuccess;
  };

  // 1. Feed the big frame: all max_num_voxels entries of the voxel arrays get written.
  auto reused = allocate();
  ASSERT_TRUE(generate(big, reused));
  ASSERT_EQ(reused.num_voxels, max_voxels);

  // 2. Feed the small frame into the same buffers, and into fresh ones as reference.
  ASSERT_TRUE(generate(small, reused));
  auto fresh = allocate();
  ASSERT_TRUE(generate(small, fresh));

  // 3. Check that nothing of the big frame leaked into what the small frame reports.
  ASSERT_EQ(reused.num_voxels, fresh.num_voxels);
  ASSERT_EQ(reused.num_cropped_points, fresh.num_cropped_points);
  const auto num_voxels = fresh.num_voxels;
  const auto num_cropped = fresh.num_cropped_points;
  EXPECT_EQ(num_voxels, 2U);
  expect_float_vector_eq(
    copy_to_host(reused.voxels_d.get(), num_voxels * config.max_points_per_voxel_ * kNumFeatures),
    copy_to_host(fresh.voxels_d.get(), num_voxels * config.max_points_per_voxel_ * kNumFeatures));
  EXPECT_EQ(
    copy_to_host(reused.num_points_per_voxel_d.get(), num_voxels),
    copy_to_host(fresh.num_points_per_voxel_d.get(), num_voxels));
  EXPECT_EQ(
    copy_to_host(reused.voxel_coords_d.get(), num_voxels * 3),
    copy_to_host(fresh.voxel_coords_d.get(), num_voxels * 3));
  EXPECT_EQ(
    copy_to_host(reused.serialized_code_d.get(), num_voxels * 2),
    copy_to_host(fresh.serialized_code_d.get(), num_voxels * 2));
  EXPECT_EQ(
    copy_to_host(reused.inverse_map_d.get(), num_cropped),
    copy_to_host(fresh.inverse_map_d.get(), num_cropped));

  // Past the prefix the reused buffer still holds the big frame, the fresh one the poison: the
  // prefix match above is not because the buffers happen to be equal everywhere.
  const auto reused_tail = copy_to_host(reused.num_points_per_voxel_d.get(), max_voxels);
  const auto fresh_tail = copy_to_host(fresh.num_points_per_voxel_d.get(), max_voxels);
  EXPECT_NE(reused_tail[num_voxels], fresh_tail[num_voxels]);
}

TEST_F(PreprocessKernelTest, RejectsEmptyOrOversizedFrame)
{
  initialize_preprocess(ConfigParams{});
  const auto rows = to_rows(kSourcePoints);
  auto input_points_d = make_device_buffer<float>(rows.size());
  copy_to_device(input_points_d.get(), rows);
  auto voxels_d = make_device_buffer<float>(
    config_->max_num_voxels_ * config_->max_points_per_voxel_ * kNumFeatures);
  auto num_points_per_voxel_d = make_device_buffer<std::int32_t>(config_->max_num_voxels_);
  auto voxel_coords_d = make_device_buffer<std::int32_t>(config_->max_num_voxels_ * 3);
  auto serialized_code_d = make_device_buffer<std::int64_t>(config_->max_num_voxels_ * 2);
  std::size_t num_cropped_points = 0;

  EXPECT_THROW(
    preprocess_->generate_voxels(
      input_points_d.get(), 0, voxels_d.get(), num_points_per_voxel_d.get(), voxel_coords_d.get(),
      serialized_code_d.get(), nullptr, &num_cropped_points),
    std::runtime_error);
  EXPECT_THROW(
    preprocess_->generate_voxels(
      input_points_d.get(), static_cast<std::size_t>(config_->cloud_capacity_) + 1, voxels_d.get(),
      num_points_per_voxel_d.get(), voxel_coords_d.get(), serialized_code_d.get(), nullptr,
      &num_cropped_points),
    std::runtime_error);
}

}  // namespace test
}  // namespace autoware::sparsedrive::lidar
