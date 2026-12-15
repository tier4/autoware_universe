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

#include "autoware/sparsedrive/sparsedrive_config.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

namespace autoware::sparsedrive
{
namespace test
{

// Lidar encoder over a 16 x 16 x 4 grid of unit voxels and five stages by default.
lidar::EncoderConfig make_encoder_config(
  const std::vector<float> & point_cloud_range = {0.0F, 0.0F, 0.0F, 16.0F, 16.0F, 4.0F},
  const std::vector<float> & voxel_size = {1.0F, 1.0F, 1.0F},
  const std::vector<std::int64_t> & voxels_num = {1, 4, 8},
  const std::vector<std::int64_t> & pooled_voxels_num_max = {8, 8, 8, 8},
  const std::vector<std::string> & point_features = {"x", "y", "z", "intensity"},
  const std::vector<std::int64_t> & patch_sizes = {4, 4, 4, 4, 4})
{
  return lidar::EncoderConfig(
    8, voxels_num, pooled_voxels_num_max, point_cloud_range, voxel_size, 2, point_features,
    {"z", "z-trans"}, {2, 2, 2, 2}, {8, 16, 32, 64, 128}, patch_sizes);
}

struct DetectionParams
{
  std::vector<float> distance_bin_upper_limits{10.0F, 20.0F};
  std::vector<float> detection_score_thresholds{0.1F, 0.2F, 0.3F, 0.4F};
  std::int64_t num_anchor{900};
  std::int64_t num_temp_instances{600};
  std::int64_t embed_dims{256};
  float default_time_interval{0.1F};
  float track_birth_score{0.2F};
};

detection3d::HeadConfig make_detection_config(const DetectionParams & params = {})
{
  return detection3d::HeadConfig(
    {"CAR", "PEDESTRIAN"}, params.distance_bin_upper_limits, params.detection_score_thresholds,
    params.num_anchor, params.num_temp_instances, params.embed_dims, params.default_time_interval,
    0.05F, 2.0F, params.track_birth_score);
}

segmentation3d::HeadConfig make_segmentation_config(
  const std::vector<std::string> & class_names, const std::vector<std::uint8_t> & class_ids,
  const std::vector<std::int64_t> & dec_depths = {0, 0, 0, 0})
{
  const std::vector<std::int64_t> palette(class_names.size() * 3, 0);
  return segmentation3d::HeadConfig(
    class_names, class_ids, palette, {}, "xyzi", false, "partial", dec_depths, 4, 8, 8);
}

TEST(SparseDriveConfigTest, TheSetComponentsMakeUpTheSelection)
{
  SparseDriveConfig config;
  config.lidar.emplace(
    LidarSettings{make_encoder_config(), tensorrt_common::TrtCommonConfig("lidar_encoder.onnx")});
  config.detection3d.emplace(
    Detection3DSettings{
      make_detection_config(), tensorrt_common::TrtCommonConfig("det3d_head.onnx")});
  const auto selection = config.selection();
  EXPECT_TRUE(selection.use_lidar);
  EXPECT_FALSE(selection.use_camera);
  EXPECT_TRUE(selection.use_detection3d);
  EXPECT_FALSE(selection.use_motion);
  EXPECT_FALSE(selection.use_segmentation3d);
  EXPECT_FALSE(selection.use_online_map);
}

// Detection head

TEST(Detection3DConfigTest, KeepsTheLayoutOfTheHead)
{
  const auto config = make_detection_config();
  EXPECT_EQ(config.num_anchor_, 900U);
  EXPECT_EQ(config.num_temp_instances_, 600U);
  EXPECT_EQ(config.embed_dims_, 256U);
  EXPECT_FLOAT_EQ(config.default_time_interval_, 0.1F);
  EXPECT_FLOAT_EQ(config.min_time_interval_, 0.05F);
  EXPECT_FLOAT_EQ(config.max_time_interval_, 2.0F);
  EXPECT_FLOAT_EQ(config.track_birth_score_, 0.2F);
}

TEST(Detection3DConfigTest, RejectsAnInvalidLayout)
{
  DetectionParams params;
  params.num_temp_instances = 900;
  EXPECT_THROW(make_detection_config(params), std::runtime_error);
  params = {};
  params.embed_dims = 0;
  EXPECT_THROW(make_detection_config(params), std::runtime_error);
  params = {};
  params.default_time_interval = 3.0F;
  EXPECT_THROW(make_detection_config(params), std::runtime_error);
  params = {};
  params.track_birth_score = 1.5F;
  EXPECT_THROW(make_detection_config(params), std::runtime_error);
}

TEST(Detection3DConfigTest, RejectsInvalidThresholdTables)
{
  DetectionParams params;
  params.distance_bin_upper_limits = {20.0F, 10.0F};
  EXPECT_THROW(make_detection_config(params), std::runtime_error);
  params = {};
  params.distance_bin_upper_limits = {10.0F};
  params.detection_score_thresholds = {0.1F};
  EXPECT_THROW(make_detection_config(params), std::runtime_error);
  params = {};
  params.detection_score_thresholds = {0.1F, 0.2F, 0.3F, 1.4F};
  EXPECT_THROW(make_detection_config(params), std::runtime_error);
}

// Lidar encoder

TEST(LidarEncoderConfigTest, AcceptsOnlyTheSingleFramePointLayout)
{
  const auto make = [](const std::vector<std::string> & features) {
    return make_encoder_config(
      {0.0F, 0.0F, 0.0F, 16.0F, 16.0F, 4.0F}, {1.0F, 1.0F, 1.0F}, {1, 4, 8}, {8, 8, 8, 8},
      features);
  };
  EXPECT_EQ(make({"x", "y", "z", "intensity"}).num_point_feature_size_, 4);
  EXPECT_THROW(make({"x", "y", "z", "intensity", "time_lag"}), std::runtime_error);
  EXPECT_THROW(make({"x", "y", "z", "time_lag"}), std::runtime_error);
  EXPECT_THROW(make({"x", "y", "z"}), std::runtime_error);
}

TEST(LidarEncoderConfigTest, RejectsMalformedGridParameters)
{
  EXPECT_THROW(make_encoder_config({0.0F, 0.0F, 0.0F, 16.0F, 16.0F}), std::runtime_error);
  EXPECT_THROW(
    make_encoder_config({0.0F, 0.0F, 0.0F, 16.0F, 16.0F, 4.0F}, {1.0F, 1.0F}), std::runtime_error);
  EXPECT_THROW(
    make_encoder_config({0.0F, 0.0F, 0.0F, 16.0F, 16.0F, 4.0F}, {1.0F, 1.0F, 1.0F}, {1, 8}),
    std::runtime_error);
}

TEST(LidarEncoderConfigTest, RejectsPatchSizesThatDoNotCoverEveryStage)
{
  const auto make = [](const std::vector<std::int64_t> & patch_sizes) {
    return make_encoder_config(
      {0.0F, 0.0F, 0.0F, 16.0F, 16.0F, 4.0F}, {1.0F, 1.0F, 1.0F}, {1, 4, 8}, {8, 8, 8, 8},
      {"x", "y", "z", "intensity"}, patch_sizes);
  };
  EXPECT_THROW(make({4, 4, 4, 4}), std::runtime_error);
  EXPECT_THROW(make({4, 0, 4, 4, 4}), std::runtime_error);
}

TEST(LidarEncoderConfigTest, PadsVoxelCountsToWholeAttentionWindows)
{
  const auto config = make_encoder_config();
  EXPECT_EQ(config.padded_voxel_count(0, 0), 0);
  EXPECT_EQ(config.padded_voxel_count(1, 0), 4);
  EXPECT_EQ(config.padded_voxel_count(4, 0), 4);
  EXPECT_EQ(config.padded_voxel_count(5, 1), 8);
  EXPECT_EQ(config.padded_voxel_count(9, 2), 12);
}

// Cells count from the lower range border, so [0.5, 16.5) holds 16 unit cells like [0, 16).
TEST(LidarEncoderConfigTest, SerializationDepthCountsCellsFromTheLowerBorder)
{
  EXPECT_EQ(make_encoder_config().serialization_depth_, 4);
  const auto unaligned = make_encoder_config({0.5F, 0.5F, 0.5F, 16.5F, 16.5F, 4.5F});
  EXPECT_EQ(unaligned.grid_x_size_, 16);
  EXPECT_EQ(unaligned.grid_z_size_, 4);
  EXPECT_EQ(unaligned.serialization_depth_, 4);
}

// 7.68 m of 0.12 m voxels from -2.3 m are 64 cells.
TEST(LidarEncoderConfigTest, GridHoldsTheTrainingVoxelizerCells)
{
  const auto config = make_encoder_config(
    {-122.88F, -122.88F, -2.3F, 122.88F, 122.88F, 5.38F}, {0.12F, 0.12F, 0.12F});
  EXPECT_EQ(config.grid_x_size_, 2048);
  EXPECT_EQ(config.grid_y_size_, 2048);
  EXPECT_EQ(config.grid_z_size_, 64);
}

TEST(LidarEncoderConfigTest, StageVoxelCapacityFollowsTheGridCells)
{
  const auto config = make_encoder_config(
    {0.5F, 0.5F, 0.5F, 16.5F, 16.5F, 4.5F}, {1.0F, 1.0F, 1.0F}, {1, 1024, 4096},
    {4096, 4096, 4096, 4096});
  EXPECT_EQ(config.stage_voxel_capacity(0), 16 * 16 * 4);
  EXPECT_EQ(config.stage_voxel_capacity(1), 8 * 8 * 2);
  EXPECT_EQ(config.stage_voxel_capacity(4), 1 * 1 * 1);
}

TEST(LidarEncoderConfigTest, StageProfilesFollowThePooledMaximums)
{
  using Counts = std::array<std::int64_t, 3>;
  const auto config = make_encoder_config(
    {0.0F, 0.0F, 0.0F, 16.0F, 16.0F, 4.0F}, {1.0F, 1.0F, 1.0F}, {16, 256, 1024}, {64, 8, 4, 4});
  EXPECT_EQ(config.stage_profile_counts(0), (Counts{16, 256, 1024}));
  EXPECT_EQ(config.stage_profile_counts(1), (Counts{1, 64, 64}));
  EXPECT_EQ(config.stage_profile_counts(2), (Counts{1, 8, 8}));
  EXPECT_EQ(config.stage_profile_counts(3), (Counts{1, 4, 4}));
  EXPECT_EQ(config.stage_profile_counts(4), (Counts{1, 1, 1}));
}

TEST(LidarEncoderConfigTest, RejectsMalformedPooledVoxelsNumMax)
{
  const auto rejects = [](const std::vector<std::int64_t> & pooled_voxels_num_max) {
    EXPECT_THROW(
      make_encoder_config(
        {0.0F, 0.0F, 0.0F, 16.0F, 16.0F, 4.0F}, {1.0F, 1.0F, 1.0F}, {1, 4, 8},
        pooled_voxels_num_max),
      std::runtime_error);
  };
  rejects({8, 8, 8});        // one entry per pooling stage (four here)
  rejects({8, 8, 8, 8, 8});  //
  rejects({8, 8, 0, 8});     // positive
  rejects({9, 8, 8, 8});     // at most the input level's maximum (8)
  rejects({8, 4, 8, 8});     // non-increasing
}

TEST(LidarEncoderConfigTest, SerializationDepthStaysExactForBase10AlignedRanges)
{
  const auto config =
    make_encoder_config({-102.4F, -102.4F, -0.4F, 102.4F, 102.4F, 0.4F}, {0.1F, 0.1F, 0.1F});
  EXPECT_EQ(config.serialization_depth_, 11);
}

// Segmentation head

TEST(Segmentation3DConfigTest, RejectsInvalidClassIdsAndDecoderDepths)
{
  EXPECT_THROW(make_segmentation_config({"car", "truck"}, {1}), std::runtime_error);
  EXPECT_THROW(make_segmentation_config({"car"}, {1}, {0, 0, 0}), std::runtime_error);
  EXPECT_THROW(make_segmentation_config({"car"}, {1}, {0, -1, 0, 0}), std::runtime_error);
  EXPECT_THROW(make_segmentation_config({}, {}), std::runtime_error);
}

}  // namespace test
}  // namespace autoware::sparsedrive
