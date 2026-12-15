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

#include "autoware/sparsedrive/segmentation3d/postprocess_kernel.hpp"

#include "sparsedrive_test_fixture.hpp"

#include <autoware/point_types/types.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace autoware::sparsedrive::segmentation3d
{
namespace test
{
using namespace autoware::sparsedrive::test;  // NOLINT

segmentation3d::HeadConfig make_test_config(const bool filter_apply_to_segmentation = false)
{
  ConfigParams params;
  params.cloud_capacity = 128;
  params.voxels_num = {16, 32, 64};
  params.point_cloud_range = {-10.0F, -10.0F, -3.0F, 10.0F, 10.0F, 3.0F};
  params.voxel_size = {0.2F, 0.2F, 0.2F};
  params.segmentation_class_names = {"car", "truck", "drivable_flat"};
  using autoware::point_types::PointCloudClassification;
  params.segmentation_class_ids = {
    static_cast<std::uint8_t>(PointCloudClassification::CAR),
    static_cast<std::uint8_t>(PointCloudClassification::TRUCK),
    static_cast<std::uint8_t>(PointCloudClassification::FLAT_SURFACE)};
  params.palette = {
    255, 0,
    0,  // car
    0,   255,
    0,  // truck
    0,   0,
    255,  // drivable_flat
  };
  params.filter_classes = {"truck"};
  params.filter_output_format = "xyzi";
  params.filter_apply_to_segmentation = filter_apply_to_segmentation;
  params.source_reconstruction = "none";
  return make_segmentation_config(params);
}

class PostprocessKernelTest : public SparseDriveCudaTest
{
protected:
  using PointXYZCPE = SegmentedPoint;
  using PointCloudClassification = autoware::point_types::PointCloudClassification;

  static constexpr std::size_t kNumClasses = 3;

  segmentation3d::HeadConfig make_test_config(
    const bool filter_apply_to_segmentation = false, const std::string & reconstruction = "partial",
    const std::int64_t cloud_capacity = 8) const
  {
    ConfigParams params;
    params.cloud_capacity = cloud_capacity;
    params.segmentation_class_names = {"car", "truck", "drivable_flat"};
    params.segmentation_class_ids = {
      static_cast<std::uint8_t>(PointCloudClassification::CAR),
      static_cast<std::uint8_t>(PointCloudClassification::TRUCK),
      static_cast<std::uint8_t>(PointCloudClassification::FLAT_SURFACE)};
    params.palette = {
      255, 0,
      0,  // car
      0,   255,
      0,  // truck
      0,   0,
      255,  // drivable_flat
    };
    params.filter_classes = {"truck"};
    params.filter_apply_to_segmentation = filter_apply_to_segmentation;
    params.source_reconstruction = reconstruction;

    return make_segmentation_config(params);
  }

  // Normalized Shannon entropy expected from the kernel for a two-class distribution.
  static float expected_entropy(const float p0, const float p1)
  {
    float entropy = 0.0F;
    for (const auto probability : {p0, p1}) {
      if (probability > 0.0F) {
        entropy -= probability * std::log(probability);
      }
    }
    return entropy / std::log(static_cast<float>(kNumClasses));
  }
};

TEST_F(PostprocessKernelTest, SegmentationPointcloudDoesNotFilterConfiguredClassIndicesByDefault)
{
  const auto config = make_test_config();
  PostprocessCuda postprocess(config, stream_);

  // XYZ + one padding value per row: feature stride 4.
  const std::vector<float> features = {
    1.0f, 10.0f, 100.0f, 0.0f,  // label 0: car
    2.0f, 20.0f, 200.0f, 0.0f,  // label 1: truck (filtered)
    3.0f, 30.0f, 300.0f, 0.0f,  // label 2: drivable_flat
    4.0f, 40.0f, 400.0f, 0.0f,  // invalid label
  };
  const std::vector<std::int64_t> labels = {0, 1, 2, -1};
  const std::vector<float> probs = {
    0.9f, 0.1f, 0.0f, 0.2f, 0.8f, 0.0f, 0.1f, 0.0f, 0.9f, 0.3f, 0.3f, 0.4f,
  };
  const auto num_points = labels.size();

  auto features_d = make_device_buffer<float>(features.size());
  auto labels_d = make_device_buffer<std::int64_t>(labels.size());
  auto probs_d = make_device_buffer<float>(probs.size());
  auto output_points_d = make_device_buffer<PointXYZCPE>(num_points);

  copy_to_device(features_d.get(), features);
  copy_to_device(labels_d.get(), labels);
  copy_to_device(probs_d.get(), probs);

  const auto num_segmented_points = postprocess.create_segmentation_pointcloud(
    features_d.get(), 4, labels_d.get(), probs_d.get(), output_points_d.get(), kNumClasses,
    num_points);

  EXPECT_EQ(num_segmented_points, 4U);

  auto output_points = copy_to_host(output_points_d.get(), num_segmented_points);
  std::sort(output_points.begin(), output_points.end(), [](const auto & lhs, const auto & rhs) {
    return lhs.x < rhs.x;
  });

  // Check that the output points have the expected xyz coordinates.
  for (std::size_t i = 0; i < num_points; ++i) {
    EXPECT_FLOAT_EQ(output_points[i].x, features[i * 4]);
    EXPECT_FLOAT_EQ(output_points[i].y, features[i * 4 + 1]);
    EXPECT_FLOAT_EQ(output_points[i].z, features[i * 4 + 2]);
  }

  // Check that the output points have the expected class IDs, probabilities and entropies.
  const auto car_label = static_cast<std::uint8_t>(PointCloudClassification::CAR);
  const auto truck_label = static_cast<std::uint8_t>(PointCloudClassification::TRUCK);
  const auto flat_surface_label = static_cast<std::uint8_t>(PointCloudClassification::FLAT_SURFACE);
  const auto invalid_label = static_cast<std::uint8_t>(PointCloudClassification::INVALID);

  // [0]: car
  EXPECT_EQ(output_points[0].class_id, car_label);
  EXPECT_FLOAT_EQ(output_points[0].probability, 0.9f);
  EXPECT_FLOAT_EQ(output_points[0].entropy, expected_entropy(0.9F, 0.1F));
  // [1]: truck
  EXPECT_EQ(output_points[1].class_id, truck_label);
  EXPECT_FLOAT_EQ(output_points[1].probability, 0.8f);
  EXPECT_FLOAT_EQ(output_points[1].entropy, expected_entropy(0.8F, 0.2F));
  // [2]: drivable_flat
  EXPECT_EQ(output_points[2].class_id, flat_surface_label);
  EXPECT_FLOAT_EQ(output_points[2].probability, 0.9f);
  EXPECT_FLOAT_EQ(output_points[2].entropy, expected_entropy(0.9F, 0.1F));
  // [3]: invalid label -> probability=0.0, entropy=NaN
  EXPECT_EQ(output_points[3].class_id, invalid_label);
  EXPECT_FLOAT_EQ(output_points[3].probability, 0.0f);
  EXPECT_TRUE(std::isnan(output_points[3].entropy));
}

TEST_F(PostprocessKernelTest, SegmentationPointcloudFiltersConfiguredClassIndicesWhenEnabled)
{
  const auto config = make_test_config(true);
  PostprocessCuda postprocess(config, stream_);

  // XYZ + one padding value per row: feature stride 4.
  const std::vector<float> features = {
    1.0f, 10.0f, 100.0f, 0.0f,  // label 0: car
    2.0f, 20.0f, 200.0f, 0.0f,  // label 1: truck (filtered)
    3.0f, 30.0f, 300.0f, 0.0f,  // label 2: drivable_flat
    4.0f, 40.0f, 400.0f, 0.0f,  // invalid label
  };
  const std::vector<std::int64_t> labels = {0, 1, 2, -1};
  const std::vector<float> probs = {
    0.9f, 0.1f, 0.0f, 0.2f, 0.8f, 0.0f, 0.1f, 0.0f, 0.9f, 0.3f, 0.3f, 0.4f,
  };
  const auto num_points = labels.size();

  auto features_d = make_device_buffer<float>(features.size());
  auto labels_d = make_device_buffer<std::int64_t>(labels.size());
  auto probs_d = make_device_buffer<float>(probs.size());
  auto output_points_d = make_device_buffer<PointXYZCPE>(num_points);

  copy_to_device(features_d.get(), features);
  copy_to_device(labels_d.get(), labels);
  copy_to_device(probs_d.get(), probs);

  const auto num_segmented_points = postprocess.create_segmentation_pointcloud(
    features_d.get(), 4, labels_d.get(), probs_d.get(), output_points_d.get(), kNumClasses,
    num_points);

  EXPECT_EQ(num_segmented_points, 3U);

  auto output_points = copy_to_host(output_points_d.get(), num_segmented_points);
  std::sort(output_points.begin(), output_points.end(), [](const auto & lhs, const auto & rhs) {
    return lhs.x < rhs.x;
  });

  // Truck label (features[1]) is filtered out.
  // Check that the output points have the expected xyz coordinates.
  const std::array<std::size_t, 3> feature_indices = {0, 2, 3};
  for (std::size_t i = 0; i < output_points.size(); ++i) {
    const auto feature_index = feature_indices[i];
    EXPECT_FLOAT_EQ(output_points[i].x, features[feature_index * 4]);
    EXPECT_FLOAT_EQ(output_points[i].y, features[feature_index * 4 + 1]);
    EXPECT_FLOAT_EQ(output_points[i].z, features[feature_index * 4 + 2]);
  }

  const auto car_label = static_cast<std::uint8_t>(PointCloudClassification::CAR);
  const auto flat_surface_label = static_cast<std::uint8_t>(PointCloudClassification::FLAT_SURFACE);
  const auto invalid_label = static_cast<std::uint8_t>(PointCloudClassification::INVALID);

  // [0]: car
  EXPECT_EQ(output_points[0].class_id, car_label);
  EXPECT_FLOAT_EQ(output_points[0].probability, 0.9f);
  EXPECT_FLOAT_EQ(output_points[0].entropy, expected_entropy(0.9F, 0.1F));
  // [1]: drivable_flat
  EXPECT_EQ(output_points[1].class_id, flat_surface_label);
  EXPECT_FLOAT_EQ(output_points[1].probability, 0.9f);
  EXPECT_FLOAT_EQ(output_points[1].entropy, expected_entropy(0.9F, 0.1F));
  // [2]: invalid label -> probability=0.0, entropy=NaN
  EXPECT_EQ(output_points[2].class_id, invalid_label);
  EXPECT_FLOAT_EQ(output_points[2].probability, 0.0f);
  EXPECT_TRUE(std::isnan(output_points[2].entropy));
}

TEST_F(PostprocessKernelTest, FilteredPointcloudFiltersOnlyArgmaxClass)
{
  const auto config = make_test_config();
  PostprocessCuda postprocess(config, stream_);

  constexpr std::size_t num_points = 3;
  constexpr std::size_t num_classes = 3;

  const std::vector<CloudPointTypeXYZI> input_points = {
    {1.0f, 10.0f, 100.0f, 0.1f},  // car argmax: kept despite truck probability
    {2.0f, 20.0f, 200.0f, 0.2f},  // truck argmax: filtered
    {3.0f, 30.0f, 300.0f, 0.3f},  // drivable_flat argmax: kept despite truck probability
  };
  const std::vector<float> pred_probs = {
    0.7f, 0.2f, 0.1f, 0.2f, 0.6f, 0.2f, 0.1f, 0.3f, 0.6f,
  };

  auto input_points_d = this->template make_device_buffer<CloudPointTypeXYZI>(num_points);
  auto pred_probs_d = this->template make_device_buffer<float>(num_points * num_classes);
  auto output_points_d = this->template make_device_buffer<CloudPointTypeXYZI>(num_points);

  copy_to_device(input_points_d.get(), input_points);
  copy_to_device(pred_probs_d.get(), pred_probs);

  const auto num_filtered_points = postprocess.create_filtered_pointcloud(
    input_points_d.get(), CloudFormat::XYZI, CloudFormat::XYZI, pred_probs_d.get(),
    output_points_d.get(), num_classes, num_points);

  EXPECT_EQ(num_filtered_points, 2U);

  const auto output_points = copy_to_host(output_points_d.get(), num_filtered_points);
  std::array<float, 2> x_values{};
  for (std::size_t i = 0; i < output_points.size(); ++i) {
    x_values[i] = output_points[i].x;
  }

  std::sort(x_values.begin(), x_values.end());
  EXPECT_EQ(x_values[0], 1.0f);
  EXPECT_EQ(x_values[1], 3.0f);
}

// The published rows are compacted with a prefix sum, so dropping a row never reorders the rest.
TEST_F(PostprocessKernelTest, SegmentationPointcloudKeepsInputOrder)
{
  constexpr std::size_t num_points = 1024;
  const auto config = make_test_config(true, "partial", num_points);
  PostprocessCuda postprocess(config, stream_);

  std::vector<float> features(num_points * 4, 0.0F);
  std::vector<std::int64_t> labels(num_points, 0);
  std::vector<float> probs(num_points * kNumClasses, 0.0F);
  std::vector<float> expected_x;
  for (std::size_t i = 0; i < num_points; ++i) {
    features[i * 4] = static_cast<float>(i);
    // Every third row is a truck, which the segmentation filter removes.
    labels[i] = i % 3 == 1 ? 1 : 0;
    probs[i * kNumClasses + static_cast<std::size_t>(labels[i])] = 1.0F;
    if (labels[i] != 1) {
      expected_x.push_back(static_cast<float>(i));
    }
  }

  auto features_d = make_device_buffer<float>(features.size());
  auto labels_d = make_device_buffer<std::int64_t>(labels.size());
  auto probs_d = make_device_buffer<float>(probs.size());
  auto output_points_d = make_device_buffer<PointXYZCPE>(num_points);
  copy_to_device(features_d.get(), features);
  copy_to_device(labels_d.get(), labels);
  copy_to_device(probs_d.get(), probs);

  const auto num_segmented_points = postprocess.create_segmentation_pointcloud(
    features_d.get(), 4, labels_d.get(), probs_d.get(), output_points_d.get(), kNumClasses,
    num_points);

  ASSERT_EQ(num_segmented_points, expected_x.size());
  const auto output_points = copy_to_host(output_points_d.get(), num_segmented_points);
  std::vector<float> actual_x;
  actual_x.reserve(output_points.size());
  for (const auto & point : output_points) {
    actual_x.push_back(point.x);
  }
  EXPECT_EQ(actual_x, expected_x);
}

TEST_F(PostprocessKernelTest, FilteredPointcloudKeepsInputOrder)
{
  constexpr std::size_t num_points = 1024;
  const auto config = make_test_config(false, "partial", num_points);
  PostprocessCuda postprocess(config, stream_);

  std::vector<CloudPointTypeXYZI> input_points(num_points);
  std::vector<float> pred_probs(num_points * kNumClasses, 0.0F);
  std::vector<float> expected_x;
  for (std::size_t i = 0; i < num_points; ++i) {
    input_points[i].x = static_cast<float>(i);
    // Every third row has a truck argmax, which the filter removes.
    const std::size_t label = i % 3 == 1 ? 1 : 0;
    pred_probs[i * kNumClasses + label] = 1.0F;
    if (label != 1) {
      expected_x.push_back(static_cast<float>(i));
    }
  }

  auto input_points_d = make_device_buffer<CloudPointTypeXYZI>(num_points);
  auto pred_probs_d = make_device_buffer<float>(pred_probs.size());
  auto output_points_d = make_device_buffer<CloudPointTypeXYZI>(num_points);
  copy_to_device(input_points_d.get(), input_points);
  copy_to_device(pred_probs_d.get(), pred_probs);

  const auto num_filtered_points = postprocess.create_filtered_pointcloud(
    input_points_d.get(), CloudFormat::XYZI, CloudFormat::XYZI, pred_probs_d.get(),
    output_points_d.get(), kNumClasses, num_points);

  ASSERT_EQ(num_filtered_points, expected_x.size());
  const auto output_points = copy_to_host(output_points_d.get(), num_filtered_points);
  std::vector<float> actual_x;
  actual_x.reserve(output_points.size());
  for (const auto & point : output_points) {
    actual_x.push_back(point.x);
  }
  EXPECT_EQ(actual_x, expected_x);
}

// Every voxel is published at voxel level, positioned at the row of its features, the
// segmentation filter drops the configured classes and the visualization keeps every voxel.
TEST_F(PostprocessKernelTest, VoxelOutputsKeepEveryVoxelInInputOrder)
{
  const std::vector<float> features{
    1.0F, 0.0F, 0.0F, 0.5F,  // car
    2.0F, 0.0F, 0.0F, 0.5F,  // truck
    3.0F, 0.0F, 0.0F, 0.5F,  // car
  };
  const std::vector<std::int64_t> labels{0, 1, 0};
  const std::vector<float> probs{0.9F, 0.1F, 0.0F, 0.1F, 0.9F, 0.0F, 0.9F, 0.1F, 0.0F};
  auto features_d = make_device_buffer<float>(features.size());
  auto labels_d = make_device_buffer<std::int64_t>(labels.size());
  auto probs_d = make_device_buffer<float>(probs.size());
  auto segmentation_d = make_device_buffer<PointXYZCPE>(labels.size());
  auto visualization_d = make_device_buffer<VisualizationPoint>(labels.size());
  copy_to_device(features_d.get(), features);
  copy_to_device(labels_d.get(), labels);
  copy_to_device(probs_d.get(), probs);

  for (const bool filter_segmentation : {false, true}) {
    PostprocessCuda postprocess(make_test_config(filter_segmentation, "none"), stream_);
    const auto count = postprocess.create_segmentation_pointcloud(
      features_d.get(), 4, labels_d.get(), probs_d.get(), segmentation_d.get(), kNumClasses,
      labels.size());
    ASSERT_EQ(count, filter_segmentation ? 2U : 3U);
    const auto points = copy_to_host(segmentation_d.get(), count);
    const std::vector<float> expected_x =
      filter_segmentation ? std::vector<float>{1.0F, 3.0F} : std::vector<float>{1.0F, 2.0F, 3.0F};
    for (std::size_t i = 0; i < count; ++i) {
      EXPECT_FLOAT_EQ(points[i].x, expected_x[i]);
    }

    const auto visualization_count = postprocess.create_visualization_pointcloud(
      features_d.get(), 4, labels_d.get(), visualization_d.get(), kNumClasses, labels.size());
    ASSERT_EQ(visualization_count, 3U);
    const auto visual = copy_to_host(visualization_d.get(), visualization_count);
    EXPECT_FLOAT_EQ(visual[0].x, 1.0F);
    EXPECT_FLOAT_EQ(visual[1].x, 2.0F);
    EXPECT_FLOAT_EQ(visual[2].x, 3.0F);
  }
}

TEST_F(PostprocessKernelTest, FilteredVoxelRepresentativesPreserveSourceFieldsAndSupportConversion)
{
  PostprocessCuda postprocess(make_test_config(false, "none"), stream_);
  const std::vector<CloudPointTypeXYZIRCAEDT> points{
    {1.0F, 2.0F, 3.0F, 40, 1, 2, 0.1F, 0.2F, 3.0F, 100},
    {4.0F, 5.0F, 6.0F, 80, 2, 4, 0.3F, 0.4F, 6.0F, 200},
    {7.0F, 8.0F, 9.0F, 120, 3, 6, 0.5F, 0.6F, 9.0F, 300},
  };
  // Voxel order differs from original point order, the truck voxel is filtered.
  const std::vector<std::uint32_t> indices{2, 0, 1};
  const std::vector<float> probs{0.9F, 0.1F, 0.0F, 0.1F, 0.9F, 0.0F, 0.0F, 0.1F, 0.9F};
  auto input_d = make_device_buffer<CloudPointTypeXYZIRCAEDT>(points.size());
  auto indices_d = make_device_buffer<std::uint32_t>(indices.size());
  auto starts_d = make_device_buffer<std::uint32_t>(indices.size());
  copy_to_device(starts_d.get(), std::vector<std::uint32_t>{0, 1, 2});
  const VoxelPointMapping mapping{indices_d.get(), starts_d.get()};
  auto probs_d = make_device_buffer<float>(probs.size());
  auto output_d = make_device_buffer<CloudPointTypeXYZIRCAEDT>(indices.size());
  auto xyzi_d = make_device_buffer<CloudPointTypeXYZI>(indices.size());
  copy_to_device(input_d.get(), points);
  copy_to_device(indices_d.get(), indices);
  copy_to_device(probs_d.get(), probs);

  const auto count = postprocess.create_filtered_pointcloud(
    input_d.get(), CloudFormat::XYZIRCAEDT, CloudFormat::XYZIRCAEDT, probs_d.get(), output_d.get(),
    kNumClasses, indices.size(), mapping);
  ASSERT_EQ(count, 2U);
  auto output = copy_to_host(output_d.get(), count);
  std::sort(output.begin(), output.end(), [](const auto & a, const auto & b) { return a.x < b.x; });
  for (std::size_t i = 0; i < count; ++i) {
    const auto & expected = points[i + 1];
    EXPECT_FLOAT_EQ(output[i].x, expected.x);
    EXPECT_FLOAT_EQ(output[i].y, expected.y);
    EXPECT_FLOAT_EQ(output[i].z, expected.z);
    EXPECT_EQ(output[i].intensity, expected.intensity);
    EXPECT_EQ(output[i].return_type, expected.return_type);
    EXPECT_EQ(output[i].channel, expected.channel);
    EXPECT_FLOAT_EQ(output[i].azimuth, expected.azimuth);
    EXPECT_FLOAT_EQ(output[i].elevation, expected.elevation);
    EXPECT_FLOAT_EQ(output[i].distance, expected.distance);
    EXPECT_EQ(output[i].time_stamp, expected.time_stamp);
  }

  const auto xyzi_count = postprocess.create_filtered_pointcloud(
    input_d.get(), CloudFormat::XYZIRCAEDT, CloudFormat::XYZI, probs_d.get(), xyzi_d.get(),
    kNumClasses, indices.size(), mapping);
  ASSERT_EQ(xyzi_count, 2U);
  auto xyzi = copy_to_host(xyzi_d.get(), xyzi_count);
  std::sort(xyzi.begin(), xyzi.end(), [](const auto & a, const auto & b) { return a.x < b.x; });
  EXPECT_FLOAT_EQ(xyzi[0].x, 4.0F);
  EXPECT_FLOAT_EQ(xyzi[0].intensity, 80.0F);
  EXPECT_FLOAT_EQ(xyzi[1].x, 7.0F);
  EXPECT_FLOAT_EQ(xyzi[1].intensity, 120.0F);
}

}  // namespace test
}  // namespace autoware::sparsedrive::segmentation3d
