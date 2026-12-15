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

#include "autoware/sparsedrive/lidar/point_feature_kernel.hpp"

#include "autoware/sparsedrive/lidar/point_type.hpp"
#include "sparsedrive_test_fixture.hpp"

#include <cuda_runtime_api.h>
#include <gtest/gtest.h>

#include <cstddef>
#include <stdexcept>
#include <vector>

namespace autoware::sparsedrive::lidar
{
namespace test
{
using namespace autoware::sparsedrive::test;  // NOLINT

constexpr std::uint32_t kThreadsPerBlock = 256;

class PointFeatureKernelTest : public SparseDriveCudaTest
{
protected:
  /// The features of the points with one sentinel past the last row.
  std::vector<float> run_point_features(
    const void * input_points_d, const CloudFormat format, const std::size_t num_points)
  {
    const auto num_values = num_points * num_point_features;
    auto output_d = make_device_buffer<float>(num_values + 1);
    copy_to_device(output_d.get(), std::vector<float>(num_values + 1, kSentinel));
    generate_point_features_launch(
      input_points_d, format, num_points, output_d.get(), kThreadsPerBlock, stream_);
    EXPECT_EQ(cudaStreamSynchronize(stream_), cudaSuccess);
    return copy_to_host(output_d.get(), num_values + 1);
  }

  static constexpr float kSentinel = 42.0F;
};

TEST_F(PointFeatureKernelTest, WritesCoordinatesAndRawFloatIntensity)
{
  const std::vector<CloudPointTypeXYZI> points{
    {1.0F, 0.0F, 0.0F, 10.0F},
    {0.0F, 2.0F, -1.0F, 20.0F},
  };
  auto points_d = make_device_buffer<CloudPointTypeXYZI>(points.size());
  copy_to_device(points_d.get(), points);

  const auto output = run_point_features(points_d.get(), CloudFormat::XYZI, points.size());

  // XYZI carries float intensity, consumed raw. Nothing is written past the rows.
  const std::vector<float> expected{
    1.0F,      0.0F, 0.0F,  10.0F,  //
    0.0F,      2.0F, -1.0F, 20.0F,  //
    kSentinel,
  };
  ASSERT_EQ(output.size(), expected.size());
  for (std::size_t i = 0; i < expected.size(); ++i) {
    EXPECT_FLOAT_EQ(output[i], expected[i]) << "at index " << i;
  }
}

TEST_F(PointFeatureKernelTest, NormalizesEightBitIntensity)
{
  const std::vector<CloudPointTypeXYZIRC> points{
    {1.0F, 0.0F, 0.0F, 255U, 0U, 0U},
    {0.0F, 2.0F, 0.0F, 51U, 0U, 0U},
  };
  auto points_d = make_device_buffer<CloudPointTypeXYZIRC>(points.size());
  copy_to_device(points_d.get(), points);

  const auto output = run_point_features(points_d.get(), CloudFormat::XYZIRC, points.size());

  // XYZIRC carries 8-bit intensity, normalized to [0, 1] like the training strength.
  EXPECT_FLOAT_EQ(output[3], 1.0F);
  EXPECT_FLOAT_EQ(output[num_point_features + 1], 2.0F);
  EXPECT_FLOAT_EQ(output[num_point_features + 3], 0.2F);
}

TEST_F(PointFeatureKernelTest, SkipsEmptyFrames)
{
  generate_point_features_launch(nullptr, CloudFormat::XYZI, 0, nullptr, kThreadsPerBlock, stream_);

  EXPECT_EQ(cudaStreamSynchronize(stream_), cudaSuccess);
  EXPECT_EQ(cudaGetLastError(), cudaSuccess);
}

TEST_F(PointFeatureKernelTest, RejectsAnUnknownFormat)
{
  EXPECT_THROW(
    generate_point_features_launch(
      nullptr, CloudFormat::UNKNOWN, 1, nullptr, kThreadsPerBlock, stream_),
    std::runtime_error);
}

}  // namespace test
}  // namespace autoware::sparsedrive::lidar
