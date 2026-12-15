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

#include "autoware/sparsedrive/detection3d/temporal_instance_memory.hpp"
#include "autoware/sparsedrive/detection3d/temporal_state.hpp"
#include "autoware/sparsedrive/online_map/head_config.hpp"
#include "autoware/sparsedrive/online_map/postprocess.hpp"
#include "sparsedrive_test_fixture.hpp"

#include <Eigen/Geometry>

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <string>
#include <vector>

namespace autoware::sparsedrive::online_map
{
namespace test
{
using namespace autoware::sparsedrive::test;  // NOLINT

float sigmoid(const float logit)
{
  return 1.0F / (1.0F + std::exp(-logit));
}

HeadConfig make_config(
  const std::int64_t num_anchor, const std::int64_t num_output, const std::int64_t num_points)
{
  return HeadConfig(
    {"divider", "boundary", "ped_crossing"}, num_anchor, num_output, 1, num_points, 8, 0.1F, 0.05F,
    2.0F);
}

// Two queries of two points and three classes. The flat (query, class) scores, best first, are
// index 5 (query 1, ped_crossing), index 1 (query 0, boundary) and index 3 (query 1, divider).
TEST(OnlineMapPostprocessTest, KeepsTheBestScoredQueryAndClassPairs)
{
  const Postprocess postprocess(make_config(2, 3, 2));
  const std::vector<float> classification{0.0F, 2.0F, -1.0F, 1.0F, -3.0F, 3.0F};
  const std::vector<float> prediction{0.0F, 1.0F, 2.0F, 3.0F, 10.0F, 11.0F, 12.0F, 13.0F};

  const auto polylines = postprocess.decode(classification.data(), prediction.data());

  ASSERT_EQ(polylines.size(), 3U);
  const std::vector<std::size_t> labels{2, 1, 0};
  const std::vector<float> scores{sigmoid(3.0F), sigmoid(2.0F), sigmoid(1.0F)};
  const std::vector<std::vector<std::array<float, 2>>> points{
    {{10.0F, 11.0F}, {12.0F, 13.0F}},
    {{0.0F, 1.0F}, {2.0F, 3.0F}},
    {{10.0F, 11.0F}, {12.0F, 13.0F}}};
  for (std::size_t rank = 0; rank < polylines.size(); ++rank) {
    EXPECT_EQ(polylines[rank].label, labels[rank]) << rank;
    EXPECT_NEAR(polylines[rank].score, scores[rank], 1e-6F) << rank;
    EXPECT_EQ(polylines[rank].points, points[rank]) << rank;
  }
}

TEST(OnlineMapPostprocessTest, EqualScoresKeepTheirIndexOrder)
{
  const Postprocess postprocess(make_config(2, 4, 2));
  const std::vector<float> classification{0.0F, 0.0F, -5.0F, 0.0F, -5.0F, 0.0F};
  const std::vector<float> prediction(8, 0.0F);

  const auto polylines = postprocess.decode(classification.data(), prediction.data());

  ASSERT_EQ(polylines.size(), 4U);
  const std::vector<std::size_t> labels{0, 1, 0, 2};
  for (std::size_t rank = 0; rank < polylines.size(); ++rank) {
    EXPECT_EQ(polylines[rank].label, labels[rank]) << rank;
    EXPECT_FLOAT_EQ(polylines[rank].score, 0.5F) << rank;
  }
}

TEST(OnlineMapConfigTest, RejectsAnInvalidLayout)
{
  EXPECT_EQ(make_config(100, 100, 20).anchor_dim(), 40U);
  EXPECT_THROW(make_config(2, 7, 2), std::runtime_error);  // more outputs than (query, class) pairs
  EXPECT_THROW(make_config(2, 0, 2), std::runtime_error);
  EXPECT_THROW(make_config(2, 3, 1), std::runtime_error);
  EXPECT_THROW(HeadConfig({}, 2, 3, 1, 2, 8, 0.1F, 0.05F, 2.0F), std::runtime_error);
  EXPECT_THROW(HeadConfig({"divider"}, 2, 1, 2, 2, 8, 0.1F, 0.05F, 2.0F), std::runtime_error);
  EXPECT_THROW(HeadConfig({"divider"}, 2, 1, 1, 2, 8, 0.1F, 0.2F, 2.0F), std::runtime_error);
}

// The map memory is a TemporalInstanceMemory of the map layout, gated by the temporal state of the
// detection head: a commit feeds its outputs back, and a gap outside the time intervals restarts it
// together with the detection memory.
class OnlineMapMemoryTest : public SparseDriveCudaTest
{
};

TEST_F(OnlineMapMemoryTest, ACommitFeedsTheMapMemoryBackAndAGapRestartsIt)
{
  constexpr std::size_t num_temp{3};
  constexpr std::size_t embed_dims{8};
  constexpr std::size_t anchor_dim{40};
  detection3d::TemporalInstanceMemory memory(num_temp, embed_dims, anchor_dim, stream_);
  ConfigParams params;
  params.num_anchor = 8;
  params.num_temp_instances = 4;
  params.embed_dims = 16;
  detection3d::TemporalState temporal_state(make_detection_config(params), stream_);

  const auto pose = [](const double stamp) {
    return StampedEgoPose{stamp, Eigen::Isometry3d::Identity()};
  };
  const auto valid = [this, &temporal_state]() {
    EXPECT_EQ(cudaStreamSynchronize(stream_), cudaSuccess);
    return copy_to_host(temporal_state.valid_in(), 1).front();
  };

  // The first frame starts the stream with an empty memory
  EXPECT_FALSE(temporal_state.begin_frame(pose(10.0)));
  EXPECT_FLOAT_EQ(valid(), 0.0F);
  EXPECT_EQ(cudaStreamSynchronize(stream_), cudaSuccess);
  EXPECT_EQ(
    copy_to_host(memory.anchor_in(), num_temp * anchor_dim),
    std::vector<float>(num_temp * anchor_dim, 0.0F));

  // The engine writes the memory of the next frame, the commit feeds it back
  std::vector<float> anchors(num_temp * anchor_dim);
  for (std::size_t index = 0; index < anchors.size(); ++index) {
    anchors[index] = static_cast<float>(index);
  }
  const std::vector<float> features(num_temp * embed_dims, 0.5F);
  const std::vector<float> confidences{0.9F, 0.8F, 0.7F};
  copy_to_device(memory.anchor_out(), anchors);
  copy_to_device(memory.instance_feature_out(), features);
  copy_to_device(memory.confidence_out(), confidences);
  memory.commit();
  temporal_state.commit_frame();
  EXPECT_EQ(cudaStreamSynchronize(stream_), cudaSuccess);
  EXPECT_EQ(copy_to_host(memory.anchor_in(), anchors.size()), anchors);
  EXPECT_EQ(copy_to_host(memory.instance_feature_in(), features.size()), features);
  EXPECT_EQ(copy_to_host(memory.confidence_in(), confidences.size()), confidences);

  // A frame 0.1 s later continues the stream, one 5 s later restarts it
  EXPECT_TRUE(temporal_state.begin_frame(pose(10.1)));
  EXPECT_FLOAT_EQ(valid(), 1.0F);
  temporal_state.commit_frame();
  EXPECT_FALSE(temporal_state.begin_frame(pose(15.1)));
  EXPECT_FLOAT_EQ(valid(), 0.0F);
}

}  // namespace test
}  // namespace autoware::sparsedrive::online_map
