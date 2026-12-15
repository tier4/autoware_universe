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

#include "autoware/sparsedrive/detection3d/temporal_state.hpp"

#include "sparsedrive_test_fixture.hpp"

#include <Eigen/Geometry>

#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <vector>

namespace autoware::sparsedrive::detection3d
{
namespace test
{
using namespace autoware::sparsedrive::test;  // NOLINT

constexpr std::size_t num_temp_instances{4};
constexpr std::size_t embed_dims{16};

detection3d::HeadConfig make_temporal_config()
{
  ConfigParams params;
  params.num_anchor = 8;
  params.num_temp_instances = num_temp_instances;
  params.embed_dims = embed_dims;
  params.default_time_interval = 0.1F;
  params.min_time_interval = 0.05F;
  params.max_time_interval = 2.0F;
  return make_detection_config(params);
}

StampedEgoPose make_pose(const double stamp_seconds, const double x, const double yaw)
{
  Eigen::Isometry3d lidar_to_world = Eigen::Isometry3d::Identity();
  lidar_to_world.translate(Eigen::Vector3d(x, 0.0, 0.0));
  lidar_to_world.rotate(Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()));
  return StampedEgoPose{stamp_seconds, lidar_to_world};
}

class Detection3DTemporalStateTest : public SparseDriveCudaTest
{
protected:
  // The gate, the frame gap and the row-major transform the engine reads for the frame
  struct FrameInputs
  {
    float valid;
    float time_interval;
    std::vector<float> prev2current;
  };

  FrameInputs read_frame_inputs(const TemporalState & state)
  {
    EXPECT_EQ(cudaStreamSynchronize(stream_), cudaSuccess);
    return FrameInputs{
      copy_to_host(state.valid_in(), 1).front(), copy_to_host(state.time_interval_in(), 1).front(),
      copy_to_host(state.prev2current_in(), 16)};
  }

  detection3d::HeadConfig config_{make_temporal_config()};
};

TEST_F(Detection3DTemporalStateTest, TheFirstFrameStartsAStream)
{
  TemporalState state(config_, stream_);

  EXPECT_FALSE(state.begin_frame(make_pose(10.0, 0.0, 0.0)));

  const auto inputs = read_frame_inputs(state);
  EXPECT_FLOAT_EQ(inputs.valid, 0.0F);
  EXPECT_FLOAT_EQ(inputs.time_interval, 0.1F);
  for (std::size_t index = 0; index < 16; ++index) {
    EXPECT_FLOAT_EQ(inputs.prev2current[index], index % 5 == 0 ? 1.0F : 0.0F);
  }
}

TEST_F(Detection3DTemporalStateTest, AContinuingFrameReadsTheEgoMotionSinceTheLastCommit)
{
  TemporalState state(config_, stream_);
  state.begin_frame(make_pose(10.0, 0.0, 0.0));
  state.commit_frame();

  // The ego drove 2 m forward and turned left by 90 degrees: the last frame origin lies 2 m on
  // the left of the new frame
  EXPECT_TRUE(state.begin_frame(make_pose(10.25, 2.0, M_PI / 2.0)));

  const auto inputs = read_frame_inputs(state);
  EXPECT_FLOAT_EQ(inputs.valid, 1.0F);
  EXPECT_FLOAT_EQ(inputs.time_interval, 0.25F);
  const auto & transform = inputs.prev2current;
  EXPECT_NEAR(transform[0 * 4 + 3], 0.0F, 1e-6F);
  EXPECT_NEAR(transform[1 * 4 + 3], 2.0F, 1e-6F);
  EXPECT_NEAR(transform[0 * 4 + 1], 1.0F, 1e-6F);
  EXPECT_NEAR(transform[1 * 4 + 0], -1.0F, 1e-6F);
}

TEST_F(Detection3DTemporalStateTest, AGapOutsideTheMemoryStartsAStream)
{
  TemporalState state(config_, stream_);
  state.begin_frame(make_pose(10.0, 0.0, 0.0));
  state.commit_frame();

  EXPECT_FALSE(state.begin_frame(make_pose(12.5, 0.0, 0.0)));
  EXPECT_FLOAT_EQ(read_frame_inputs(state).time_interval, 0.1F);
  EXPECT_FALSE(state.begin_frame(make_pose(9.9, 0.0, 0.0)));
  EXPECT_FLOAT_EQ(read_frame_inputs(state).valid, 0.0F);
  // A sub-millisecond gap would divide the velocity refinement by almost nothing
  EXPECT_FALSE(state.begin_frame(make_pose(10.0001, 0.0, 0.0)));
  EXPECT_FLOAT_EQ(read_frame_inputs(state).valid, 0.0F);
  EXPECT_FLOAT_EQ(read_frame_inputs(state).time_interval, 0.1F);
  EXPECT_TRUE(state.begin_frame(make_pose(10.06, 0.0, 0.0)));
}

TEST_F(Detection3DTemporalStateTest, AnUncommittedFrameLeavesTheLastCommitInPlace)
{
  TemporalState state(config_, stream_);
  state.begin_frame(make_pose(10.0, 0.0, 0.0));
  state.commit_frame();
  state.begin_frame(make_pose(10.1, 0.0, 0.0));

  EXPECT_TRUE(state.begin_frame(make_pose(10.2, 0.0, 0.0)));
  EXPECT_NEAR(read_frame_inputs(state).time_interval, 0.2F, 1e-6F);
}

TEST_F(Detection3DTemporalStateTest, ACommitFeedsTheMemoryOutputsBack)
{
  TemporalState state(config_, stream_);
  const std::vector<float> feature(num_temp_instances * embed_dims, 1.5F);
  const std::vector<float> anchor(num_temp_instances * TemporalState::anchor_dim, 2.5F);
  const std::vector<float> confidence(num_temp_instances, 0.75F);
  state.begin_frame(make_pose(10.0, 0.0, 0.0));
  ASSERT_EQ(cudaStreamSynchronize(stream_), cudaSuccess);
  copy_to_device(state.memory().instance_feature_out(), feature);
  copy_to_device(state.memory().anchor_out(), anchor);
  copy_to_device(state.memory().confidence_out(), confidence);

  state.commit_frame();
  ASSERT_EQ(cudaStreamSynchronize(stream_), cudaSuccess);

  EXPECT_EQ(copy_to_host(state.memory().instance_feature_in(), feature.size()), feature);
  EXPECT_EQ(copy_to_host(state.memory().anchor_in(), anchor.size()), anchor);
  EXPECT_EQ(copy_to_host(state.memory().confidence_in(), confidence.size()), confidence);
}

}  // namespace test
}  // namespace autoware::sparsedrive::detection3d
