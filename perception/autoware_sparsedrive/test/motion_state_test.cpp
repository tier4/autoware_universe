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

#include "autoware/sparsedrive/motion/state.hpp"
#include "sparsedrive_test_fixture.hpp"

#include <autoware/cuda_utils/cuda_unique_ptr.hpp>

#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <vector>

namespace autoware::sparsedrive::motion
{
namespace test
{
using namespace autoware::sparsedrive::test;  // NOLINT

constexpr std::size_t num_anchor{3};
constexpr std::size_t num_temp_instances{2};
constexpr std::size_t embed_dims{4};
constexpr std::int64_t queue_length{2};
constexpr std::int64_t queue_stride{5};

HeadConfig make_motion_config()
{
  return HeadConfig(0.5, 6, 12, queue_length, queue_stride);
}

class MotionStateTest : public SparseDriveCudaTest
{
protected:
  template <typename T>
  std::vector<T> read(const T * device, const std::size_t count)
  {
    EXPECT_EQ(cudaStreamSynchronize(stream_), cudaSuccess);
    return copy_to_host(device, count);
  }

  const std::size_t entries_{static_cast<std::size_t>(queue_length) * num_anchor};
};

TEST_F(MotionStateTest, StartsWithAnEmptyHistoryDueForItsFirstEntry)
{
  State state(make_motion_config(), num_anchor, num_temp_instances, embed_dims, stream_);

  EXPECT_EQ(state.queue_slots(), num_anchor);
  EXPECT_EQ(read(state.queue_map_in(), entries_), std::vector<std::int64_t>(entries_, -1));
  EXPECT_EQ(read(state.queue_age_in(), 1).front(), queue_stride);
  EXPECT_EQ(read(state.queue_count_in(), 1).front(), 0);
  EXPECT_EQ(
    read(state.carried_index_in(), num_temp_instances),
    std::vector<std::int64_t>(num_temp_instances, 0));
  EXPECT_EQ(
    read(state.queue_feature_in(), entries_ * embed_dims),
    std::vector<float>(entries_ * embed_dims, 0.0F));
}

TEST_F(MotionStateTest, CommitFeedsTheOutputsAndTheSlotQueriesBack)
{
  State state(make_motion_config(), num_anchor, num_temp_instances, embed_dims, stream_);
  std::vector<std::int64_t> map(entries_);
  for (std::size_t index = 0; index < entries_; ++index) {
    map[index] = static_cast<std::int64_t>(index);
  }
  const std::vector<float> feature(entries_ * embed_dims, 1.5F);
  copy_to_device(state.queue_map_out(), map);
  copy_to_device(state.queue_feature_out(), feature);
  copy_to_device(state.queue_age_out(), std::vector<std::int64_t>{3});
  copy_to_device(state.queue_count_out(), std::vector<std::int64_t>{1});
  auto slot_queries = autoware::cuda_utils::make_unique<std::int64_t[]>(num_temp_instances);
  copy_to_device(slot_queries.get(), std::vector<std::int64_t>{2, 0});

  state.commit_frame(slot_queries.get());

  EXPECT_EQ(read(state.queue_map_in(), entries_), map);
  EXPECT_EQ(read(state.queue_feature_in(), entries_ * embed_dims), feature);
  EXPECT_EQ(read(state.queue_age_in(), 1).front(), 3);
  EXPECT_EQ(read(state.queue_count_in(), 1).front(), 1);
  EXPECT_EQ(read(state.carried_index_in(), num_temp_instances), (std::vector<std::int64_t>{2, 0}));
}

}  // namespace test
}  // namespace autoware::sparsedrive::motion
