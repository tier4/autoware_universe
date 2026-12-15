// Copyright 2025 TIER IV, Inc.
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

#include <autoware/cuda_utils/cuda_check_error.hpp>
#include <autoware/cuda_utils/cuda_utils.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

namespace autoware::sparsedrive::motion
{

State::State(
  const HeadConfig & config, const std::size_t num_anchor, const std::size_t num_temp_instances,
  const std::size_t embed_dims, cudaStream_t stream)
: queue_length_(static_cast<std::size_t>(config.queue_length())),
  queue_slots_(num_anchor),
  num_temp_instances_(num_temp_instances),
  embed_dims_(embed_dims),
  stream_(stream)
{
  using autoware::cuda_utils::make_unique;
  const auto entries = queue_length_ * queue_slots_;
  queue_feature_in_d_ = make_unique<float[]>(entries * embed_dims_);
  queue_anchor_in_d_ = make_unique<float[]>(entries * anchor_dim);
  queue_map_in_d_ = make_unique<std::int64_t[]>(entries);
  queue_count_in_d_ = make_unique<std::int64_t[]>(1);
  queue_age_in_d_ = make_unique<std::int64_t[]>(1);
  carried_index_d_ = make_unique<std::int64_t[]>(num_temp_instances_);
  queue_feature_out_d_ = make_unique<float[]>(entries * embed_dims_);
  queue_anchor_out_d_ = make_unique<float[]>(entries * anchor_dim);
  queue_map_out_d_ = make_unique<std::int64_t[]>(entries);
  queue_count_out_d_ = make_unique<std::int64_t[]>(1);
  queue_age_out_d_ = make_unique<std::int64_t[]>(1);

  // An empty history: no entry maps to a query, and the stride has elapsed so the first frame
  // is stored at once
  autoware::cuda_utils::clear_async(queue_feature_in_d_.get(), entries * embed_dims_, stream_);
  autoware::cuda_utils::clear_async(queue_anchor_in_d_.get(), entries * anchor_dim, stream_);
  autoware::cuda_utils::clear_async(queue_count_in_d_.get(), 1, stream_);
  autoware::cuda_utils::clear_async(carried_index_d_.get(), num_temp_instances_, stream_);
  const std::vector<std::int64_t> empty_map(entries, -1);
  const std::int64_t empty_age = config.queue_stride();
  CHECK_CUDA_ERROR(cudaMemcpyAsync(
    queue_map_in_d_.get(), empty_map.data(), entries * sizeof(std::int64_t), cudaMemcpyHostToDevice,
    stream_));
  CHECK_CUDA_ERROR(cudaMemcpyAsync(
    queue_age_in_d_.get(), &empty_age, sizeof(std::int64_t), cudaMemcpyHostToDevice, stream_));
  // The pageable sources above must outlive their copies
  CHECK_CUDA_ERROR(cudaStreamSynchronize(stream_));
}

void State::commit_frame(const std::int64_t * state_query_index)
{
  const auto entries = queue_length_ * queue_slots_;
  const auto copy = [this](void * destination, const void * source, const std::size_t bytes) {
    CHECK_CUDA_ERROR(
      cudaMemcpyAsync(destination, source, bytes, cudaMemcpyDeviceToDevice, stream_));
  };
  copy(
    queue_feature_in_d_.get(), queue_feature_out_d_.get(), entries * embed_dims_ * sizeof(float));
  copy(queue_anchor_in_d_.get(), queue_anchor_out_d_.get(), entries * anchor_dim * sizeof(float));
  copy(queue_map_in_d_.get(), queue_map_out_d_.get(), entries * sizeof(std::int64_t));
  copy(queue_count_in_d_.get(), queue_count_out_d_.get(), sizeof(std::int64_t));
  copy(queue_age_in_d_.get(), queue_age_out_d_.get(), sizeof(std::int64_t));
  copy(carried_index_d_.get(), state_query_index, num_temp_instances_ * sizeof(std::int64_t));
}

}  // namespace autoware::sparsedrive::motion
