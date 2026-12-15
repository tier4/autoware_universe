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

#ifndef AUTOWARE__SPARSEDRIVE__MOTION__STATE_HPP_
#define AUTOWARE__SPARSEDRIVE__MOTION__STATE_HPP_

#include "autoware/sparsedrive/motion/head_config.hpp"

#include <autoware/cuda_utils/cuda_unique_ptr.hpp>

#include <cuda_runtime_api.h>

#include <cstddef>
#include <cstdint>

namespace autoware::sparsedrive::motion
{

/// Carry the history of the motion head across motion engine invocations.
///
/// The engine takes the history of the last frame (`queue_feature`, `queue_anchor`, `queue_map`,
/// `queue_count`, `queue_age`) and the temporal slot each query of the last frame was selected
/// into (`carried_index`), and returns the history of the next frame (`*_out`). The history rolls
/// and restarts inside the graph, which shares the continuity gate of the detection memory, so this
/// class only feeds the outputs back.
class State
{
public:
  State(
    const HeadConfig & config, std::size_t num_anchor, std::size_t num_temp_instances,
    std::size_t embed_dims, cudaStream_t stream);

  /// Feed the history outputs back as the next inputs and keep the temporal slot of every query.
  /// Enqueue after the motion engine on the same stream.
  ///
  /// @param state_query_index Query each temporal slot of the detection memory was selected from
  /// in this frame, in device memory [num_temp_instances].
  void commit_frame(const std::int64_t * state_query_index);

  [[nodiscard]] float * queue_feature_in() const { return queue_feature_in_d_.get(); }
  [[nodiscard]] float * queue_anchor_in() const { return queue_anchor_in_d_.get(); }
  [[nodiscard]] std::int64_t * queue_map_in() const { return queue_map_in_d_.get(); }
  [[nodiscard]] std::int64_t * queue_count_in() const { return queue_count_in_d_.get(); }
  [[nodiscard]] std::int64_t * queue_age_in() const { return queue_age_in_d_.get(); }
  [[nodiscard]] std::int64_t * carried_index_in() const { return carried_index_d_.get(); }
  [[nodiscard]] float * queue_feature_out() const { return queue_feature_out_d_.get(); }
  [[nodiscard]] float * queue_anchor_out() const { return queue_anchor_out_d_.get(); }
  [[nodiscard]] std::int64_t * queue_map_out() const { return queue_map_out_d_.get(); }
  [[nodiscard]] std::int64_t * queue_count_out() const { return queue_count_out_d_.get(); }
  [[nodiscard]] std::int64_t * queue_age_out() const { return queue_age_out_d_.get(); }

  /// Entries of every history step, one per detection query.
  [[nodiscard]] std::size_t queue_slots() const { return queue_slots_; }

  /// Anchor state channels of the history: [x, y, z, ln l, ln w, ln h, sin yaw, cos yaw, vx, vy].
  static constexpr std::size_t anchor_dim{10};

private:
  std::size_t queue_length_;
  std::size_t queue_slots_;
  std::size_t num_temp_instances_;
  std::size_t embed_dims_;
  cudaStream_t stream_;

  autoware::cuda_utils::CudaUniquePtr<float[]> queue_feature_in_d_;
  autoware::cuda_utils::CudaUniquePtr<float[]> queue_anchor_in_d_;
  autoware::cuda_utils::CudaUniquePtr<std::int64_t[]> queue_map_in_d_;
  autoware::cuda_utils::CudaUniquePtr<std::int64_t[]> queue_count_in_d_;
  autoware::cuda_utils::CudaUniquePtr<std::int64_t[]> queue_age_in_d_;
  autoware::cuda_utils::CudaUniquePtr<std::int64_t[]> carried_index_d_;
  autoware::cuda_utils::CudaUniquePtr<float[]> queue_feature_out_d_;
  autoware::cuda_utils::CudaUniquePtr<float[]> queue_anchor_out_d_;
  autoware::cuda_utils::CudaUniquePtr<std::int64_t[]> queue_map_out_d_;
  autoware::cuda_utils::CudaUniquePtr<std::int64_t[]> queue_count_out_d_;
  autoware::cuda_utils::CudaUniquePtr<std::int64_t[]> queue_age_out_d_;
};

}  // namespace autoware::sparsedrive::motion

#endif  // AUTOWARE__SPARSEDRIVE__MOTION__STATE_HPP_
