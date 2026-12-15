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

#include <autoware/cuda_utils/cuda_check_error.hpp>
#include <autoware/cuda_utils/cuda_utils.hpp>

#include <cstddef>

namespace autoware::sparsedrive::detection3d
{

namespace
{
constexpr std::size_t transform_size{16};
// Per-frame input layout of the pinned staging buffer
constexpr std::size_t valid_offset{0};
constexpr std::size_t time_interval_offset{1};
constexpr std::size_t transform_offset{2};
}  // namespace

TemporalState::TemporalState(const HeadConfig & config, cudaStream_t stream)
: memory_(config.num_temp_instances_, config.embed_dims_, anchor_dim, stream),
  default_time_interval_(config.default_time_interval_),
  min_time_interval_(config.min_time_interval_),
  max_time_interval_(config.max_time_interval_),
  stream_(stream)
{
  valid_d_ = autoware::cuda_utils::make_unique<float[]>(1);
  time_interval_d_ = autoware::cuda_utils::make_unique<float[]>(1);
  prev2current_d_ = autoware::cuda_utils::make_unique<float[]>(transform_size);
  frame_inputs_h_ = autoware::cuda_utils::make_unique_host<float[]>(
    transform_offset + transform_size, cudaHostAllocDefault);
}

bool TemporalState::begin_frame(const StampedEgoPose & ego_pose)
{
  // The staging buffer may still feed the copies of the last frame
  CHECK_CUDA_ERROR(cudaStreamSynchronize(stream_));
  pending_pose_ = ego_pose;

  const double gap =
    committed_pose_.has_value() ? ego_pose.stamp_seconds - committed_pose_->stamp_seconds : 0.0;
  const bool continues = gap >= static_cast<double>(min_time_interval_) &&
                         gap <= static_cast<double>(max_time_interval_);
  const Eigen::Isometry3d prev2current =
    continues ? ego_pose.lidar_to_world.inverse() * committed_pose_->lidar_to_world
              : Eigen::Isometry3d::Identity();

  frame_inputs_h_[valid_offset] = continues ? 1.0F : 0.0F;
  frame_inputs_h_[time_interval_offset] =
    continues ? static_cast<float>(gap) : default_time_interval_;
  const Eigen::Matrix4f prev2current_matrix = prev2current.matrix().cast<float>();
  for (int row = 0; row < 4; ++row) {
    for (int col = 0; col < 4; ++col) {
      frame_inputs_h_[transform_offset + row * 4 + col] = prev2current_matrix(row, col);
    }
  }

  CHECK_CUDA_ERROR(cudaMemcpyAsync(
    valid_d_.get(), frame_inputs_h_.get() + valid_offset, sizeof(float), cudaMemcpyHostToDevice,
    stream_));
  CHECK_CUDA_ERROR(cudaMemcpyAsync(
    time_interval_d_.get(), frame_inputs_h_.get() + time_interval_offset, sizeof(float),
    cudaMemcpyHostToDevice, stream_));
  CHECK_CUDA_ERROR(cudaMemcpyAsync(
    prev2current_d_.get(), frame_inputs_h_.get() + transform_offset, transform_size * sizeof(float),
    cudaMemcpyHostToDevice, stream_));
  return continues;
}

void TemporalState::commit_frame()
{
  memory_.commit();
  committed_pose_ = pending_pose_;
}

}  // namespace autoware::sparsedrive::detection3d
