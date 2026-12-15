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

#ifndef AUTOWARE__SPARSEDRIVE__DETECTION3D__TEMPORAL_STATE_HPP_
#define AUTOWARE__SPARSEDRIVE__DETECTION3D__TEMPORAL_STATE_HPP_

#include "autoware/sparsedrive/detection3d/head_config.hpp"
#include "autoware/sparsedrive/detection3d/temporal_instance_memory.hpp"
#include "autoware/sparsedrive/utils.hpp"

#include <Eigen/Geometry>
#include <autoware/cuda_utils/cuda_unique_ptr.hpp>

#include <cuda_runtime_api.h>

#include <cstddef>
#include <cstdint>
#include <optional>

namespace autoware::sparsedrive::detection3d
{

/// Carry the Sparse4D instance memory across detection engine invocations.
///
/// The engine takes the memory of the last frame (see TemporalInstanceMemory) with the continuity
/// gate (`temp_valid`), the frame gap (`time_interval`) and the transform from the last frame into
/// the current one (`prev2current`), and returns the memory of the next frame. This class derives
/// the per-frame inputs from the ego poses, which every temporal head of the frame shares, and
/// feeds the detection memory back.
///
/// The first frame and a frame gap outside [min_time_interval, max_time_interval] start a new
/// stream: the gate closes and the graphs discard their memory.
class TemporalState
{
public:
  TemporalState(const HeadConfig & config, cudaStream_t stream);

  /// Upload the gate, the frame gap and the transform of the incoming frame. Enqueue before the
  /// detection engine. Returns whether the frame continues the stream of the last committed one.
  bool begin_frame(const StampedEgoPose & ego_pose);

  /// Feed the memory outputs back as the next inputs and keep the frame pose. Enqueue after the
  /// detection engine on the same stream. A frame never committed leaves the memory untouched.
  void commit_frame();

  [[nodiscard]] const TemporalInstanceMemory & memory() const { return memory_; }
  [[nodiscard]] float * valid_in() const { return valid_d_.get(); }
  [[nodiscard]] float * time_interval_in() const { return time_interval_d_.get(); }
  [[nodiscard]] float * prev2current_in() const { return prev2current_d_.get(); }

  /// Anchor state channels: [x, y, z, ln l, ln w, ln h, sin yaw, cos yaw, vx, vy].
  static constexpr std::size_t anchor_dim{10};

private:
  TemporalInstanceMemory memory_;
  float default_time_interval_;
  float min_time_interval_;
  float max_time_interval_;
  cudaStream_t stream_;

  autoware::cuda_utils::CudaUniquePtr<float[]> valid_d_;
  autoware::cuda_utils::CudaUniquePtr<float[]> time_interval_d_;
  autoware::cuda_utils::CudaUniquePtr<float[]> prev2current_d_;

  // Pinned staging of the per-frame inputs: gate, frame gap and the 4x4 transform, row-major.
  autoware::cuda_utils::CudaUniquePtrHost<float[]> frame_inputs_h_;

  std::optional<StampedEgoPose> committed_pose_;
  std::optional<StampedEgoPose> pending_pose_;
};

}  // namespace autoware::sparsedrive::detection3d

#endif  // AUTOWARE__SPARSEDRIVE__DETECTION3D__TEMPORAL_STATE_HPP_
