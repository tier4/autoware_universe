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

#ifndef AUTOWARE__SPARSEDRIVE__MOTION__HEAD_HPP_
#define AUTOWARE__SPARSEDRIVE__MOTION__HEAD_HPP_

#include "autoware/sparsedrive/detection3d/head.hpp"
#include "autoware/sparsedrive/logger.hpp"
#include "autoware/sparsedrive/motion/head_config.hpp"
#include "autoware/sparsedrive/motion/postprocess.hpp"
#include "autoware/sparsedrive/motion/state.hpp"
#include "autoware/sparsedrive/online_map/head.hpp"
#include "autoware/sparsedrive/utils.hpp"
#include "autoware/sparsedrive/visibility_control.hpp"

#include <autoware/cuda_utils/cuda_unique_ptr.hpp>
#include <autoware/tensorrt_common/tensorrt_common.hpp>

#include <cuda_runtime_api.h>

#include <memory>
#include <string>
#include <vector>

namespace autoware::sparsedrive::motion
{

using autoware::cuda_utils::CudaUniquePtr;
using autoware::cuda_utils::CudaUniquePtrHost;

/**
 * @brief The SparseDrive agent motion head.
 *
 * The head reads the queries of the detection head of the frame, carries its own history and
 * shares the continuity gate and the ego motion of the detection memory. A graph attending to the
 * map also reads the context outputs of the online map head, by name. Every frame runs enqueue
 * after the detection and online map heads, commit once every head of the frame succeeded and
 * decode after the stream was synchronized.
 */
class SPARSEDRIVE_PUBLIC Head
{
public:
  /// @param engine The parsed graph of the head, set up here.
  /// @param online_map_head The online map head, exactly when online_map.use is true.
  Head(
    std::unique_ptr<tensorrt_common::TrtCommon> engine, const HeadConfig & config,
    const detection3d::Head & detection3d_head, const online_map::Head * online_map_head,
    cudaStream_t stream, const Logger & logger);

  /// Enqueue the motion engine after the detection head of the frame.
  bool enqueue();

  /// Copy the outputs to the host and feed the history back, both enqueued on the stream.
  void commit();

  /// The trajectory modes of every detected box. The stream must be synchronized after commit.
  [[nodiscard]] Result decode(const std::vector<Box3D> & boxes) const;

  [[nodiscard]] const HeadConfig & config() const { return config_; }

private:
  HeadConfig config_;
  const detection3d::Head & detection3d_head_;
  const online_map::Head * online_map_head_;
  cudaStream_t stream_;
  const Logger & logger_;

  std::unique_ptr<tensorrt_common::TrtCommon> engine_ptr_{nullptr};
  std::unique_ptr<State> state_ptr_{nullptr};
  std::unique_ptr<Postprocess> postprocess_ptr_{nullptr};

  CudaUniquePtr<float[]> agent_mode_logits_d_{nullptr};
  CudaUniquePtr<float[]> agent_trajectories_d_{nullptr};
  CudaUniquePtrHost<float[]> agent_mode_logits_h_{nullptr};
  CudaUniquePtrHost<float[]> agent_trajectories_h_{nullptr};
};

}  // namespace autoware::sparsedrive::motion

#endif  // AUTOWARE__SPARSEDRIVE__MOTION__HEAD_HPP_
