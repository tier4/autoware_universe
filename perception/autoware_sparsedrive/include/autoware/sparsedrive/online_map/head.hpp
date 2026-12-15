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

#ifndef AUTOWARE__SPARSEDRIVE__ONLINE_MAP__HEAD_HPP_
#define AUTOWARE__SPARSEDRIVE__ONLINE_MAP__HEAD_HPP_

#include "autoware/sparsedrive/detection3d/head.hpp"
#include "autoware/sparsedrive/detection3d/temporal_instance_memory.hpp"
#include "autoware/sparsedrive/lidar/encoder.hpp"
#include "autoware/sparsedrive/logger.hpp"
#include "autoware/sparsedrive/online_map/head_config.hpp"
#include "autoware/sparsedrive/online_map/postprocess.hpp"
#include "autoware/sparsedrive/visibility_control.hpp"

#include <autoware/cuda_utils/cuda_unique_ptr.hpp>
#include <autoware/tensorrt_common/tensorrt_common.hpp>

#include <cuda_runtime_api.h>

#include <map>
#include <memory>
#include <string>
#include <vector>

namespace autoware::sparsedrive::online_map
{

using autoware::cuda_utils::CudaUniquePtr;
using autoware::cuda_utils::CudaUniquePtrHost;

/**
 * @brief The SparseDrive online map head: map polylines with a temporal memory of their own.
 *
 * The head graph reads the lidar encoder stages, its polyline memory and the frame gate, gap and
 * transform of the detection head temporal state, so the map memory restarts together with the
 * detection memory. Its context outputs (map_instance_feature, map_anchor_embed, map_score) are
 * optional, a motion head reads them by name. Every frame runs enqueue after the detection head,
 * commit once every head of the frame succeeded and decode after the stream was synchronized.
 */
class SPARSEDRIVE_PUBLIC Head
{
public:
  /// @param engine The parsed graph of the head, set up here.
  /// @param lidar_encoder The lidar encoder, exactly when lidar.use is true.
  /// @throws std::runtime_error If the time intervals differ from the detection head ones or the
  /// engine setup fails.
  Head(
    std::unique_ptr<tensorrt_common::TrtCommon> engine, const HeadConfig & config,
    const lidar::Encoder * lidar_encoder, const detection3d::Head & detection3d_head,
    cudaStream_t stream, const Logger & logger);

  /// Enqueue the head engine after the detection head of the frame.
  bool enqueue();

  /// Copy the polylines to the host and feed the memory back, both enqueued on the stream.
  void commit();

  /// The polylines of the frame. The stream must be synchronized after commit.
  [[nodiscard]] std::vector<Polyline> decode() const;

  [[nodiscard]] const HeadConfig & config() const { return config_; }
  [[nodiscard]] const detection3d::TemporalInstanceMemory & memory() const { return memory_; }

  /// The device buffer of a context output the graph declares, nullptr for any other name.
  [[nodiscard]] float * context_output(const std::string & name) const;

private:
  HeadConfig config_;
  const lidar::Encoder * lidar_encoder_;
  cudaStream_t stream_;
  const Logger & logger_;

  std::unique_ptr<tensorrt_common::TrtCommon> engine_ptr_{nullptr};
  detection3d::TemporalInstanceMemory memory_;
  Postprocess postprocess_;

  CudaUniquePtr<float[]> classification_d_{nullptr};
  CudaUniquePtr<float[]> prediction_d_{nullptr};
  CudaUniquePtrHost<float[]> classification_h_{nullptr};
  CudaUniquePtrHost<float[]> prediction_h_{nullptr};
  // The context outputs the graph declares, by name
  std::map<std::string, CudaUniquePtr<float[]>> context_d_;
};

}  // namespace autoware::sparsedrive::online_map

#endif  // AUTOWARE__SPARSEDRIVE__ONLINE_MAP__HEAD_HPP_
