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

#ifndef AUTOWARE__SPARSEDRIVE__DETECTION3D__HEAD_HPP_
#define AUTOWARE__SPARSEDRIVE__DETECTION3D__HEAD_HPP_

#include "autoware/sparsedrive/camera/encoder.hpp"
#include "autoware/sparsedrive/detection3d/head_config.hpp"
#include "autoware/sparsedrive/detection3d/instance_tracker.hpp"
#include "autoware/sparsedrive/detection3d/postprocess.hpp"
#include "autoware/sparsedrive/detection3d/temporal_state.hpp"
#include "autoware/sparsedrive/lidar/encoder.hpp"
#include "autoware/sparsedrive/logger.hpp"
#include "autoware/sparsedrive/utils.hpp"
#include "autoware/sparsedrive/visibility_control.hpp"

#include <autoware/cuda_utils/cuda_unique_ptr.hpp>
#include <autoware/tensorrt_common/tensorrt_common.hpp>

#include <cuda_runtime_api.h>

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace autoware::sparsedrive::detection3d
{

using autoware::cuda_utils::CudaUniquePtr;
using autoware::cuda_utils::CudaUniquePtrHost;

/**
 * @brief The Sparse4D detection head with its instance memory and tracks.
 *
 * The head graph reads the stage inputs of the lidar encoder and the inputs of the camera
 * encoder, and fuses them inside the graph. Every running encoder offers its inputs and the graph
 * declares the modalities it reads by its input names, validate_architecture checks them before
 * the head is built. Every frame runs
 * begin_frame before the encoders, enqueue after them, commit once every head of the frame
 * succeeded and decode after the stream was synchronized.
 */
class SPARSEDRIVE_PUBLIC Head
{
public:
  /// @param engine The parsed graph of the head, set up here.
  /// @param lidar_encoder The lidar encoder, exactly when lidar.use is true.
  /// @param camera_encoder The camera encoder, exactly when camera.use is true.
  Head(
    std::unique_ptr<tensorrt_common::TrtCommon> engine, const HeadConfig & config,
    const lidar::Encoder * lidar_encoder, const camera::Encoder * camera_encoder,
    cudaStream_t stream, const Logger & logger);

  /// Stage the memory inputs of the frame. Returns whether the frame continues the stream.
  bool begin_frame(const StampedEgoPose & ego_pose);

  /// Enqueue the head engine after the encoders of the frame.
  bool enqueue();

  /// Copy the outputs to the host and feed the memory back, both enqueued on the stream.
  void commit();

  /// Track and select the boxes of the frame. The stream must be synchronized after commit.
  [[nodiscard]] std::vector<Box3D> decode(bool continues_stream);

  [[nodiscard]] const HeadConfig & config() const { return config_; }
  [[nodiscard]] const TemporalState & temporal_state() const { return *temporal_state_ptr_; }
  [[nodiscard]] float * classification() const { return classification_d_.get(); }
  [[nodiscard]] float * prediction() const { return prediction_d_.get(); }
  [[nodiscard]] float * instance_feature() const { return instance_feature_d_.get(); }
  /// Query each temporal slot was selected from in the frame, in device memory.
  [[nodiscard]] std::int64_t * state_query_index() const { return state_query_index_d_.get(); }

private:
  HeadConfig config_;
  const lidar::Encoder * lidar_encoder_;
  const camera::Encoder * camera_encoder_;
  cudaStream_t stream_;
  const Logger & logger_;

  std::unique_ptr<tensorrt_common::TrtCommon> engine_ptr_{nullptr};
  std::unique_ptr<TemporalState> temporal_state_ptr_{nullptr};
  std::unique_ptr<InstanceTracker> instance_tracker_ptr_{nullptr};
  std::unique_ptr<Postprocess> postprocess_ptr_{nullptr};

  // Outputs of every query and the query each temporal slot was selected from, decoded on the
  // host. The memory tensors live in temporal_state_ptr_.
  CudaUniquePtr<float[]> classification_d_{nullptr};
  CudaUniquePtr<float[]> prediction_d_{nullptr};
  CudaUniquePtr<float[]> quality_d_{nullptr};
  CudaUniquePtr<std::int64_t[]> state_query_index_d_{nullptr};
  CudaUniquePtrHost<float[]> classification_h_{nullptr};
  CudaUniquePtrHost<float[]> prediction_h_{nullptr};
  CudaUniquePtrHost<float[]> quality_h_{nullptr};
  CudaUniquePtrHost<std::int64_t[]> state_query_index_h_{nullptr};
  // The last layer feature of every query, an optional output of the graph read by the motion head
  CudaUniquePtr<float[]> instance_feature_d_{nullptr};
  bool has_instance_feature_{false};
};

}  // namespace autoware::sparsedrive::detection3d

#endif  // AUTOWARE__SPARSEDRIVE__DETECTION3D__HEAD_HPP_
