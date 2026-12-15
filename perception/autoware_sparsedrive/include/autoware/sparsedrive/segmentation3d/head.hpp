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

#ifndef AUTOWARE__SPARSEDRIVE__SEGMENTATION3D__HEAD_HPP_
#define AUTOWARE__SPARSEDRIVE__SEGMENTATION3D__HEAD_HPP_

#include "autoware/sparsedrive/lidar/encoder.hpp"
#include "autoware/sparsedrive/lidar/point_type.hpp"
#include "autoware/sparsedrive/logger.hpp"
#include "autoware/sparsedrive/segmentation3d/head_config.hpp"
#include "autoware/sparsedrive/segmentation3d/output_cloud.hpp"
#include "autoware/sparsedrive/segmentation3d/postprocess_kernel.hpp"
#include "autoware/sparsedrive/visibility_control.hpp"

#include <autoware/cuda_utils/cuda_unique_ptr.hpp>
#include <autoware/tensorrt_common/tensorrt_common.hpp>

#include <cuda_runtime_api.h>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace autoware::sparsedrive::segmentation3d
{

using autoware::cuda_utils::CudaUniquePtr;

/**
 * @brief The PTv3 decoder segmentation head over the lidar encoder stages.
 *
 * The head reads the features, clusters and serialization of the lidar encoder stages by their
 * PTv3 names and labels the points of the lidar frame. Every frame takes source_capture
 * into the lidar encoder, runs enqueue after it and post_process after the stream was
 * synchronized.
 */
class SPARSEDRIVE_PUBLIC Head
{
public:
  /// @param engine The parsed graph of the head, set up here.
  Head(
    std::unique_ptr<tensorrt_common::TrtCommon> engine, const HeadConfig & config,
    const lidar::Encoder & lidar_encoder, cudaStream_t stream, const Logger & logger);

  /// The buffers the lidar encoder fills for the reconstruction of the source points.
  [[nodiscard]] lidar::SourceCapture source_capture() const;

  /// Enqueue the head engine after the lidar encoder of the frame.
  bool enqueue();

  /// Points every output cloud of a frame holds at most, the capacity of every target.
  [[nodiscard]] std::size_t output_capacity() const;

  /// Point layout of the filtered cloud of an input layout.
  /// @throws std::runtime_error If the configured filter output format cannot be made from it.
  [[nodiscard]] lidar::CloudFormat filtered_format(lidar::CloudFormat input_format) const;

  /// Write the clouds of the frame to the targets that are set and return their point counts.
  /// The targets are complete when the call returns.
  bool post_process(const OutputCloudTargets & targets, OutputCloudSizes & sizes);

private:
  HeadConfig config_;
  const lidar::Encoder & lidar_encoder_;
  cudaStream_t stream_;
  const Logger & logger_;

  std::unique_ptr<tensorrt_common::TrtCommon> engine_ptr_{nullptr};
  std::unique_ptr<PostprocessCuda> postprocess_ptr_{nullptr};

  CudaUniquePtr<std::uint8_t[]> cropped_source_points_d_{nullptr};  // only for partial
  CudaUniquePtr<std::int64_t[]> inverse_map_d_{nullptr};            // only for partial and full
  CudaUniquePtr<std::int64_t[]> reconstructed_labels_d_{nullptr};   // only for partial and full
  CudaUniquePtr<float[]> reconstructed_probs_d_{nullptr};           // only for partial and full
  CudaUniquePtr<std::int64_t[]> pred_labels_d_{nullptr};
  CudaUniquePtr<float[]> pred_probs_d_{nullptr};
};

}  // namespace autoware::sparsedrive::segmentation3d

#endif  // AUTOWARE__SPARSEDRIVE__SEGMENTATION3D__HEAD_HPP_
