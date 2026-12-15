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

#ifndef AUTOWARE__SPARSEDRIVE__LIDAR__ENCODER_HPP_
#define AUTOWARE__SPARSEDRIVE__LIDAR__ENCODER_HPP_

#include "autoware/sparsedrive/lidar/encoder_config.hpp"
#include "autoware/sparsedrive/lidar/point_cloud_view.hpp"
#include "autoware/sparsedrive/lidar/point_type.hpp"
#include "autoware/sparsedrive/lidar/preprocess_kernel.hpp"
#include "autoware/sparsedrive/logger.hpp"
#include "autoware/sparsedrive/visibility_control.hpp"

#include <autoware/cuda_utils/cuda_unique_ptr.hpp>
#include <autoware/tensorrt_common/tensorrt_common.hpp>

#include <cuda_runtime_api.h>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace autoware::sparsedrive::lidar
{

using autoware::cuda_utils::CudaUniquePtr;
using autoware::cuda_utils::CudaUniquePtrHost;

/// Buffers a frame of the encoder fills for the segmentation head to reconstruct the labels of
/// the source points. A null buffer is not filled.
struct SourceCapture
{
  /// Voxel of every cropped point [cloud_capacity].
  std::int64_t * inverse_map{nullptr};
  /// The cropped points in their source layout [cloud_capacity].
  std::uint8_t * cropped_source_points{nullptr};
};

/// The lidar frame of the last preprocess: its source points, their layout and their network
/// features. The source points are borrowed from the frame input and valid only during the frame.
struct LidarFrame
{
  /// One `(x, y, z, intensity)` row per source point.
  const float * points{nullptr};
  std::size_t num_points{0};
  const std::uint8_t * source_points{nullptr};
  CloudFormat format{CloudFormat::UNKNOWN};
};

/**
 * @brief The PTv3 lidar encoder.
 *
 * A frame runs preprocess, which turns the point cloud into network features, voxelizes and
 * serializes them and computes the pooling metadata of every stage, and then infer, which runs the
 * encoder engine. The features, voxel
 * coordinates and pooling clusters of every stage are offered to the detection head as optional
 * inputs named point_feat_<stage>, point_grid_coord_<stage> and
 * pooling_cluster_<stage>, the head graph declares those it reads. The segmentation head, a
 * PTv3 decoder, reads the stage buffers directly.
 */
class SPARSEDRIVE_PUBLIC Encoder
{
public:
  /// @param engine The parsed graph of the encoder, set up here.
  Encoder(
    std::unique_ptr<tensorrt_common::TrtCommon> engine, const EncoderConfig & config,
    cudaStream_t stream, const Logger & logger);

  /// Enqueue the preprocessing of the cloud on the stream. Returns false for a frame the engine
  /// cannot take, which leaves the stage buffers undefined and must not run infer.
  bool preprocess(const PointCloudView & cloud, const SourceCapture & capture);

  /// Enqueue the encoder engine on the stream for the last preprocessed frame. Returns false when
  /// the engine rejects the frame.
  bool infer();

  /// Offer the lidar_* stage tensors as optional inputs of a head engine.
  void add_head_inputs(
    std::vector<tensorrt_common::NetworkIO> & network_io,
    std::vector<tensorrt_common::ProfileDims> & profile_dims) const;

  /// Bind the stage tensors to a head engine offered add_head_inputs.
  void bind_head_inputs(tensorrt_common::TrtCommon & engine) const;

  /// Set the stage shapes of the frame on a head engine offered add_head_inputs.
  bool set_head_input_shapes(tensorrt_common::TrtCommon & engine) const;

  [[nodiscard]] const EncoderConfig & config() const { return config_; }
  [[nodiscard]] std::size_t stage_count() const { return config_.enc_channels_.size(); }
  /// Voxel count of an encoder stage in the last frame, stage 0 is the input level.
  [[nodiscard]] std::int64_t stage_voxel_count(std::size_t stage) const;
  [[nodiscard]] float * stage_features(std::size_t stage) const;
  [[nodiscard]] std::int32_t * stage_grid_coord(std::size_t stage) const;
  [[nodiscard]] std::int64_t * stage_patch_order(std::size_t stage) const;
  [[nodiscard]] std::int64_t * stage_serialized_inverse(std::size_t stage) const;
  /// Pooled voxel of every voxel of a stage, for every stage but the deepest.
  [[nodiscard]] std::int64_t * pooling_cluster(std::size_t stage) const;
  [[nodiscard]] const float * voxels() const { return voxels_d_.get(); }
  [[nodiscard]] std::int64_t num_voxels() const { return num_voxels_; }
  [[nodiscard]] std::int64_t num_cropped_points() const { return num_cropped_points_; }
  [[nodiscard]] const LidarFrame & frame() const { return frame_; }
  [[nodiscard]] PreprocessCuda & preprocess() const { return *pre_ptr_; }

private:
  void allocate_buffers();
  void init_engine();
  void bind_serialized_pooling_addresses();
  void precompute_serialized_pooling_metadata();
  bool set_serialized_pooling_input_shapes();

  EncoderConfig config_;
  cudaStream_t stream_;
  const Logger & logger_;

  std::unique_ptr<tensorrt_common::TrtCommon> engine_ptr_{nullptr};
  std::unique_ptr<PreprocessCuda> pre_ptr_{nullptr};

  struct SerializedPoolingDeviceStage
  {
    CudaUniquePtr<std::int64_t[]> indices{nullptr};
    CudaUniquePtr<std::int64_t[]> indptr{nullptr};
    CudaUniquePtr<std::int64_t[]> head_indices{nullptr};
    CudaUniquePtr<std::int64_t[]> cluster{nullptr};
    CudaUniquePtr<std::int32_t[]> grid_coord{nullptr};
    CudaUniquePtr<std::int64_t[]> serialized_code{nullptr};
    CudaUniquePtr<std::int64_t[]> serialized_order{nullptr};
    CudaUniquePtr<std::int64_t[]> serialized_inverse{nullptr};
    CudaUniquePtr<std::int64_t[]> patch_order{nullptr};
  };

  std::vector<SerializedPoolingDeviceStage> serialized_pooling_stages_d_;
  CudaUniquePtr<std::int64_t[]> serialized_pooling_num_voxels_d_{nullptr};
  CudaUniquePtrHost<std::int64_t[]> serialized_pooling_num_voxels_;

  // The lidar frame of the last preprocess and the buffer of its network features
  LidarFrame frame_;
  CudaUniquePtr<float[]> points_d_{nullptr};
  std::int64_t num_voxels_{0};
  std::int64_t num_cropped_points_{0};

  // Engine inputs: padded voxel points [num_voxels, max_points_per_voxel, num_point_feature_size],
  // their valid point counts, grid coordinates and serialized codes.
  CudaUniquePtr<float[]> voxels_d_{nullptr};
  CudaUniquePtr<std::int32_t[]> num_points_per_voxel_d_{nullptr};
  CudaUniquePtr<std::int32_t[]> grid_coord_d_{nullptr};
  CudaUniquePtr<std::int64_t[]> serialized_code_d_{nullptr};

  // Engine outputs: the point features of every stage, finest to deepest, sized by the voxel
  // capacity of the stage.
  std::vector<CudaUniquePtr<float[]>> stage_feat_d_;
};

}  // namespace autoware::sparsedrive::lidar

#endif  // AUTOWARE__SPARSEDRIVE__LIDAR__ENCODER_HPP_
