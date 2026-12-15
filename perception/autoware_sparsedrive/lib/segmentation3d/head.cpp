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

#include "autoware/sparsedrive/segmentation3d/head.hpp"

#include "autoware/sparsedrive/lidar/stage_tensor_names.hpp"

#include <autoware/cuda_utils/cuda_check_error.hpp>
#include <autoware/cuda_utils/cuda_utils.hpp>

#include <algorithm>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace autoware::sparsedrive::segmentation3d
{

Head::Head(
  std::unique_ptr<tensorrt_common::TrtCommon> engine, const HeadConfig & config,
  const lidar::Encoder & lidar_encoder, cudaStream_t stream, const Logger & logger)
: config_(config),
  lidar_encoder_(lidar_encoder),
  stream_(stream),
  logger_(logger),
  engine_ptr_(std::move(engine))
{
  const auto & encoder_config = lidar_encoder_.config();
  const auto num_classes = config_.segmentation_class_names_.size();
  pred_labels_d_ =
    autoware::cuda_utils::make_unique<std::int64_t[]>(encoder_config.max_num_voxels_);
  pred_probs_d_ =
    autoware::cuda_utils::make_unique<float[]>(encoder_config.max_num_voxels_ * num_classes);
  if (config_.source_reconstruction_ == SourceReconstruction::PARTIAL) {
    cropped_source_points_d_ = autoware::cuda_utils::make_unique<std::uint8_t[]>(
      encoder_config.cloud_capacity_ * sizeof(CloudPointTypeXYZIRCAEDT));
  }
  if (config_.source_reconstruction_ != SourceReconstruction::NONE) {
    inverse_map_d_ =
      autoware::cuda_utils::make_unique<std::int64_t[]>(encoder_config.cloud_capacity_);
    reconstructed_labels_d_ =
      autoware::cuda_utils::make_unique<std::int64_t[]>(encoder_config.cloud_capacity_);
    reconstructed_probs_d_ =
      autoware::cuda_utils::make_unique<float[]>(encoder_config.cloud_capacity_ * num_classes);
  }
  postprocess_ptr_ = std::make_unique<PostprocessCuda>(config_, stream_);

  std::vector<autoware::tensorrt_common::NetworkIO> network_io;
  std::vector<autoware::tensorrt_common::ProfileDims> profile_dims;

  // Inputs: per-encoder-stage features plus the per-pooling cluster tensors that drive the
  // segmentation decoder's unpooling. Cluster s maps every stage-s voxel to its pooled voxel,
  // so it is stage-s-count-sized.
  const auto stage_count = encoder_config.enc_channels_.size();
  for (std::size_t stage = 0; stage < stage_count; ++stage) {
    const auto counts = encoder_config.stage_profile_counts(stage);
    const auto channels = encoder_config.enc_channels_[stage];
    network_io.emplace_back(
      lidar::stage_feature_name(stage), nvinfer1::Dims{2, {-1, channels}},
      nvinfer1::DataType::kFLOAT);
    profile_dims.emplace_back(
      lidar::stage_feature_name(stage), nvinfer1::Dims{2, {counts[0], channels}},
      nvinfer1::Dims{2, {counts[1], channels}}, nvinfer1::Dims{2, {counts[2], channels}});
  }
  for (std::size_t stage = 0; stage + 1 < stage_count; ++stage) {
    const auto counts = encoder_config.stage_profile_counts(stage);
    network_io.emplace_back(
      lidar::pooling_cluster_name(stage), nvinfer1::Dims{1, {-1}}, nvinfer1::DataType::kINT64);
    profile_dims.emplace_back(
      lidar::pooling_cluster_name(stage), nvinfer1::Dims{1, {counts[0]}},
      nvinfer1::Dims{1, {counts[1]}}, nvinfer1::Dims{1, {counts[2]}});
  }

  // Stages with decoder blocks additionally consume their serialization metadata
  const auto num_orders = static_cast<std::int64_t>(encoder_config.serialization_orders_.size());
  for (std::size_t stage = 0; stage + 1 < stage_count; ++stage) {
    if (config_.dec_depths_[stage] == 0) {
      continue;
    }
    const auto counts = encoder_config.stage_profile_counts(stage);
    const auto padded = encoder_config.padded_stage_profile_counts(stage);
    // Stage 0 reads the input level's own tensors; deeper stages the pooling metadata of the
    // stage that produced them - the same names and tensors the encoder consumes.
    const auto prefix =
      stage == 0 ? std::string() : "serialized_pooling_" + std::to_string(stage - 1) + "_";
    network_io.emplace_back(
      prefix + "patch_order", nvinfer1::Dims{2, {num_orders, -1}}, nvinfer1::DataType::kINT64);
    profile_dims.emplace_back(
      prefix + "patch_order", nvinfer1::Dims{2, {num_orders, padded[0]}},
      nvinfer1::Dims{2, {num_orders, padded[1]}}, nvinfer1::Dims{2, {num_orders, padded[2]}});
    network_io.emplace_back(
      prefix + "serialized_inverse", nvinfer1::Dims{2, {num_orders, -1}},
      nvinfer1::DataType::kINT64);
    profile_dims.emplace_back(
      prefix + "serialized_inverse", nvinfer1::Dims{2, {num_orders, counts[0]}},
      nvinfer1::Dims{2, {num_orders, counts[1]}}, nvinfer1::Dims{2, {num_orders, counts[2]}});
    network_io.emplace_back(
      prefix + "grid_coord", nvinfer1::Dims{2, {-1, 3}}, nvinfer1::DataType::kINT32);
    profile_dims.emplace_back(
      prefix + "grid_coord", nvinfer1::Dims{2, {counts[0], 3}}, nvinfer1::Dims{2, {counts[1], 3}},
      nvinfer1::Dims{2, {counts[2], 3}});
  }

  network_io.emplace_back("pred_labels", nvinfer1::Dims{1, {-1}}, nvinfer1::DataType::kINT64);
  network_io.emplace_back(
    "pred_probs",
    nvinfer1::Dims{2, {-1, static_cast<std::int64_t>(config_.segmentation_class_names_.size())}},
    nvinfer1::DataType::kFLOAT);

  if (!engine_ptr_->setup(
        std::make_unique<std::vector<autoware::tensorrt_common::ProfileDims>>(profile_dims),
        std::make_unique<std::vector<autoware::tensorrt_common::NetworkIO>>(network_io))) {
    throw std::runtime_error("Failed to setup seg3d_head TRT engine.");
  }

  // Feature buffers are encoder outputs; cluster buffers are preprocessing outputs consumed
  // by the head engines. All addresses are stable (allocated once).
  for (std::size_t stage = 0; stage < stage_count; ++stage) {
    engine_ptr_->setTensorAddress(
      lidar::stage_feature_name(stage).c_str(), lidar_encoder_.stage_features(stage));
  }
  for (std::size_t stage = 0; stage + 1 < stage_count; ++stage) {
    engine_ptr_->setTensorAddress(
      lidar::pooling_cluster_name(stage).c_str(), lidar_encoder_.pooling_cluster(stage));
  }
  for (std::size_t stage = 0; stage + 1 < stage_count; ++stage) {
    if (config_.dec_depths_[stage] == 0) {
      continue;
    }
    const auto prefix =
      stage == 0 ? std::string() : "serialized_pooling_" + std::to_string(stage - 1) + "_";
    engine_ptr_->setTensorAddress(
      (prefix + "patch_order").c_str(), lidar_encoder_.stage_patch_order(stage));
    engine_ptr_->setTensorAddress(
      (prefix + "serialized_inverse").c_str(), lidar_encoder_.stage_serialized_inverse(stage));
    engine_ptr_->setTensorAddress(
      (prefix + "grid_coord").c_str(), lidar_encoder_.stage_grid_coord(stage));
  }
  engine_ptr_->setTensorAddress("pred_labels", pred_labels_d_.get());
  engine_ptr_->setTensorAddress("pred_probs", pred_probs_d_.get());
}

lidar::SourceCapture Head::source_capture() const
{
  return lidar::SourceCapture{inverse_map_d_.get(), cropped_source_points_d_.get()};
}

std::size_t Head::output_capacity() const
{
  return config_.source_reconstruction_ != SourceReconstruction::NONE ? config_.cloud_capacity_
                                                                      : config_.max_num_voxels_;
}

CloudFormat Head::filtered_format(const CloudFormat input_format) const
{
  const auto filtered_format = config_.filter_output_format_.empty()
                                 ? input_format
                                 : parse_cloud_format_string(config_.filter_output_format_);
  if (
    filtered_format == CloudFormat::UNKNOWN || !can_convert_format(input_format, filtered_format)) {
    throw std::runtime_error(
      "filter.output_format='" + config_.filter_output_format_ +
      "' is not compatible with input format '" + std::string(lidar::to_string(input_format)) +
      "'.");
  }
  return filtered_format;
}

bool Head::enqueue()
{
  const auto & encoder_config = lidar_encoder_.config();
  // lidar_encoder_.stage_voxel_count(i) holds every encoder stage count (entry 0 is num_voxels_).
  bool success = true;
  const auto stage_count = encoder_config.enc_channels_.size();
  const auto num_orders = static_cast<std::int64_t>(encoder_config.serialization_orders_.size());
  for (std::size_t stage = 0; stage < stage_count; ++stage) {
    success &= engine_ptr_->setInputShape(
      lidar::stage_feature_name(stage).c_str(),
      nvinfer1::Dims{
        2, {lidar_encoder_.stage_voxel_count(stage), encoder_config.enc_channels_[stage]}});
  }
  for (std::size_t stage = 0; stage + 1 < stage_count; ++stage) {
    success &= engine_ptr_->setInputShape(
      lidar::pooling_cluster_name(stage).c_str(),
      nvinfer1::Dims{1, {lidar_encoder_.stage_voxel_count(stage)}});
  }
  for (std::size_t stage = 0; stage + 1 < stage_count; ++stage) {
    if (config_.dec_depths_[stage] == 0) {
      continue;
    }
    const auto stage_count_voxels = lidar_encoder_.stage_voxel_count(stage);
    const auto prefix =
      stage == 0 ? std::string() : "serialized_pooling_" + std::to_string(stage - 1) + "_";
    success &= engine_ptr_->setInputShape(
      (prefix + "patch_order").c_str(),
      nvinfer1::Dims{
        2, {num_orders, encoder_config.padded_voxel_count(stage_count_voxels, stage)}});
    success &= engine_ptr_->setInputShape(
      (prefix + "serialized_inverse").c_str(), nvinfer1::Dims{2, {num_orders, stage_count_voxels}});
    success &= engine_ptr_->setInputShape(
      (prefix + "grid_coord").c_str(), nvinfer1::Dims{2, {stage_count_voxels, 3}});
  }
  if (!success) {
    logger_.error("Failed to set seg3d head input shapes.");
    return false;
  }
  if (!engine_ptr_->enqueueV3(stream_)) {
    logger_.error("Fail to enqueue seg3d head.");
    return false;
  }
  return true;
}

bool Head::post_process(const OutputCloudTargets & targets, OutputCloudSizes & sizes)
{
  const auto & frame = lidar_encoder_.frame();
  const auto num_voxels = lidar_encoder_.num_voxels();
  const auto num_cropped_points = lidar_encoder_.num_cropped_points();
  auto & pre = lidar_encoder_.preprocess();

  // Only reconstructed_probs under FULL reconstruction needs a per-frame clear:
  // reconstruct_full_kernel leaves the probability rows of points without a valid voxel
  // unwritten, and mark_filtered_keep_kernel reads every row. Every other buffer is written
  // densely over the prefix its consumers read, so stale data past that prefix is never seen.
  if (config_.source_reconstruction_ == SourceReconstruction::FULL) {
    autoware::cuda_utils::clear_async(
      reconstructed_probs_d_.get(),
      static_cast<std::size_t>(config_.cloud_capacity_) * config_.segmentation_class_names_.size(),
      stream_);
  }

  const auto num_points = static_cast<std::int64_t>(frame.num_points);

  if (config_.source_reconstruction_ == SourceReconstruction::PARTIAL) {
    postprocess_ptr_->reconstruct_partial(
      inverse_map_d_.get(), pred_labels_d_.get(), pred_probs_d_.get(),
      reconstructed_labels_d_.get(), reconstructed_probs_d_.get(),
      config_.segmentation_class_names_.size(), num_cropped_points, num_voxels);
  }
  if (config_.source_reconstruction_ == SourceReconstruction::FULL) {
    postprocess_ptr_->reconstruct_full(
      pre.crop_mask(), pre.crop_indices(), inverse_map_d_.get(), pred_labels_d_.get(),
      pred_probs_d_.get(), reconstructed_labels_d_.get(), reconstructed_probs_d_.get(),
      config_.segmentation_class_names_.size(), num_points, num_voxels);
  }

  // Without reconstruction the outputs sit at voxel level, positioned at each voxel's first
  // point (slot 0 of the padded voxel), hence the padded row stride.
  const auto source_features =
    config_.source_reconstruction_ == SourceReconstruction::FULL      ? frame.points
    : config_.source_reconstruction_ == SourceReconstruction::PARTIAL ? pre.cropped_features()
                                                                      : lidar_encoder_.voxels();
  const auto source_feature_stride = config_.source_reconstruction_ == SourceReconstruction::NONE
                                       ? lidar_encoder_.config().max_points_per_voxel_ *
                                           lidar_encoder_.config().num_point_feature_size_
                                       : lidar_encoder_.config().num_point_feature_size_;
  const auto source_labels = config_.source_reconstruction_ != SourceReconstruction::NONE
                               ? reconstructed_labels_d_.get()
                               : pred_labels_d_.get();
  const auto source_probs = config_.source_reconstruction_ != SourceReconstruction::NONE
                              ? reconstructed_probs_d_.get()
                              : pred_probs_d_.get();
  const auto voxel_mapping = config_.source_reconstruction_ == SourceReconstruction::NONE
                               ? pre.voxel_point_mapping()
                               : VoxelPointMapping{};
  const void * source_points = config_.source_reconstruction_ == SourceReconstruction::PARTIAL
                                 ? cropped_source_points_d_.get()
                                 : frame.source_points;
  const auto num_source_output_points =
    config_.source_reconstruction_ == SourceReconstruction::FULL      ? num_points
    : config_.source_reconstruction_ == SourceReconstruction::PARTIAL ? num_cropped_points
                                                                      : num_voxels;

  sizes = OutputCloudSizes{};
  if (targets.segmented != nullptr) {
    sizes.segmented = postprocess_ptr_->create_segmentation_pointcloud(
      source_features, source_feature_stride, source_labels, source_probs, targets.segmented,
      config_.segmentation_class_names_.size(), num_source_output_points);
  }
  if (targets.visualization != nullptr) {
    sizes.visualization = postprocess_ptr_->create_visualization_pointcloud(
      source_features, source_feature_stride, source_labels, targets.visualization,
      config_.segmentation_class_names_.size(), num_source_output_points);
  }
  if (targets.filtered != nullptr) {
    sizes.filtered = postprocess_ptr_->create_filtered_pointcloud(
      source_points, frame.format, filtered_format(frame.format), source_probs, targets.filtered,
      config_.segmentation_class_names_.size(), num_source_output_points, voxel_mapping);
  }
  // The caller hands the targets to consumers on other streams
  CHECK_CUDA_ERROR(cudaStreamSynchronize(stream_));
  return true;
}

}  // namespace autoware::sparsedrive::segmentation3d
