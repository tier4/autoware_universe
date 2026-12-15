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

#include "autoware/sparsedrive/lidar/encoder.hpp"

#include "autoware/sparsedrive/lidar/point_feature_kernel.hpp"
#include "autoware/sparsedrive/lidar/stage_tensor_names.hpp"

#include <autoware/cuda_utils/cuda_check_error.hpp>
#include <autoware/cuda_utils/cuda_unique_ptr.hpp>

#include <algorithm>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

namespace autoware::sparsedrive::lidar
{

Encoder::Encoder(
  std::unique_ptr<tensorrt_common::TrtCommon> engine, const EncoderConfig & config,
  cudaStream_t stream, const Logger & logger)
: config_(config), stream_(stream), logger_(logger), engine_ptr_(std::move(engine))
{
  allocate_buffers();
  init_engine();
}

void Encoder::allocate_buffers()
{
  voxels_d_ = autoware::cuda_utils::make_unique<float[]>(
    config_.max_num_voxels_ * config_.max_points_per_voxel_ * config_.num_point_feature_size_);
  num_points_per_voxel_d_ =
    autoware::cuda_utils::make_unique<std::int32_t[]>(config_.max_num_voxels_);
  grid_coord_d_ = autoware::cuda_utils::make_unique<std::int32_t[]>(config_.max_num_voxels_ * 3);
  serialized_code_d_ =
    autoware::cuda_utils::make_unique<std::int64_t[]>(config_.max_num_voxels_ * 2);

  stage_feat_d_.clear();
  stage_feat_d_.reserve(config_.enc_channels_.size());
  for (std::size_t stage = 0; stage < config_.enc_channels_.size(); ++stage) {
    stage_feat_d_.push_back(
      autoware::cuda_utils::make_unique<float[]>(
        config_.stage_voxel_capacity(stage) * config_.enc_channels_[stage]));
  }

  points_d_ = autoware::cuda_utils::make_unique<float[]>(
    config_.cloud_capacity_ * config_.num_point_feature_size_);
  pre_ptr_ = std::make_unique<PreprocessCuda>(config_, stream_);

  serialized_pooling_stages_d_.clear();
  serialized_pooling_stages_d_.reserve(config_.pooling_strides_.size());
  const auto max_num_voxels = static_cast<std::size_t>(config_.max_num_voxels_);
  const auto num_orders = config_.serialization_orders_.size();

  for (std::size_t stage_index = 0; stage_index < config_.pooling_strides_.size(); ++stage_index) {
    SerializedPoolingDeviceStage stage;
    stage.indices = autoware::cuda_utils::make_unique<std::int64_t[]>(max_num_voxels);
    stage.indptr = autoware::cuda_utils::make_unique<std::int64_t[]>(max_num_voxels + 1);
    stage.head_indices = autoware::cuda_utils::make_unique<std::int64_t[]>(max_num_voxels);
    stage.cluster = autoware::cuda_utils::make_unique<std::int64_t[]>(max_num_voxels);
    stage.grid_coord = autoware::cuda_utils::make_unique<std::int32_t[]>(max_num_voxels * 3);
    stage.serialized_code =
      autoware::cuda_utils::make_unique<std::int64_t[]>(max_num_voxels * num_orders);
    stage.serialized_order =
      autoware::cuda_utils::make_unique<std::int64_t[]>(max_num_voxels * num_orders);
    stage.serialized_inverse =
      autoware::cuda_utils::make_unique<std::int64_t[]>(max_num_voxels * num_orders);
    stage.patch_order = autoware::cuda_utils::make_unique<std::int64_t[]>(
      config_.padded_voxel_count(config_.max_num_voxels_, stage_index + 1) * num_orders);
    serialized_pooling_stages_d_.push_back(std::move(stage));
  }

  serialized_pooling_num_voxels_d_ =
    autoware::cuda_utils::make_unique<std::int64_t[]>(config_.pooling_strides_.size() + 1);
  serialized_pooling_num_voxels_ = autoware::cuda_utils::make_unique_host<std::int64_t[]>(
    config_.pooling_strides_.size() + 1, cudaHostAllocDefault);
  std::fill_n(serialized_pooling_num_voxels_.get(), config_.pooling_strides_.size() + 1, 0);
}

void Encoder::init_engine()
{
  // Models like LitePT declare only a subset of the PTv3 inputs, so check the
  // network inputs and only wire up what's declared.

  std::vector<autoware::tensorrt_common::NetworkIO> network_io;
  std::vector<autoware::tensorrt_common::ProfileDims> profile_dims;

  // Everything except the geometry and the point features is optional: PTv3 variants such
  // as LitePT only need a subset of per-stage inputs.
  constexpr bool kOptional = true;
  const auto add_io = [&network_io, &profile_dims](
                        const std::string & name, const nvinfer1::Dims & io_dims,
                        const nvinfer1::Dims & min_dims, const nvinfer1::Dims & opt_dims,
                        const nvinfer1::Dims & max_dims,
                        const std::optional<nvinfer1::DataType> data_type = std::nullopt,
                        const bool is_optional = false) {
    network_io.emplace_back(name, io_dims, data_type, is_optional);
    profile_dims.emplace_back(name, min_dims, opt_dims, max_dims, is_optional);
  };

  const std::int64_t num_orders = static_cast<std::int64_t>(config_.serialization_orders_.size());

  // Inputs: padded voxel points and their counts (the graph averages them per voxel), grid
  // coordinates and the input level's serialization order.
  const auto input_counts = config_.stage_profile_counts(0);
  const auto max_points_per_voxel = config_.max_points_per_voxel_;
  const auto num_features = config_.num_point_feature_size_;
  add_io(
    "voxels", nvinfer1::Dims{3, {-1, max_points_per_voxel, num_features}},
    nvinfer1::Dims{3, {input_counts[0], max_points_per_voxel, num_features}},
    nvinfer1::Dims{3, {input_counts[1], max_points_per_voxel, num_features}},
    nvinfer1::Dims{3, {input_counts[2], max_points_per_voxel, num_features}},
    nvinfer1::DataType::kFLOAT);
  add_io(
    "num_points_per_voxel", nvinfer1::Dims{1, {-1}}, nvinfer1::Dims{1, {input_counts[0]}},
    nvinfer1::Dims{1, {input_counts[1]}}, nvinfer1::Dims{1, {input_counts[2]}},
    nvinfer1::DataType::kINT32);
  add_io(
    "grid_coord", nvinfer1::Dims{2, {-1, 3}}, nvinfer1::Dims{2, {input_counts[0], 3}},
    nvinfer1::Dims{2, {input_counts[1], 3}}, nvinfer1::Dims{2, {input_counts[2], 3}},
    nvinfer1::DataType::kINT32);
  // The input level's attention gathers through `patch_order` (its orders padded to whole windows)
  // and un-permutes through `serialized_inverse`; serialized_code stays a host-side buffer for
  // chaining the pooling stages. Only consumed when the finest stage attends; a convolution-only
  // stage 0 reads neither.
  {
    const auto padded = config_.padded_stage_profile_counts(0);
    add_io(
      "patch_order", nvinfer1::Dims{2, {num_orders, -1}},
      nvinfer1::Dims{2, {num_orders, padded[0]}}, nvinfer1::Dims{2, {num_orders, padded[1]}},
      nvinfer1::Dims{2, {num_orders, padded[2]}}, nvinfer1::DataType::kINT64, kOptional);
  }
  add_io(
    "serialized_inverse", nvinfer1::Dims{2, {num_orders, -1}},
    nvinfer1::Dims{2, {num_orders, input_counts[0]}},
    nvinfer1::Dims{2, {num_orders, input_counts[1]}},
    nvinfer1::Dims{2, {num_orders, input_counts[2]}}, nvinfer1::DataType::kINT64, kOptional);

  // Serialized pooling metadata inputs are precomputed on device each frame and fed to the
  // engine. Cluster tensors are computed too but consumed only by the head engines
  // (as pooling_cluster_i); the encoder graph does not take them.
  // In the exported ONNX, indices drive native Gather, indptr drives SegmentCSR, and the remaining
  // per-stage tensors feed the following PTv3 serialization steps. Their extents are
  // data-dependent, so they are declared dynamic and bounded by the profile of the stage they
  // read (indices) or produce (the pooled tensors).
  for (std::size_t stage = 0; stage < config_.pooling_strides_.size(); ++stage) {
    const auto prefix = "serialized_pooling_" + std::to_string(stage) + "_";
    const auto in_counts = config_.stage_profile_counts(stage);
    const auto out_counts = config_.stage_profile_counts(stage + 1);
    // Input-count-sized tensors.
    add_io(
      prefix + "indices", nvinfer1::Dims{1, {-1}}, nvinfer1::Dims{1, {in_counts[0]}},
      nvinfer1::Dims{1, {in_counts[1]}}, nvinfer1::Dims{1, {in_counts[2]}}, std::nullopt,
      kOptional);
    // Output-count-sized (pooled) tensors.
    add_io(
      prefix + "indptr", nvinfer1::Dims{1, {-1}}, nvinfer1::Dims{1, {out_counts[0] + 1}},
      nvinfer1::Dims{1, {out_counts[1] + 1}}, nvinfer1::Dims{1, {out_counts[2] + 1}}, std::nullopt,
      kOptional);
    add_io(
      prefix + "head_indices", nvinfer1::Dims{1, {-1}}, nvinfer1::Dims{1, {out_counts[0]}},
      nvinfer1::Dims{1, {out_counts[1]}}, nvinfer1::Dims{1, {out_counts[2]}}, std::nullopt,
      kOptional);
    add_io(
      prefix + "grid_coord", nvinfer1::Dims{2, {-1, 3}}, nvinfer1::Dims{2, {out_counts[0], 3}},
      nvinfer1::Dims{2, {out_counts[1], 3}}, nvinfer1::Dims{2, {out_counts[2], 3}},
      nvinfer1::DataType::kINT32, kOptional);
    {
      const auto padded = config_.padded_stage_profile_counts(stage + 1);
      add_io(
        prefix + "patch_order", nvinfer1::Dims{2, {num_orders, -1}},
        nvinfer1::Dims{2, {num_orders, padded[0]}}, nvinfer1::Dims{2, {num_orders, padded[1]}},
        nvinfer1::Dims{2, {num_orders, padded[2]}}, std::nullopt, kOptional);
    }
    add_io(
      prefix + "serialized_inverse", nvinfer1::Dims{2, {num_orders, -1}},
      nvinfer1::Dims{2, {num_orders, out_counts[0]}},
      nvinfer1::Dims{2, {num_orders, out_counts[1]}},
      nvinfer1::Dims{2, {num_orders, out_counts[2]}}, std::nullopt, kOptional);
  }

  // Outputs: per-encoder-stage point features point_feat_i [N_i, enc_channels[i]],
  // finest to deepest.
  for (std::size_t stage = 0; stage < config_.enc_channels_.size(); ++stage) {
    network_io.emplace_back(
      stage_feature_name(stage), nvinfer1::Dims{2, {-1, config_.enc_channels_[stage]}},
      nvinfer1::DataType::kFLOAT);
  }

  if (!engine_ptr_->setup(
        std::make_unique<std::vector<autoware::tensorrt_common::ProfileDims>>(profile_dims),
        std::make_unique<std::vector<autoware::tensorrt_common::NetworkIO>>(network_io))) {
    throw std::runtime_error("Failed to setup encoder TRT engine.");
  }

  // Binding a tensor the artifact omitted is a no-op, since it was offered as optional.
  engine_ptr_->setTensorAddress("voxels", voxels_d_.get());
  engine_ptr_->setTensorAddress("num_points_per_voxel", num_points_per_voxel_d_.get());
  engine_ptr_->setTensorAddress("grid_coord", grid_coord_d_.get());
  engine_ptr_->setTensorAddress("patch_order", pre_ptr_->input_level_patch_order());
  engine_ptr_->setTensorAddress("serialized_inverse", pre_ptr_->input_level_serialized_inverse());
  for (std::size_t stage = 0; stage < stage_feat_d_.size(); ++stage) {
    engine_ptr_->setTensorAddress(stage_feature_name(stage).c_str(), stage_feat_d_[stage].get());
  }
  bind_serialized_pooling_addresses();
}

void Encoder::bind_serialized_pooling_addresses()
{
  // Metadata buffers are allocated once and never reallocated, so binding them here is enough.
  // Per-stage serialized_code only chains the pooling stages host-side and is not an engine input.
  // Metadata is generated for every stage, but a gated encoder reads only the part it declares.
  for (std::size_t stage = 0; stage < serialized_pooling_stages_d_.size(); ++stage) {
    const auto prefix = "serialized_pooling_" + std::to_string(stage) + "_";
    auto & buffers = serialized_pooling_stages_d_[stage];
    const auto bind = [this, &prefix](const std::string & field, void * data) {
      engine_ptr_->setTensorAddress((prefix + field).c_str(), data);
    };
    bind("indices", buffers.indices.get());
    bind("indptr", buffers.indptr.get());
    bind("head_indices", buffers.head_indices.get());
    bind("grid_coord", buffers.grid_coord.get());
    bind("patch_order", buffers.patch_order.get());
    bind("serialized_inverse", buffers.serialized_inverse.get());
  }
}

void Encoder::precompute_serialized_pooling_metadata()
{
  if (config_.pooling_strides_.empty()) {
    return;
  }

  std::vector<SerializedPoolingDeviceStageView> stage_views;
  stage_views.reserve(serialized_pooling_stages_d_.size());
  for (auto & stage : serialized_pooling_stages_d_) {
    stage_views.push_back(
      SerializedPoolingDeviceStageView{
        stage.indices.get(), stage.indptr.get(), stage.head_indices.get(), stage.cluster.get(),
        stage.grid_coord.get(), stage.serialized_code.get(), stage.serialized_order.get(),
        stage.serialized_inverse.get(), stage.patch_order.get()});
  }

  pre_ptr_->generate_serialized_pooling_metadata(
    grid_coord_d_.get(), serialized_code_d_.get(), num_voxels_, stage_views,
    serialized_pooling_num_voxels_d_.get(), serialized_pooling_num_voxels_.get());

  if (serialized_pooling_num_voxels_[0] < num_voxels_) {
    logger_.warn(
      "A pooled level exceeded lidar.encoder.pooled_voxels_num_max, the input was truncated from " +
      std::to_string(num_voxels_) + " to " + std::to_string(serialized_pooling_num_voxels_[0]) +
      " voxels.");
    num_voxels_ = serialized_pooling_num_voxels_[0];
  }
}

bool Encoder::set_serialized_pooling_input_shapes()
{
  bool success = true;
  const auto num_orders = static_cast<std::int64_t>(config_.serialization_orders_.size());

  // serialized_pooling_num_voxels_[s] is the input count of stage s (entry 0 is num_voxels_).
  // [s + 1] is its pooled output count, which sets the SegmentCSR output shape and the shape of
  // the metadata consumed by later PTv3 blocks.
  for (std::size_t stage = 0; stage < serialized_pooling_stages_d_.size(); ++stage) {
    const auto prefix = "serialized_pooling_" + std::to_string(stage) + "_";
    const auto in_count = serialized_pooling_num_voxels_[stage];
    const auto out_count = serialized_pooling_num_voxels_[stage + 1];
    const auto set_shape = [this, &prefix, &success](
                             const std::string & field, const nvinfer1::Dims & dims) {
      success &= engine_ptr_->setInputShape((prefix + field).c_str(), dims);
    };
    set_shape("indices", nvinfer1::Dims{1, {in_count}});
    set_shape("indptr", nvinfer1::Dims{1, {out_count + 1}});
    set_shape("head_indices", nvinfer1::Dims{1, {out_count}});
    set_shape("grid_coord", nvinfer1::Dims{2, {out_count, 3}});
    set_shape(
      "patch_order",
      nvinfer1::Dims{2, {num_orders, config_.padded_voxel_count(out_count, stage + 1)}});
    set_shape("serialized_inverse", nvinfer1::Dims{2, {num_orders, out_count}});
  }

  return success;
}

void Encoder::add_head_inputs(
  std::vector<tensorrt_common::NetworkIO> & network_io,
  std::vector<tensorrt_common::ProfileDims> & profile_dims) const
{
  // The features and voxel coordinates of every encoder stage, plus the pooling clusters that
  // link every stage to the next one. Every one is optional, the model declares what it reads.
  const auto add_stage_io = [&network_io, &profile_dims](
                              const std::string & name, const nvinfer1::Dims & io_dims,
                              const nvinfer1::Dims & min_dims, const nvinfer1::Dims & opt_dims,
                              const nvinfer1::Dims & max_dims, const nvinfer1::DataType data_type) {
    network_io.emplace_back(name, io_dims, data_type, true);
    profile_dims.emplace_back(name, min_dims, opt_dims, max_dims, true);
  };
  const auto stage_count = config_.enc_channels_.size();
  for (std::size_t stage = 0; stage < stage_count; ++stage) {
    const auto counts = config_.stage_profile_counts(stage);
    const auto channels = config_.enc_channels_[stage];
    add_stage_io(
      stage_feature_name(stage), nvinfer1::Dims{2, {-1, channels}},
      nvinfer1::Dims{2, {counts[0], channels}}, nvinfer1::Dims{2, {counts[1], channels}},
      nvinfer1::Dims{2, {counts[2], channels}}, nvinfer1::DataType::kFLOAT);
    add_stage_io(
      stage_grid_coord_name(stage), nvinfer1::Dims{2, {-1, 3}}, nvinfer1::Dims{2, {counts[0], 3}},
      nvinfer1::Dims{2, {counts[1], 3}}, nvinfer1::Dims{2, {counts[2], 3}},
      nvinfer1::DataType::kINT32);
  }
  for (std::size_t stage = 0; stage + 1 < stage_count; ++stage) {
    const auto counts = config_.stage_profile_counts(stage);
    add_stage_io(
      pooling_cluster_name(stage), nvinfer1::Dims{1, {-1}}, nvinfer1::Dims{1, {counts[0]}},
      nvinfer1::Dims{1, {counts[1]}}, nvinfer1::Dims{1, {counts[2]}}, nvinfer1::DataType::kINT64);
  }
}

void Encoder::bind_head_inputs(tensorrt_common::TrtCommon & engine) const
{
  const auto stage_count = config_.enc_channels_.size();
  for (std::size_t stage = 0; stage < stage_count; ++stage) {
    engine.setTensorAddress(stage_feature_name(stage).c_str(), stage_features(stage));
    engine.setTensorAddress(stage_grid_coord_name(stage).c_str(), stage_grid_coord(stage));
  }
  for (std::size_t stage = 0; stage + 1 < stage_count; ++stage) {
    engine.setTensorAddress(pooling_cluster_name(stage).c_str(), pooling_cluster(stage));
  }
}

bool Encoder::set_head_input_shapes(tensorrt_common::TrtCommon & engine) const
{
  // serialized_pooling_num_voxels_[s] is the voxel count of encoder stage s. The engine skips the
  // shapes of the stages the model does not read.
  const auto stage_count = config_.enc_channels_.size();
  bool success = true;
  for (std::size_t stage = 0; stage < stage_count; ++stage) {
    const auto count = serialized_pooling_num_voxels_[stage];
    success &= engine.setInputShape(
      stage_feature_name(stage).c_str(), nvinfer1::Dims{2, {count, config_.enc_channels_[stage]}});
    success &=
      engine.setInputShape(stage_grid_coord_name(stage).c_str(), nvinfer1::Dims{2, {count, 3}});
  }
  for (std::size_t stage = 0; stage + 1 < stage_count; ++stage) {
    success &= engine.setInputShape(
      pooling_cluster_name(stage).c_str(),
      nvinfer1::Dims{1, {serialized_pooling_num_voxels_[stage]}});
  }
  return success;
}

std::int64_t Encoder::stage_voxel_count(const std::size_t stage) const
{
  return serialized_pooling_num_voxels_[stage];
}

float * Encoder::stage_features(const std::size_t stage) const
{
  return stage_feat_d_.at(stage).get();
}

// The voxel coordinates, serialization and attention order of stage 0 are the encoder input
// ones, every deeper stage has those of the pooling that produced it.
std::int32_t * Encoder::stage_grid_coord(const std::size_t stage) const
{
  return stage == 0 ? grid_coord_d_.get()
                    : serialized_pooling_stages_d_.at(stage - 1).grid_coord.get();
}

std::int64_t * Encoder::stage_patch_order(const std::size_t stage) const
{
  return stage == 0 ? pre_ptr_->input_level_patch_order()
                    : serialized_pooling_stages_d_.at(stage - 1).patch_order.get();
}

std::int64_t * Encoder::stage_serialized_inverse(const std::size_t stage) const
{
  return stage == 0 ? pre_ptr_->input_level_serialized_inverse()
                    : serialized_pooling_stages_d_.at(stage - 1).serialized_inverse.get();
}

std::int64_t * Encoder::pooling_cluster(const std::size_t stage) const
{
  return serialized_pooling_stages_d_.at(stage).cluster.get();
}

bool Encoder::preprocess(const PointCloudView & cloud, const SourceCapture & capture)
{
  if (cloud.format == CloudFormat::UNKNOWN) {
    logger_.warn(
      "Skipping a frame with an unsupported point cloud type. Expected one of: XYZIRCAEDT (10 "
      "fields), XYZIRADRT (9 fields), XYZIRC (6 fields), or XYZI (4 fields).");
    return false;
  }
  const auto num_points = cloud.num_points;
  if (num_points == 0) {
    logger_.error("Empty pointcloud. Skipping inference.");
    return false;
  }
  if (num_points > static_cast<std::size_t>(config_.cloud_capacity_)) {
    logger_.warn(
      "Skipping a frame of " + std::to_string(num_points) +
      " points, it exceeds the cloud capacity (" + std::to_string(config_.cloud_capacity_) +
      "). Increase cloud_capacity.");
    return false;
  }

  generate_point_features_launch(
    cloud.device_data, cloud.format, num_points, points_d_.get(), config_.threads_per_block_,
    stream_);
  CHECK_CUDA_ERROR(cudaPeekAtLastError());
  frame_ = LidarFrame{points_d_.get(), num_points, cloud.device_data, cloud.format};

  std::size_t num_cropped_points = 0;
  num_voxels_ = pre_ptr_->generate_voxels(
    frame_.points, frame_.num_points, voxels_d_.get(), num_points_per_voxel_d_.get(),
    grid_coord_d_.get(), serialized_code_d_.get(), capture.inverse_map, &num_cropped_points);
  num_cropped_points_ = static_cast<std::int64_t>(num_cropped_points);

  if (capture.cropped_source_points != nullptr) {
    pre_ptr_->extract_cropped_source_points(
      frame_.source_points, frame_.format, frame_.num_points, capture.cropped_source_points);
  }

  if (num_voxels_ > config_.max_num_voxels_) {
    logger_.warn(
      "Actual number of voxels (" + std::to_string(num_voxels_) +
      ") is over the limit for the actual optimization profile (" +
      std::to_string(config_.max_num_voxels_) + "). Clipping to the limit.");
    num_voxels_ = config_.max_num_voxels_;
  }

  precompute_serialized_pooling_metadata();
  if (num_voxels_ < config_.min_num_voxels_) {
    logger_.error(
      "Too few voxels (" + std::to_string(num_voxels_) + ") for the actual optimization profile (" +
      std::to_string(config_.min_num_voxels_) + ").");
    return false;
  }
  return true;
}

bool Encoder::infer()
{
  engine_ptr_->setInputShape(
    "voxels", nvinfer1::Dims{
                3, {num_voxels_, config_.max_points_per_voxel_, config_.num_point_feature_size_}});
  engine_ptr_->setInputShape("num_points_per_voxel", nvinfer1::Dims{1, {num_voxels_}});
  engine_ptr_->setInputShape("grid_coord", nvinfer1::Dims{2, {num_voxels_, 3}});
  const auto num_orders = static_cast<std::int64_t>(config_.serialization_orders_.size());
  if (!engine_ptr_->setInputShape(
        "patch_order",
        nvinfer1::Dims{2, {num_orders, config_.padded_voxel_count(num_voxels_, 0)}})) {
    logger_.error("Failed to set patch_order input shape.");
    return false;
  }
  if (!engine_ptr_->setInputShape(
        "serialized_inverse", nvinfer1::Dims{2, {num_orders, num_voxels_}})) {
    logger_.error("Failed to set serialized_inverse input shape.");
    return false;
  }

  if (!set_serialized_pooling_input_shapes()) {
    logger_.error("Failed to set serialized pooling input shapes.");
    return false;
  }

  if (!engine_ptr_->enqueueV3(stream_)) {
    logger_.error("Fail to enqueue the lidar encoder.");
    return false;
  }
  return true;
}

}  // namespace autoware::sparsedrive::lidar
