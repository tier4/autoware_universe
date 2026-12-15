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

#include "autoware/sparsedrive/detection3d/head.hpp"

#include <autoware/cuda_utils/cuda_check_error.hpp>

#include <algorithm>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace autoware::sparsedrive::detection3d
{

Head::Head(
  std::unique_ptr<tensorrt_common::TrtCommon> engine, const HeadConfig & config,
  const lidar::Encoder * lidar_encoder, const camera::Encoder * camera_encoder, cudaStream_t stream,
  const Logger & logger)
: config_(config),
  lidar_encoder_(lidar_encoder),
  camera_encoder_(camera_encoder),
  stream_(stream),
  logger_(logger),
  engine_ptr_(std::move(engine))
{
  if (lidar_encoder_ == nullptr && camera_encoder_ == nullptr) {
    throw std::runtime_error("The detection head needs the lidar or the camera encoder.");
  }

  using autoware::cuda_utils::make_unique;
  using autoware::cuda_utils::make_unique_host;
  const auto classification_size = config_.num_anchor_ * config_.detection_class_names_.size();
  const auto prediction_size = config_.num_anchor_ * Postprocess::anchor_dim;
  const auto quality_size = config_.num_anchor_ * Postprocess::quality_dim;
  classification_d_ = make_unique<float[]>(classification_size);
  prediction_d_ = make_unique<float[]>(prediction_size);
  quality_d_ = make_unique<float[]>(quality_size);
  state_query_index_d_ = make_unique<std::int64_t[]>(config_.num_temp_instances_);
  classification_h_ = make_unique_host<float[]>(classification_size, cudaHostAllocDefault);
  prediction_h_ = make_unique_host<float[]>(prediction_size, cudaHostAllocDefault);
  quality_h_ = make_unique_host<float[]>(quality_size, cudaHostAllocDefault);
  state_query_index_h_ =
    make_unique_host<std::int64_t[]>(config_.num_temp_instances_, cudaHostAllocDefault);
  instance_feature_d_ = make_unique<float[]>(config_.num_anchor_ * config_.embed_dims_);
  postprocess_ptr_ = std::make_unique<Postprocess>(config_);
  temporal_state_ptr_ = std::make_unique<TemporalState>(config_, stream_);
  instance_tracker_ptr_ = std::make_unique<InstanceTracker>(
    config_.num_anchor_, config_.num_temp_instances_, config_.track_birth_score_);

  std::vector<tensorrt_common::NetworkIO> network_io;
  std::vector<tensorrt_common::ProfileDims> profile_dims;
  if (lidar_encoder_ != nullptr) {
    lidar_encoder_->add_head_inputs(network_io, profile_dims);
  }
  if (camera_encoder_ != nullptr) {
    camera_encoder_->add_head_inputs(network_io, profile_dims);
  }

  // The instance memory of the last frame and how the incoming frame relates to it
  const auto num_classes = static_cast<std::int64_t>(config_.detection_class_names_.size());
  const auto num_anchor = static_cast<std::int64_t>(config_.num_anchor_);
  const auto num_temp = static_cast<std::int64_t>(config_.num_temp_instances_);
  const auto embed_dims = static_cast<std::int64_t>(config_.embed_dims_);
  const auto anchor_dim = static_cast<std::int64_t>(Postprocess::anchor_dim);
  const auto quality_dim = static_cast<std::int64_t>(Postprocess::quality_dim);
  const auto add_static_io = [&network_io](
                               const std::string & name, const nvinfer1::Dims & dims,
                               const nvinfer1::DataType data_type) {
    network_io.emplace_back(name, dims, data_type);
  };
  add_static_io(
    "temp_instance_feature", nvinfer1::Dims{3, {1, num_temp, embed_dims}},
    nvinfer1::DataType::kFLOAT);
  add_static_io(
    "temp_anchor", nvinfer1::Dims{3, {1, num_temp, anchor_dim}}, nvinfer1::DataType::kFLOAT);
  add_static_io("temp_confidence", nvinfer1::Dims{2, {1, num_temp}}, nvinfer1::DataType::kFLOAT);
  add_static_io("temp_valid", nvinfer1::Dims{1, {1}}, nvinfer1::DataType::kFLOAT);
  add_static_io("time_interval", nvinfer1::Dims{1, {1}}, nvinfer1::DataType::kFLOAT);
  add_static_io("prev2current", nvinfer1::Dims{3, {1, 4, 4}}, nvinfer1::DataType::kFLOAT);

  // Outputs: the last decoder layer of every query and the memory of the next frame
  add_static_io(
    "classification", nvinfer1::Dims{3, {1, num_anchor, num_classes}}, nvinfer1::DataType::kFLOAT);
  add_static_io(
    "prediction", nvinfer1::Dims{3, {1, num_anchor, anchor_dim}}, nvinfer1::DataType::kFLOAT);
  add_static_io(
    "quality", nvinfer1::Dims{3, {1, num_anchor, quality_dim}}, nvinfer1::DataType::kFLOAT);
  add_static_io(
    "temp_instance_feature_out", nvinfer1::Dims{3, {1, num_temp, embed_dims}},
    nvinfer1::DataType::kFLOAT);
  add_static_io(
    "temp_anchor_out", nvinfer1::Dims{3, {1, num_temp, anchor_dim}}, nvinfer1::DataType::kFLOAT);
  add_static_io(
    "temp_confidence_out", nvinfer1::Dims{2, {1, num_temp}}, nvinfer1::DataType::kFLOAT);
  add_static_io(
    "temp_query_index_out", nvinfer1::Dims{2, {1, num_temp}}, nvinfer1::DataType::kINT64);
  // The queries the motion head reads, a graph without a motion head may leave them out
  network_io.emplace_back(
    "instance_feature", nvinfer1::Dims{3, {1, num_anchor, embed_dims}}, nvinfer1::DataType::kFLOAT,
    true);

  // Listed from the parsed graph, a query for a tensor the graph lacks would log an engine error
  has_instance_feature_ = engine_ptr_->getIOTensorNames().count("instance_feature") > 0;
  if (!engine_ptr_->setup(
        std::make_unique<std::vector<tensorrt_common::ProfileDims>>(profile_dims),
        std::make_unique<std::vector<tensorrt_common::NetworkIO>>(network_io))) {
    throw std::runtime_error("Failed to setup the detection head TRT engine.");
  }

  const auto bind = [this](const char * name, void * data) {
    engine_ptr_->setTensorAddress(name, data);
  };
  if (lidar_encoder_ != nullptr) {
    lidar_encoder_->bind_head_inputs(*engine_ptr_);
  }
  if (camera_encoder_ != nullptr) {
    camera_encoder_->bind_head_inputs(*engine_ptr_);
  }
  const auto & memory = temporal_state_ptr_->memory();
  bind("temp_instance_feature", memory.instance_feature_in());
  bind("temp_anchor", memory.anchor_in());
  bind("temp_confidence", memory.confidence_in());
  bind("temp_valid", temporal_state_ptr_->valid_in());
  bind("time_interval", temporal_state_ptr_->time_interval_in());
  bind("prev2current", temporal_state_ptr_->prev2current_in());
  bind("classification", classification_d_.get());
  bind("prediction", prediction_d_.get());
  bind("quality", quality_d_.get());
  bind("temp_instance_feature_out", memory.instance_feature_out());
  bind("temp_anchor_out", memory.anchor_out());
  bind("temp_confidence_out", memory.confidence_out());
  bind("temp_query_index_out", state_query_index_d_.get());
  if (has_instance_feature_) {
    bind("instance_feature", instance_feature_d_.get());
  }
}

bool Head::begin_frame(const StampedEgoPose & ego_pose)
{
  return temporal_state_ptr_->begin_frame(ego_pose);
}

bool Head::enqueue()
{
  bool shapes_ok = true;
  if (lidar_encoder_ != nullptr) {
    shapes_ok &= lidar_encoder_->set_head_input_shapes(*engine_ptr_);
  }
  if (camera_encoder_ != nullptr) {
    shapes_ok &= camera_encoder_->set_head_input_shapes(*engine_ptr_);
  }
  if (!shapes_ok) {
    logger_.error("Failed to set the detection head input shapes.");
    return false;
  }
  if (!engine_ptr_->enqueueV3(stream_)) {
    logger_.error("Fail to enqueue the detection head.");
    return false;
  }
  return true;
}

void Head::commit()
{
  const auto copy = [this](auto * host, const auto * device, const std::size_t count) {
    CHECK_CUDA_ERROR(
      cudaMemcpyAsync(host, device, count * sizeof(*host), cudaMemcpyDeviceToHost, stream_));
  };
  copy(
    classification_h_.get(), classification_d_.get(),
    config_.num_anchor_ * config_.detection_class_names_.size());
  copy(prediction_h_.get(), prediction_d_.get(), config_.num_anchor_ * Postprocess::anchor_dim);
  copy(quality_h_.get(), quality_d_.get(), config_.num_anchor_ * Postprocess::quality_dim);
  copy(state_query_index_h_.get(), state_query_index_d_.get(), config_.num_temp_instances_);
  temporal_state_ptr_->commit_frame();
}

std::vector<Box3D> Head::decode(const bool continues_stream)
{
  auto queries = postprocess_ptr_->decode_queries(
    classification_h_.get(), prediction_h_.get(), quality_h_.get());
  instance_tracker_ptr_->assign(continues_stream, queries);
  instance_tracker_ptr_->commit(state_query_index_h_.get());
  return postprocess_ptr_->select(std::move(queries));
}

}  // namespace autoware::sparsedrive::detection3d
