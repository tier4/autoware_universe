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

#include "autoware/sparsedrive/online_map/head.hpp"

#include <autoware/cuda_utils/cuda_check_error.hpp>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace autoware::sparsedrive::online_map
{
namespace
{

void check_time_interval(const char * name, const float map_value, const float detection_value)
{
  if (map_value != detection_value) {
    throw std::runtime_error(
      std::string("online_map.") + name + " (" + std::to_string(map_value) +
      ") differs from detection3d." + name + " (" + std::to_string(detection_value) +
      "): the online map head shares the temporal state of the detection head.");
  }
}

}  // namespace

Head::Head(
  std::unique_ptr<tensorrt_common::TrtCommon> engine, const HeadConfig & config,
  const lidar::Encoder * lidar_encoder, const detection3d::Head & detection3d_head,
  cudaStream_t stream, const Logger & logger)
: config_(config),
  lidar_encoder_(lidar_encoder),
  stream_(stream),
  logger_(logger),
  engine_ptr_(std::move(engine)),
  memory_(config.num_temp_instances_, config.embed_dims_, config.anchor_dim(), stream),
  postprocess_(config)
{
  const auto & detection3d_config = detection3d_head.config();
  check_time_interval(
    "default_time_interval", config_.default_time_interval_,
    detection3d_config.default_time_interval_);
  check_time_interval(
    "min_time_interval", config_.min_time_interval_, detection3d_config.min_time_interval_);
  check_time_interval(
    "max_time_interval", config_.max_time_interval_, detection3d_config.max_time_interval_);

  using autoware::cuda_utils::make_unique;
  using autoware::cuda_utils::make_unique_host;
  const auto num_anchor = static_cast<std::int64_t>(config_.num_anchor_);
  const auto num_classes = static_cast<std::int64_t>(config_.class_names_.size());
  const auto num_temp = static_cast<std::int64_t>(config_.num_temp_instances_);
  const auto embed_dims = static_cast<std::int64_t>(config_.embed_dims_);
  const auto anchor_dim = static_cast<std::int64_t>(config_.anchor_dim());
  classification_d_ = make_unique<float[]>(config_.num_anchor_ * config_.class_names_.size());
  prediction_d_ = make_unique<float[]>(config_.num_anchor_ * config_.anchor_dim());
  classification_h_ = make_unique_host<float[]>(
    config_.num_anchor_ * config_.class_names_.size(), cudaHostAllocDefault);
  prediction_h_ =
    make_unique_host<float[]>(config_.num_anchor_ * config_.anchor_dim(), cudaHostAllocDefault);

  std::vector<tensorrt_common::NetworkIO> network_io;
  std::vector<tensorrt_common::ProfileDims> profile_dims;
  if (lidar_encoder_ != nullptr) {
    lidar_encoder_->add_head_inputs(network_io, profile_dims);
  }
  const auto kFloat = nvinfer1::DataType::kFLOAT;
  network_io.emplace_back(
    "map_temp_instance_feature", nvinfer1::Dims{3, {1, num_temp, embed_dims}}, kFloat);
  network_io.emplace_back("map_temp_anchor", nvinfer1::Dims{3, {1, num_temp, anchor_dim}}, kFloat);
  network_io.emplace_back("map_temp_confidence", nvinfer1::Dims{2, {1, num_temp}}, kFloat);
  network_io.emplace_back("temp_valid", nvinfer1::Dims{1, {1}}, kFloat);
  network_io.emplace_back("time_interval", nvinfer1::Dims{1, {1}}, kFloat);
  network_io.emplace_back("prev2current", nvinfer1::Dims{3, {1, 4, 4}}, kFloat);
  network_io.emplace_back(
    "map_classification", nvinfer1::Dims{3, {1, num_anchor, num_classes}}, kFloat);
  network_io.emplace_back("map_prediction", nvinfer1::Dims{3, {1, num_anchor, anchor_dim}}, kFloat);
  network_io.emplace_back(
    "map_temp_instance_feature_out", nvinfer1::Dims{3, {1, num_temp, embed_dims}}, kFloat);
  network_io.emplace_back(
    "map_temp_anchor_out", nvinfer1::Dims{3, {1, num_temp, anchor_dim}}, kFloat);
  network_io.emplace_back("map_temp_confidence_out", nvinfer1::Dims{2, {1, num_temp}}, kFloat);
  // The context of the motion head, a graph without one leaves them out
  const std::vector<std::pair<std::string, nvinfer1::Dims>> context_outputs{
    {"map_instance_feature", nvinfer1::Dims{3, {1, num_anchor, embed_dims}}},
    {"map_anchor_embed", nvinfer1::Dims{3, {1, num_anchor, embed_dims}}},
    {"map_score", nvinfer1::Dims{2, {1, num_anchor}}}};
  for (const auto & [name, dims] : context_outputs) {
    network_io.emplace_back(name, dims, kFloat, true);
  }

  // Listed from the parsed graph, a query for a tensor the graph lacks would log an engine error
  const auto declared = engine_ptr_->getIOTensorNames();
  if (!engine_ptr_->setup(
        std::make_unique<std::vector<tensorrt_common::ProfileDims>>(profile_dims),
        std::make_unique<std::vector<tensorrt_common::NetworkIO>>(network_io))) {
    throw std::runtime_error("Failed to setup the online map head TRT engine.");
  }

  const auto bind = [this](const std::string & name, void * data) {
    engine_ptr_->setTensorAddress(name.c_str(), data);
  };
  if (lidar_encoder_ != nullptr) {
    lidar_encoder_->bind_head_inputs(*engine_ptr_);
  }
  const auto & temporal_state = detection3d_head.temporal_state();
  bind("map_temp_instance_feature", memory_.instance_feature_in());
  bind("map_temp_anchor", memory_.anchor_in());
  bind("map_temp_confidence", memory_.confidence_in());
  bind("temp_valid", temporal_state.valid_in());
  bind("time_interval", temporal_state.time_interval_in());
  bind("prev2current", temporal_state.prev2current_in());
  bind("map_classification", classification_d_.get());
  bind("map_prediction", prediction_d_.get());
  bind("map_temp_instance_feature_out", memory_.instance_feature_out());
  bind("map_temp_anchor_out", memory_.anchor_out());
  bind("map_temp_confidence_out", memory_.confidence_out());
  for (const auto & [name, dims] : context_outputs) {
    if (declared.count(name) == 0) {
      continue;
    }
    std::size_t size = 1;
    for (std::int32_t axis = 0; axis < dims.nbDims; ++axis) {
      size *= static_cast<std::size_t>(dims.d[axis]);
    }
    auto & buffer = context_d_[name];
    buffer = make_unique<float[]>(size);
    bind(name, buffer.get());
  }
}

float * Head::context_output(const std::string & name) const
{
  const auto it = context_d_.find(name);
  return it == context_d_.end() ? nullptr : it->second.get();
}

bool Head::enqueue()
{
  if (lidar_encoder_ != nullptr && !lidar_encoder_->set_head_input_shapes(*engine_ptr_)) {
    logger_.error("Failed to set the online map head input shapes.");
    return false;
  }
  if (!engine_ptr_->enqueueV3(stream_)) {
    logger_.error("Fail to enqueue the online map head.");
    return false;
  }
  return true;
}

void Head::commit()
{
  CHECK_CUDA_ERROR(cudaMemcpyAsync(
    classification_h_.get(), classification_d_.get(),
    config_.num_anchor_ * config_.class_names_.size() * sizeof(float), cudaMemcpyDeviceToHost,
    stream_));
  CHECK_CUDA_ERROR(cudaMemcpyAsync(
    prediction_h_.get(), prediction_d_.get(),
    config_.num_anchor_ * config_.anchor_dim() * sizeof(float), cudaMemcpyDeviceToHost, stream_));
  memory_.commit();
}

std::vector<Polyline> Head::decode() const
{
  return postprocess_.decode(classification_h_.get(), prediction_h_.get());
}

}  // namespace autoware::sparsedrive::online_map
