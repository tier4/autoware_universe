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

#include "autoware/sparsedrive/motion/head.hpp"

#include <autoware/cuda_utils/cuda_check_error.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace autoware::sparsedrive::motion
{

Head::Head(
  std::unique_ptr<tensorrt_common::TrtCommon> engine, const HeadConfig & config,
  const detection3d::Head & detection3d_head, const online_map::Head * online_map_head,
  cudaStream_t stream, const Logger & logger)
: config_(config),
  detection3d_head_(detection3d_head),
  online_map_head_(online_map_head),
  stream_(stream),
  logger_(logger),
  engine_ptr_(std::move(engine))
{
  const auto & detection3d_config = detection3d_head_.config();
  using autoware::cuda_utils::make_unique;
  using autoware::cuda_utils::make_unique_host;
  const auto num_anchor_size = detection3d_config.num_anchor_;
  const auto agent_modes_size = static_cast<std::size_t>(config_.agent_modes());
  const auto agent_size =
    num_anchor_size * agent_modes_size * static_cast<std::size_t>(config_.agent_steps()) * 2;
  agent_mode_logits_d_ = make_unique<float[]>(num_anchor_size * agent_modes_size);
  agent_trajectories_d_ = make_unique<float[]>(agent_size);
  agent_mode_logits_h_ =
    make_unique_host<float[]>(num_anchor_size * agent_modes_size, cudaHostAllocDefault);
  agent_trajectories_h_ = make_unique_host<float[]>(agent_size, cudaHostAllocDefault);
  state_ptr_ = std::make_unique<State>(
    config_, detection3d_config.num_anchor_, detection3d_config.num_temp_instances_,
    detection3d_config.embed_dims_, stream_);
  postprocess_ptr_ = std::make_unique<Postprocess>(config_);

  const auto num_classes =
    static_cast<std::int64_t>(detection3d_config.detection_class_names_.size());
  const auto num_anchor = static_cast<std::int64_t>(detection3d_config.num_anchor_);
  const auto num_temp = static_cast<std::int64_t>(detection3d_config.num_temp_instances_);
  const auto embed_dims = static_cast<std::int64_t>(detection3d_config.embed_dims_);
  const auto anchor_dim = static_cast<std::int64_t>(detection3d::Postprocess::anchor_dim);
  const auto queue_length = config_.queue_length();
  const auto queue_slots = static_cast<std::int64_t>(state_ptr_->queue_slots());
  const auto agent_modes = config_.agent_modes();
  std::vector<tensorrt_common::NetworkIO> network_io;
  const auto add_io = [&network_io](
                        const std::string & name, const nvinfer1::Dims & dims,
                        const nvinfer1::DataType data_type) {
    network_io.emplace_back(name, dims, data_type);
  };
  const auto kFloat = nvinfer1::DataType::kFLOAT;
  const auto kInt64 = nvinfer1::DataType::kINT64;
  add_io("instance_feature", nvinfer1::Dims{3, {1, num_anchor, embed_dims}}, kFloat);
  add_io("prediction", nvinfer1::Dims{3, {1, num_anchor, anchor_dim}}, kFloat);
  add_io("classification", nvinfer1::Dims{3, {1, num_anchor, num_classes}}, kFloat);
  for (const std::string suffix : {"", "_out"}) {
    add_io(
      "queue_feature" + suffix, nvinfer1::Dims{4, {1, queue_length, queue_slots, embed_dims}},
      kFloat);
    add_io(
      "queue_anchor" + suffix, nvinfer1::Dims{4, {1, queue_length, queue_slots, anchor_dim}},
      kFloat);
    add_io("queue_map" + suffix, nvinfer1::Dims{3, {1, queue_length, queue_slots}}, kInt64);
    add_io("queue_count" + suffix, nvinfer1::Dims{1, {1}}, kInt64);
    add_io("queue_age" + suffix, nvinfer1::Dims{1, {1}}, kInt64);
  }
  add_io("carried_index", nvinfer1::Dims{2, {1, num_temp}}, kInt64);
  add_io("temp_valid", nvinfer1::Dims{1, {1}}, kFloat);
  add_io("prev2current", nvinfer1::Dims{3, {1, 4, 4}}, kFloat);
  add_io("agent_mode_logits", nvinfer1::Dims{3, {1, num_anchor, agent_modes}}, kFloat);
  add_io(
    "agent_trajectories", nvinfer1::Dims{5, {1, num_anchor, agent_modes, config_.agent_steps(), 2}},
    kFloat);

  // The map context a graph attending to the map reads, by the names of the online map head
  std::vector<std::string> map_context;
  if (online_map_head_ != nullptr) {
    const auto & map_config = online_map_head_->config();
    const auto map_anchor = static_cast<std::int64_t>(map_config.num_anchor_);
    const auto map_embed_dims = static_cast<std::int64_t>(map_config.embed_dims_);
    const auto declared = engine_ptr_->getIOTensorNames();
    const std::vector<std::pair<std::string, nvinfer1::Dims>> context_inputs{
      {"map_instance_feature", nvinfer1::Dims{3, {1, map_anchor, map_embed_dims}}},
      {"map_anchor_embed", nvinfer1::Dims{3, {1, map_anchor, map_embed_dims}}},
      {"map_score", nvinfer1::Dims{2, {1, map_anchor}}}};
    for (const auto & [name, dims] : context_inputs) {
      network_io.emplace_back(name, dims, kFloat, true);
      if (declared.count(name) > 0) {
        map_context.push_back(name);
      }
    }
  }
  if (!engine_ptr_->setup(
        nullptr, std::make_unique<std::vector<tensorrt_common::NetworkIO>>(network_io))) {
    throw std::runtime_error("Failed to setup the motion head TRT engine.");
  }

  const auto bind = [this](const char * name, void * data) {
    engine_ptr_->setTensorAddress(name, data);
  };
  const auto & state = *state_ptr_;
  const auto & temporal_state = detection3d_head_.temporal_state();
  bind("instance_feature", detection3d_head_.instance_feature());
  bind("prediction", detection3d_head_.prediction());
  bind("classification", detection3d_head_.classification());
  bind("queue_feature", state.queue_feature_in());
  bind("queue_anchor", state.queue_anchor_in());
  bind("queue_map", state.queue_map_in());
  bind("queue_count", state.queue_count_in());
  bind("queue_age", state.queue_age_in());
  bind("carried_index", state.carried_index_in());
  bind("temp_valid", temporal_state.valid_in());
  bind("prev2current", temporal_state.prev2current_in());
  bind("agent_mode_logits", agent_mode_logits_d_.get());
  bind("agent_trajectories", agent_trajectories_d_.get());
  bind("queue_feature_out", state.queue_feature_out());
  bind("queue_anchor_out", state.queue_anchor_out());
  bind("queue_map_out", state.queue_map_out());
  bind("queue_count_out", state.queue_count_out());
  bind("queue_age_out", state.queue_age_out());
  for (const auto & name : map_context) {
    bind(name.c_str(), online_map_head_->context_output(name));
  }
}

bool Head::enqueue()
{
  if (!engine_ptr_->enqueueV3(stream_)) {
    logger_.error("Fail to enqueue the motion head.");
    return false;
  }
  return true;
}

void Head::commit()
{
  const auto copy = [this](float * host, const float * device, const std::size_t count) {
    CHECK_CUDA_ERROR(
      cudaMemcpyAsync(host, device, count * sizeof(float), cudaMemcpyDeviceToHost, stream_));
  };
  const auto num_anchor = detection3d_head_.config().num_anchor_;
  const auto agent_modes = static_cast<std::size_t>(config_.agent_modes());
  copy(agent_mode_logits_h_.get(), agent_mode_logits_d_.get(), num_anchor * agent_modes);
  copy(
    agent_trajectories_h_.get(), agent_trajectories_d_.get(),
    num_anchor * agent_modes * static_cast<std::size_t>(config_.agent_steps()) * 2);
  state_ptr_->commit_frame(detection3d_head_.state_query_index());
}

Result Head::decode(const std::vector<Box3D> & boxes) const
{
  return Result{
    postprocess_ptr_->agent_modes(agent_mode_logits_h_.get(), agent_trajectories_h_.get(), boxes)};
}

}  // namespace autoware::sparsedrive::motion
