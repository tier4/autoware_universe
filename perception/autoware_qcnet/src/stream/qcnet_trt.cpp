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

#include "autoware/qcnet/stream/qcnet_trt.hpp"

#include <autoware/cuda_utils/cuda_check_error.hpp>

#include <NvInferRuntime.h>

#include <functional>
#include <initializer_list>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace autoware::qcnet::stream
{
namespace
{
using nvinfer1::DataType;
using nvinfer1::Dims;
using tensorrt_common::NetworkIO;
using tensorrt_common::ProfileDims;
using tensorrt_common::TrtCommon;

struct Sizes
{
  int64_t N, T, M, P;
};

using TensorList = std::vector<std::pair<std::string, DataType>>;

const TensorList kMapInputs = {
  {"polygon_position", DataType::kFLOAT},  {"polygon_orientation", DataType::kFLOAT},
  {"polygon_type", DataType::kINT32},      {"polygon_is_intersection", DataType::kINT32},
  {"polygon_edge_type", DataType::kINT32}, {"point_position", DataType::kFLOAT},
  {"point_orientation", DataType::kFLOAT}, {"point_magnitude", DataType::kFLOAT},
  {"point_type", DataType::kINT32},        {"point_side", DataType::kINT32},
  {"point_valid", DataType::kBOOL},
};
const TensorList kMapOutputs = {{"x_pl", DataType::kFLOAT}};
const TensorList kStepInputs = {
  {"agent_position", DataType::kFLOAT},
  {"agent_heading", DataType::kFLOAT},
  {"agent_velocity", DataType::kFLOAT},
  {"agent_valid", DataType::kBOOL},
  {"agent_type", DataType::kINT32},
  {"agent_slot", DataType::kINT32},
  {"x_pl", DataType::kFLOAT},
  {"polygon_position", DataType::kFLOAT},
  {"polygon_orientation", DataType::kFLOAT},
  {"feat_cache", DataType::kFLOAT},
  {"out_cache", DataType::kFLOAT},
};
const TensorList kStepOutputs = {
  {"feat_cache_next", DataType::kFLOAT}, {"out_cache_next", DataType::kFLOAT}};
const TensorList kDecoderInputs = {
  {"agent_position", DataType::kFLOAT},   {"agent_heading", DataType::kFLOAT},
  {"agent_valid", DataType::kBOOL},       {"agent_slot", DataType::kINT32},
  {"target_index", DataType::kINT32},     {"x_pl", DataType::kFLOAT},
  {"polygon_position", DataType::kFLOAT}, {"polygon_orientation", DataType::kFLOAT},
  {"out_cache", DataType::kFLOAT},
};
const TensorList kDecoderOutputs = {
  {"trajectories", DataType::kFLOAT}, {"scores", DataType::kFLOAT}};

std::string to_string(const Dims & dims)
{
  std::ostringstream ss;
  ss << "[";
  for (int32_t i = 0; i < dims.nbDims; ++i) {
    ss << (i > 0 ? ", " : "") << dims.d[i];
  }
  ss << "]";
  return ss.str();
}

size_t volume(const Dims & dims)
{
  size_t n = 1;
  for (int32_t i = 0; i < dims.nbDims; ++i) {
    n *= static_cast<size_t>(dims.d[i]);
  }
  return n;
}

/// Shapes of the model's IO tensors by name, read from the parsed network (before setup).
std::vector<std::pair<std::string, Dims>> model_shapes(const TrtCommon & trt)
{
  std::vector<std::pair<std::string, Dims>> shapes;
  for (int32_t i = 0; i < trt.getNbIOTensors(); ++i) {
    shapes.emplace_back(trt.getIOTensorName(i), trt.getTensorShape(i));
  }
  return shapes;
}

Dims find_shape(
  const std::vector<std::pair<std::string, Dims>> & shapes, const std::string & name,
  const std::string & graph)
{
  for (const auto & [n, d] : shapes) {
    if (n == name) {
      return d;
    }
  }
  throw std::runtime_error("QCNet " + graph + " graph has no tensor '" + name + "'");
}

/**
 * Check every IO tensor of a graph against `dims_of(name, dynamic)` (-1 = any), then set the graph
 * up with one optimization profile.
 */
void setup_graph(
  TrtCommon & trt, const std::string & graph, const TensorList & inputs, const TensorList & outputs,
  const std::function<Dims(const std::string &, const Sizes &)> & dims_of, const Sizes & min,
  const Sizes & opt, const Sizes & max)
{
  const Sizes dynamic{-1, -1, -1, -1};
  const auto shapes = model_shapes(trt);
  if (shapes.size() != inputs.size() + outputs.size()) {
    throw std::runtime_error(
      "QCNet " + graph + " graph declares " + std::to_string(shapes.size()) + " IO tensors, " +
      std::to_string(inputs.size() + outputs.size()) + " expected");
  }
  for (const auto & [name, actual] : shapes) {
    const auto expected = dims_of(name, dynamic);  // throws on an unknown tensor name
    bool same = actual.nbDims == expected.nbDims;
    for (int32_t d = 0; same && d < expected.nbDims; ++d) {
      same = expected.d[d] < 0 || actual.d[d] == expected.d[d];
    }
    if (!same) {
      throw std::runtime_error(
        "QCNet " + graph + " tensor '" + name + "' has shape " + to_string(actual) +
        ", but model_params expect " + to_string(expected) +
        " (check num_historical_steps / num_future_steps / num_modes)");
    }
  }

  auto profile_dims = std::make_unique<std::vector<ProfileDims>>();
  auto network_io = std::make_unique<std::vector<NetworkIO>>();
  for (const auto & [name, dtype] : inputs) {
    profile_dims->emplace_back(name, dims_of(name, min), dims_of(name, opt), dims_of(name, max));
    network_io->emplace_back(name, dims_of(name, dynamic), dtype);
  }
  for (const auto & [name, dtype] : outputs) {
    network_io->emplace_back(name, dims_of(name, dynamic), dtype);
  }
  if (!trt.setup(std::move(profile_dims), std::move(network_io))) {
    throw std::runtime_error("Failed to set up the QCNet " + graph + " TensorRT engine");
  }
}

std::optional<std::string> check_axis(const char * axis, const int32_t value, const AxisProfile & p)
{
  if (value < p.min || value > p.max) {
    return std::string("QCNet input ") + axis + " = " + std::to_string(value) +
           " is outside the engine profile [" + std::to_string(p.min) + ", " +
           std::to_string(p.max) + "]";
  }
  return std::nullopt;
}
}  // namespace

template <typename T>
void QCNetTRT::DeviceBuffer<T>::allocate(const size_t n)
{
  capacity = n;
  ptr = cuda_utils::make_unique<T[]>(n);
}

template <typename T>
void QCNetTRT::DeviceBuffer<T>::upload(const std::vector<T> & host, cudaStream_t stream) const
{
  if (host.size() > capacity) {
    throw std::runtime_error("QCNet device buffer too small");
  }
  if (!host.empty()) {
    CHECK_CUDA_ERROR(cudaMemcpyAsync(
      ptr.get(), host.data(), sizeof(T) * host.size(), cudaMemcpyHostToDevice, stream));
  }
}

QCNetTRT::QCNetTRT(const TrtConfig & config, const ModelSpec & spec, const TrtProfile & profile)
: spec_(spec), profile_(profile)
{
  for (const auto & [axis, p] :
       {std::make_pair("agents", profile.agents), std::make_pair("targets", profile.targets),
        std::make_pair("polygons", profile.polygons), std::make_pair("points", profile.points)}) {
    if (p.min < 1 || p.opt < p.min || p.max < p.opt) {
      throw std::invalid_argument(
        std::string("QCNet profile for ") + axis + " must satisfy 1 <= min <= opt <= max, got [" +
        std::to_string(p.min) + ", " + std::to_string(p.opt) + ", " + std::to_string(p.max) + "]");
    }
  }
  map_trt_ = std::make_unique<TrtCommon>(config.map);
  step_trt_ = std::make_unique<TrtCommon>(config.step);
  decoder_trt_ = std::make_unique<TrtCommon>(config.decoder);

  // Static sizes fixed at export: slots and cache shapes from the step graph, D from the map graph.
  const auto step_shapes = model_shapes(*step_trt_);
  feat_cache_dims_ = find_shape(step_shapes, "feat_cache", "step");
  out_cache_dims_ = find_shape(step_shapes, "out_cache", "step");
  if (feat_cache_dims_.nbDims != 4 || out_cache_dims_.nbDims != 3 || feat_cache_dims_.d[0] < 1) {
    throw std::runtime_error(
      "QCNet step graph caches have unexpected shapes " + to_string(feat_cache_dims_) + " and " +
      to_string(out_cache_dims_));
  }
  num_slots_ = static_cast<int32_t>(feat_cache_dims_.d[0]);
  hidden_dim_ = static_cast<int32_t>(feat_cache_dims_.d[3]);

  const int64_t H = spec_.num_historical_steps;
  const int64_t K = spec_.num_modes;
  const int64_t F = spec_.num_future_steps;
  const int64_t D = hidden_dim_;
  const auto feat = feat_cache_dims_;
  const auto out = out_cache_dims_;
  const auto dims_of = [=](const std::string & name, const Sizes & s) -> Dims {
    if (name == "agent_position" || name == "agent_velocity") return Dims{3, {s.N, H, 2}};
    if (name == "agent_heading" || name == "agent_valid") return Dims{2, {s.N, H}};
    if (name == "agent_type" || name == "agent_slot") return Dims{1, {s.N}};
    if (name == "target_index") return Dims{1, {s.T}};
    if (name == "polygon_position") return Dims{2, {s.M, 2}};
    if (
      name == "polygon_orientation" || name == "polygon_type" ||
      name == "polygon_is_intersection") {
      return Dims{1, {s.M}};
    }
    if (name == "polygon_edge_type") return Dims{2, {s.M, s.M}};
    if (name == "point_position") return Dims{3, {s.M, s.P, 2}};
    if (
      name == "point_orientation" || name == "point_magnitude" || name == "point_type" ||
      name == "point_side" || name == "point_valid") {
      return Dims{2, {s.M, s.P}};
    }
    if (name == "x_pl") return Dims{2, {s.M, D}};
    if (name == "feat_cache" || name == "feat_cache_next") return feat;
    if (name == "out_cache" || name == "out_cache_next") return out;
    if (name == "trajectories") return Dims{4, {s.T, K, F, 2}};
    if (name == "scores") return Dims{2, {s.T, K}};
    throw std::invalid_argument("Unknown QCNet streaming tensor: " + name);
  };
  const Sizes min{
    profile.agents.min, profile.targets.min, profile.polygons.min, profile.points.min};
  const Sizes opt{
    profile.agents.opt, profile.targets.opt, profile.polygons.opt, profile.points.opt};
  const Sizes max{
    profile.agents.max, profile.targets.max, profile.polygons.max, profile.points.max};
  // The map graph's D must match the caches'.
  const auto x_pl_dims = find_shape(model_shapes(*map_trt_), "x_pl", "map");
  if (x_pl_dims.nbDims != 2 || x_pl_dims.d[1] != D) {
    throw std::runtime_error(
      "QCNet map graph outputs x_pl " + to_string(x_pl_dims) + ", but the step graph caches have " +
      std::to_string(D) + " channels");
  }
  setup_graph(*map_trt_, "map", kMapInputs, kMapOutputs, dims_of, min, opt, max);
  setup_graph(*step_trt_, "step", kStepInputs, kStepOutputs, dims_of, min, opt, max);
  setup_graph(*decoder_trt_, "decoder", kDecoderInputs, kDecoderOutputs, dims_of, min, opt, max);

  stream_ = cuda_utils::makeCudaStream();
  if (!stream_) {
    throw std::runtime_error("Failed to create a CUDA stream");
  }

  const auto N = static_cast<size_t>(max.N);
  const auto T = static_cast<size_t>(max.T);
  const auto M = static_cast<size_t>(max.M);
  const auto P = static_cast<size_t>(max.P);
  const auto Hs = static_cast<size_t>(H);
  polygon_position_d_.allocate(M * 2);
  polygon_orientation_d_.allocate(M);
  polygon_type_d_.allocate(M);
  polygon_is_intersection_d_.allocate(M);
  polygon_edge_type_d_.allocate(M * M);
  point_position_d_.allocate(M * P * 2);
  point_orientation_d_.allocate(M * P);
  point_magnitude_d_.allocate(M * P);
  point_type_d_.allocate(M * P);
  point_side_d_.allocate(M * P);
  point_valid_d_.allocate(M * P);
  x_pl_d_.allocate(M * static_cast<size_t>(D));
  agent_position_d_.allocate(N * Hs * 2);
  agent_heading_d_.allocate(N * Hs);
  agent_velocity_d_.allocate(N * Hs * 2);
  agent_valid_d_.allocate(N * Hs);
  agent_type_d_.allocate(N);
  agent_slot_d_.allocate(N);
  target_index_d_.allocate(T);
  for (size_t i = 0; i < 2; ++i) {
    feat_cache_d_[i].allocate(volume(feat_cache_dims_));
    out_cache_d_[i].allocate(volume(out_cache_dims_));
  }
  trajectories_d_.allocate(T * static_cast<size_t>(K * F * 2));
  scores_d_.allocate(T * static_cast<size_t>(K));
  reset();

  // Fixed addresses; the caches are bound per step (ping-pong).
  bool ok = true;
  const auto bind = [&](TrtCommon & trt, const char * name, void * ptr) {
    ok &= trt.setTensorAddress(name, ptr);
  };
  bind(*map_trt_, "polygon_position", polygon_position_d_.ptr.get());
  bind(*map_trt_, "polygon_orientation", polygon_orientation_d_.ptr.get());
  bind(*map_trt_, "polygon_type", polygon_type_d_.ptr.get());
  bind(*map_trt_, "polygon_is_intersection", polygon_is_intersection_d_.ptr.get());
  bind(*map_trt_, "polygon_edge_type", polygon_edge_type_d_.ptr.get());
  bind(*map_trt_, "point_position", point_position_d_.ptr.get());
  bind(*map_trt_, "point_orientation", point_orientation_d_.ptr.get());
  bind(*map_trt_, "point_magnitude", point_magnitude_d_.ptr.get());
  bind(*map_trt_, "point_type", point_type_d_.ptr.get());
  bind(*map_trt_, "point_side", point_side_d_.ptr.get());
  bind(*map_trt_, "point_valid", point_valid_d_.ptr.get());
  bind(*map_trt_, "x_pl", x_pl_d_.ptr.get());
  for (auto * trt : {step_trt_.get(), decoder_trt_.get()}) {
    bind(*trt, "agent_position", agent_position_d_.ptr.get());
    bind(*trt, "agent_heading", agent_heading_d_.ptr.get());
    bind(*trt, "agent_valid", agent_valid_d_.ptr.get());
    bind(*trt, "agent_slot", agent_slot_d_.ptr.get());
    bind(*trt, "x_pl", x_pl_d_.ptr.get());
    bind(*trt, "polygon_position", polygon_position_d_.ptr.get());
    bind(*trt, "polygon_orientation", polygon_orientation_d_.ptr.get());
  }
  bind(*step_trt_, "agent_velocity", agent_velocity_d_.ptr.get());
  bind(*step_trt_, "agent_type", agent_type_d_.ptr.get());
  bind(*decoder_trt_, "target_index", target_index_d_.ptr.get());
  bind(*decoder_trt_, "trajectories", trajectories_d_.ptr.get());
  bind(*decoder_trt_, "scores", scores_d_.ptr.get());
  if (!ok) {
    throw std::runtime_error("Failed to bind the QCNet streaming tensor addresses");
  }
}

void QCNetTRT::reset()
{
  // Stale rows are never read (the valid masks exclude them); zeros keep the state reproducible.
  for (size_t i = 0; i < 2; ++i) {
    CHECK_CUDA_ERROR(cudaMemsetAsync(
      feat_cache_d_[i].ptr.get(), 0, sizeof(float) * feat_cache_d_[i].capacity, *stream_));
    CHECK_CUDA_ERROR(cudaMemsetAsync(
      out_cache_d_[i].ptr.get(), 0, sizeof(float) * out_cache_d_[i].capacity, *stream_));
  }
  CHECK_CUDA_ERROR(cudaStreamSynchronize(*stream_));
  current_ = 0;
}

tl::expected<void, std::string> QCNetTRT::encode_map(const QCNetInput & in)
{
  for (const auto & error :
       {check_axis("num_polygons", in.num_polygons, profile_.polygons),
        check_axis("num_points", in.num_points, profile_.points)}) {
    if (error) {
      return tl::make_unexpected(*error);
    }
  }
  cudaStream_t stream = *stream_;
  try {
    polygon_position_d_.upload(in.polygon_position, stream);
    polygon_orientation_d_.upload(in.polygon_orientation, stream);
    polygon_type_d_.upload(in.polygon_type, stream);
    polygon_is_intersection_d_.upload(in.polygon_is_intersection, stream);
    polygon_edge_type_d_.upload(in.polygon_edge_type, stream);
    point_position_d_.upload(in.point_position, stream);
    point_orientation_d_.upload(in.point_orientation, stream);
    point_magnitude_d_.upload(in.point_magnitude, stream);
    point_type_d_.upload(in.point_type, stream);
    point_side_d_.upload(in.point_side, stream);
    point_valid_d_.upload(in.point_valid, stream);
  } catch (const std::runtime_error & e) {
    return tl::make_unexpected(std::string("Failed to upload the QCNet map inputs: ") + e.what());
  }
  const int64_t M = in.num_polygons;
  const int64_t P = in.num_points;
  bool ok = true;
  ok &= map_trt_->setInputShape("polygon_position", Dims{2, {M, 2}});
  for (const char * name : {"polygon_orientation", "polygon_type", "polygon_is_intersection"}) {
    ok &= map_trt_->setInputShape(name, Dims{1, {M}});
  }
  ok &= map_trt_->setInputShape("polygon_edge_type", Dims{2, {M, M}});
  ok &= map_trt_->setInputShape("point_position", Dims{3, {M, P, 2}});
  for (const char * name :
       {"point_orientation", "point_magnitude", "point_type", "point_side", "point_valid"}) {
    ok &= map_trt_->setInputShape(name, Dims{2, {M, P}});
  }
  if (!ok) {
    return tl::make_unexpected(std::string("Failed to set the QCNet map input shapes"));
  }
  if (!map_trt_->enqueueV3(stream)) {
    return tl::make_unexpected(std::string("Failed to enqueue the QCNet map graph"));
  }
  try {
    CHECK_CUDA_ERROR(cudaStreamSynchronize(stream));
  } catch (const std::runtime_error & e) {
    return tl::make_unexpected(std::string("QCNet map graph failed: ") + e.what());
  }
  num_polygons_ = in.num_polygons;
  return {};
}

std::optional<std::string> QCNetTRT::upload_agents(
  const QCNetInput & in, const std::vector<int32_t> & slots, const bool with_velocity)
{
  if (num_polygons_ == 0) {
    return std::string("QCNet map is not encoded yet");
  }
  if (const auto error = check_axis("num_agents", in.num_agents, profile_.agents)) {
    return error;
  }
  if (slots.size() != static_cast<size_t>(in.num_agents)) {
    return std::string("QCNet agent slots do not match the agents");
  }
  for (const auto slot : slots) {
    if (slot < 0 || slot >= num_slots_) {
      return "QCNet agent slot " + std::to_string(slot) + " is outside [0, " +
             std::to_string(num_slots_) + ")";
    }
  }
  cudaStream_t stream = *stream_;
  try {
    agent_position_d_.upload(in.agent_position, stream);
    agent_heading_d_.upload(in.agent_heading, stream);
    agent_valid_d_.upload(in.agent_valid, stream);
    agent_slot_d_.upload(slots, stream);
    if (with_velocity) {
      agent_velocity_d_.upload(in.agent_velocity, stream);
      agent_type_d_.upload(in.agent_type, stream);
    } else {
      target_index_d_.upload(in.target_index, stream);
    }
  } catch (const std::runtime_error & e) {
    return std::string("Failed to upload the QCNet agent inputs: ") + e.what();
  }
  return std::nullopt;
}

tl::expected<void, std::string> QCNetTRT::step(
  const QCNetInput & in, const std::vector<int32_t> & slots)
{
  if (const auto error = upload_agents(in, slots, true)) {
    return tl::make_unexpected(*error);
  }
  const int64_t N = in.num_agents;
  const int64_t H = spec_.num_historical_steps;
  const int64_t M = num_polygons_;
  bool ok = true;
  ok &= step_trt_->setInputShape("agent_position", Dims{3, {N, H, 2}});
  ok &= step_trt_->setInputShape("agent_velocity", Dims{3, {N, H, 2}});
  ok &= step_trt_->setInputShape("agent_heading", Dims{2, {N, H}});
  ok &= step_trt_->setInputShape("agent_valid", Dims{2, {N, H}});
  ok &= step_trt_->setInputShape("agent_type", Dims{1, {N}});
  ok &= step_trt_->setInputShape("agent_slot", Dims{1, {N}});
  ok &= step_trt_->setInputShape("x_pl", Dims{2, {M, hidden_dim_}});
  ok &= step_trt_->setInputShape("polygon_position", Dims{2, {M, 2}});
  ok &= step_trt_->setInputShape("polygon_orientation", Dims{1, {M}});
  ok &= step_trt_->setInputShape("feat_cache", feat_cache_dims_);
  ok &= step_trt_->setInputShape("out_cache", out_cache_dims_);
  const auto next = 1 - current_;
  ok &= step_trt_->setTensorAddress("feat_cache", feat_cache_d_[current_].ptr.get());
  ok &= step_trt_->setTensorAddress("out_cache", out_cache_d_[current_].ptr.get());
  ok &= step_trt_->setTensorAddress("feat_cache_next", feat_cache_d_[next].ptr.get());
  ok &= step_trt_->setTensorAddress("out_cache_next", out_cache_d_[next].ptr.get());
  if (!ok) {
    return tl::make_unexpected(std::string("Failed to set the QCNet step inputs"));
  }
  if (!step_trt_->enqueueV3(*stream_)) {
    return tl::make_unexpected(std::string("Failed to enqueue the QCNet step graph"));
  }
  try {
    CHECK_CUDA_ERROR(cudaStreamSynchronize(*stream_));
  } catch (const std::runtime_error & e) {
    return tl::make_unexpected(std::string("QCNet step graph failed: ") + e.what());
  }
  current_ = next;
  return {};
}

tl::expected<QCNetOutput, std::string> QCNetTRT::decode(
  const QCNetInput & in, const std::vector<int32_t> & slots)
{
  if (const auto error = check_axis("num_targets", in.num_targets, profile_.targets)) {
    return tl::make_unexpected(*error);
  }
  if (const auto error = upload_agents(in, slots, false)) {
    return tl::make_unexpected(*error);
  }
  const int64_t N = in.num_agents;
  const int64_t T = in.num_targets;
  const int64_t H = spec_.num_historical_steps;
  const int64_t M = num_polygons_;
  bool ok = true;
  ok &= decoder_trt_->setInputShape("agent_position", Dims{3, {N, H, 2}});
  ok &= decoder_trt_->setInputShape("agent_heading", Dims{2, {N, H}});
  ok &= decoder_trt_->setInputShape("agent_valid", Dims{2, {N, H}});
  ok &= decoder_trt_->setInputShape("agent_slot", Dims{1, {N}});
  ok &= decoder_trt_->setInputShape("target_index", Dims{1, {T}});
  ok &= decoder_trt_->setInputShape("x_pl", Dims{2, {M, hidden_dim_}});
  ok &= decoder_trt_->setInputShape("polygon_position", Dims{2, {M, 2}});
  ok &= decoder_trt_->setInputShape("polygon_orientation", Dims{1, {M}});
  ok &= decoder_trt_->setInputShape("out_cache", out_cache_dims_);
  ok &= decoder_trt_->setTensorAddress("out_cache", out_cache_d_[current_].ptr.get());
  if (!ok) {
    return tl::make_unexpected(std::string("Failed to set the QCNet decoder inputs"));
  }
  if (!decoder_trt_->enqueueV3(*stream_)) {
    return tl::make_unexpected(std::string("Failed to enqueue the QCNet decoder graph"));
  }

  QCNetOutput out;
  out.num_targets = in.num_targets;
  const auto Ts = static_cast<size_t>(T);
  const auto K = static_cast<size_t>(spec_.num_modes);
  const auto F = static_cast<size_t>(spec_.num_future_steps);
  out.trajectories.resize(Ts * K * F * 2);
  out.scores.resize(Ts * K);
  try {
    CHECK_CUDA_ERROR(cudaMemcpyAsync(
      out.trajectories.data(), trajectories_d_.ptr.get(), sizeof(float) * out.trajectories.size(),
      cudaMemcpyDeviceToHost, *stream_));
    CHECK_CUDA_ERROR(cudaMemcpyAsync(
      out.scores.data(), scores_d_.ptr.get(), sizeof(float) * out.scores.size(),
      cudaMemcpyDeviceToHost, *stream_));
    CHECK_CUDA_ERROR(cudaStreamSynchronize(*stream_));
  } catch (const std::runtime_error & e) {
    return tl::make_unexpected(std::string("Failed to read the QCNet outputs: ") + e.what());
  }
  return out;
}
}  // namespace autoware::qcnet::stream
