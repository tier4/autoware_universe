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

#include "autoware/qcnet/snapshot/qcnet_trt.hpp"

#include <autoware/cuda_utils/cuda_check_error.hpp>

#include <NvInferRuntime.h>

#include <initializer_list>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace autoware::qcnet::snapshot
{
namespace
{
using nvinfer1::Dims;
using tensorrt_common::NetworkIO;
using tensorrt_common::ProfileDims;

struct Sizes
{
  int64_t N, T, M, P;
};

/// Shape of every IO tensor for the given sizes (-1 on dynamic axes when building NetworkIO).
Dims dims_of(const std::string & name, const Sizes & s, const ModelSpec & spec)
{
  const int64_t H = spec.num_historical_steps;
  const int64_t K = spec.num_modes;
  const int64_t F = spec.num_future_steps;
  if (name == "agent_position" || name == "agent_velocity") return Dims{3, {s.N, H, 2}};
  if (name == "agent_heading" || name == "agent_valid") return Dims{2, {s.N, H}};
  if (name == "agent_type") return Dims{1, {s.N}};
  if (name == "target_index") return Dims{1, {s.T}};
  if (name == "polygon_position") return Dims{2, {s.M, 2}};
  if (
    name == "polygon_orientation" || name == "polygon_type" || name == "polygon_is_intersection") {
    return Dims{1, {s.M}};
  }
  if (name == "polygon_edge_type") return Dims{2, {s.M, s.M}};
  if (name == "point_position") return Dims{3, {s.M, s.P, 2}};
  if (
    name == "point_orientation" || name == "point_magnitude" || name == "point_type" ||
    name == "point_side" || name == "point_valid") {
    return Dims{2, {s.M, s.P}};
  }
  if (name == "trajectories") return Dims{4, {s.T, K, F, 2}};
  if (name == "scores") return Dims{2, {s.T, K}};
  throw std::invalid_argument("Unknown QCNet tensor: " + name);
}

const std::vector<std::pair<std::string, nvinfer1::DataType>> kInputs = {
  {"agent_position", nvinfer1::DataType::kFLOAT},
  {"agent_heading", nvinfer1::DataType::kFLOAT},
  {"agent_velocity", nvinfer1::DataType::kFLOAT},
  {"agent_valid", nvinfer1::DataType::kBOOL},
  {"agent_type", nvinfer1::DataType::kINT32},
  {"target_index", nvinfer1::DataType::kINT32},
  {"polygon_position", nvinfer1::DataType::kFLOAT},
  {"polygon_orientation", nvinfer1::DataType::kFLOAT},
  {"polygon_type", nvinfer1::DataType::kINT32},
  {"polygon_is_intersection", nvinfer1::DataType::kINT32},
  {"polygon_edge_type", nvinfer1::DataType::kINT32},
  {"point_position", nvinfer1::DataType::kFLOAT},
  {"point_orientation", nvinfer1::DataType::kFLOAT},
  {"point_magnitude", nvinfer1::DataType::kFLOAT},
  {"point_type", nvinfer1::DataType::kINT32},
  {"point_side", nvinfer1::DataType::kINT32},
  {"point_valid", nvinfer1::DataType::kBOOL},
};
const std::vector<std::pair<std::string, nvinfer1::DataType>> kOutputs = {
  {"trajectories", nvinfer1::DataType::kFLOAT},
  {"scores", nvinfer1::DataType::kFLOAT},
};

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

QCNetTRT::QCNetTRT(
  const tensorrt_common::TrtCommonConfig & config, const ModelSpec & spec,
  const TrtProfile & profile)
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
  trt_ = std::make_unique<tensorrt_common::TrtCommon>(config);
  check_model();

  const Sizes min{
    profile.agents.min, profile.targets.min, profile.polygons.min, profile.points.min};
  const Sizes opt{
    profile.agents.opt, profile.targets.opt, profile.polygons.opt, profile.points.opt};
  const Sizes max{
    profile.agents.max, profile.targets.max, profile.polygons.max, profile.points.max};
  const Sizes dynamic{-1, -1, -1, -1};
  auto profile_dims = std::make_unique<std::vector<ProfileDims>>();
  auto network_io = std::make_unique<std::vector<NetworkIO>>();
  for (const auto & [name, dtype] : kInputs) {
    profile_dims->emplace_back(
      name, dims_of(name, min, spec_), dims_of(name, opt, spec_), dims_of(name, max, spec_));
    network_io->emplace_back(name, dims_of(name, dynamic, spec_), dtype);
  }
  for (const auto & [name, dtype] : kOutputs) {
    network_io->emplace_back(name, dims_of(name, dynamic, spec_), dtype);
  }
  if (!trt_->setup(std::move(profile_dims), std::move(network_io))) {
    throw std::runtime_error("Failed to set up the QCNet TensorRT engine");
  }

  stream_ = cuda_utils::makeCudaStream();
  if (!stream_) {
    throw std::runtime_error("Failed to create a CUDA stream");
  }

  // Device buffers for the profile maximum; their addresses never change.
  const auto N = static_cast<size_t>(max.N);
  const auto T = static_cast<size_t>(max.T);
  const auto M = static_cast<size_t>(max.M);
  const auto P = static_cast<size_t>(max.P);
  const auto H = static_cast<size_t>(spec_.num_historical_steps);
  const auto K = static_cast<size_t>(spec_.num_modes);
  const auto F = static_cast<size_t>(spec_.num_future_steps);
  agent_position_d_.allocate(N * H * 2);
  agent_heading_d_.allocate(N * H);
  agent_velocity_d_.allocate(N * H * 2);
  agent_valid_d_.allocate(N * H);
  agent_type_d_.allocate(N);
  target_index_d_.allocate(T);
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
  trajectories_d_.allocate(T * K * F * 2);
  scores_d_.allocate(T * K);

  bool ok = true;
  ok &= trt_->setTensorAddress("agent_position", agent_position_d_.ptr.get());
  ok &= trt_->setTensorAddress("agent_heading", agent_heading_d_.ptr.get());
  ok &= trt_->setTensorAddress("agent_velocity", agent_velocity_d_.ptr.get());
  ok &= trt_->setTensorAddress("agent_valid", agent_valid_d_.ptr.get());
  ok &= trt_->setTensorAddress("agent_type", agent_type_d_.ptr.get());
  ok &= trt_->setTensorAddress("target_index", target_index_d_.ptr.get());
  ok &= trt_->setTensorAddress("polygon_position", polygon_position_d_.ptr.get());
  ok &= trt_->setTensorAddress("polygon_orientation", polygon_orientation_d_.ptr.get());
  ok &= trt_->setTensorAddress("polygon_type", polygon_type_d_.ptr.get());
  ok &= trt_->setTensorAddress("polygon_is_intersection", polygon_is_intersection_d_.ptr.get());
  ok &= trt_->setTensorAddress("polygon_edge_type", polygon_edge_type_d_.ptr.get());
  ok &= trt_->setTensorAddress("point_position", point_position_d_.ptr.get());
  ok &= trt_->setTensorAddress("point_orientation", point_orientation_d_.ptr.get());
  ok &= trt_->setTensorAddress("point_magnitude", point_magnitude_d_.ptr.get());
  ok &= trt_->setTensorAddress("point_type", point_type_d_.ptr.get());
  ok &= trt_->setTensorAddress("point_side", point_side_d_.ptr.get());
  ok &= trt_->setTensorAddress("point_valid", point_valid_d_.ptr.get());
  ok &= trt_->setTensorAddress("trajectories", trajectories_d_.ptr.get());
  ok &= trt_->setTensorAddress("scores", scores_d_.ptr.get());
  if (!ok) {
    throw std::runtime_error("Failed to bind the QCNet tensor addresses");
  }
}

void QCNetTRT::check_model() const
{
  // Before setup() only the index-based getters read the parsed network. Every IO tensor of the
  // model must be one of ours, and its static dimensions must match the configured ModelSpec.
  const Sizes dynamic{-1, -1, -1, -1};
  const auto num_tensors = static_cast<int32_t>(kInputs.size() + kOutputs.size());
  for (int32_t i = 0; i < num_tensors; ++i) {
    const char * name = trt_->getIOTensorName(i);
    if (name == nullptr) {
      throw std::runtime_error(
        "QCNet model declares fewer than " + std::to_string(num_tensors) + " IO tensors");
    }
    const auto actual = trt_->getTensorShape(i);
    const auto expected = dims_of(name, dynamic, spec_);  // throws on an unknown tensor name
    bool same = actual.nbDims == expected.nbDims;
    for (int32_t d = 0; same && d < expected.nbDims; ++d) {
      same = expected.d[d] < 0 || actual.d[d] == expected.d[d];
    }
    if (!same) {
      throw std::runtime_error(
        std::string("QCNet model tensor '") + name + "' has shape " + to_string(actual) +
        ", but model_params expect " + to_string(expected) +
        " (check num_historical_steps / num_future_steps / num_modes)");
    }
  }
}

std::optional<std::string> QCNetTRT::check_input(const QCNetInput & in) const
{
  const auto check = [](const char * axis, const int32_t value, const AxisProfile & p) {
    return value < p.min || value > p.max
             ? std::make_optional(
                 std::string("QCNet input ") + axis + " = " + std::to_string(value) +
                 " is outside the engine profile [" + std::to_string(p.min) + ", " +
                 std::to_string(p.max) + "]")
             : std::nullopt;
  };
  for (const auto & error :
       {check("num_agents", in.num_agents, profile_.agents),
        check("num_targets", in.num_targets, profile_.targets),
        check("num_polygons", in.num_polygons, profile_.polygons),
        check("num_points", in.num_points, profile_.points)}) {
    if (error) {
      return error;
    }
  }
  return std::nullopt;
}

tl::expected<QCNetOutput, std::string> QCNetTRT::infer(const QCNetInput & in)
{
  if (const auto error = check_input(in)) {
    return tl::make_unexpected(*error);
  }
  cudaStream_t stream = *stream_;

  try {
    agent_position_d_.upload(in.agent_position, stream);
    agent_heading_d_.upload(in.agent_heading, stream);
    agent_velocity_d_.upload(in.agent_velocity, stream);
    agent_valid_d_.upload(in.agent_valid, stream);
    agent_type_d_.upload(in.agent_type, stream);
    target_index_d_.upload(in.target_index, stream);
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
    return tl::make_unexpected(std::string("Failed to upload the QCNet inputs: ") + e.what());
  }

  // Every dynamic input needs its shape set before each execution.
  const Sizes sizes{in.num_agents, in.num_targets, in.num_polygons, in.num_points};
  bool ok = true;
  for (const auto & [name, _] : kInputs) {
    ok &= trt_->setInputShape(name.c_str(), dims_of(name, sizes, spec_));
  }
  if (!ok) {
    return tl::make_unexpected(std::string("Failed to set the QCNet input shapes"));
  }
  if (!trt_->enqueueV3(stream)) {
    return tl::make_unexpected(std::string("Failed to enqueue QCNet inference"));
  }

  // The output shapes follow from T (TrtCommon exposes only the engine-level, dynamic shapes).
  QCNetOutput out;
  out.num_targets = in.num_targets;
  const auto T = static_cast<size_t>(in.num_targets);
  const auto K = static_cast<size_t>(spec_.num_modes);
  const auto F = static_cast<size_t>(spec_.num_future_steps);
  out.trajectories.resize(T * K * F * 2);
  out.scores.resize(T * K);
  try {
    CHECK_CUDA_ERROR(cudaMemcpyAsync(
      out.trajectories.data(), trajectories_d_.ptr.get(), sizeof(float) * out.trajectories.size(),
      cudaMemcpyDeviceToHost, stream));
    CHECK_CUDA_ERROR(cudaMemcpyAsync(
      out.scores.data(), scores_d_.ptr.get(), sizeof(float) * out.scores.size(),
      cudaMemcpyDeviceToHost, stream));
    CHECK_CUDA_ERROR(cudaStreamSynchronize(stream));
  } catch (const std::runtime_error & e) {
    return tl::make_unexpected(std::string("Failed to read the QCNet outputs: ") + e.what());
  }
  return out;
}
}  // namespace autoware::qcnet::snapshot
