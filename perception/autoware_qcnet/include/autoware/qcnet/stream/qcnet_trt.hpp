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

#ifndef AUTOWARE__QCNET__STREAM__QCNET_TRT_HPP_
#define AUTOWARE__QCNET__STREAM__QCNET_TRT_HPP_

#include "autoware/qcnet/stream/runtime.hpp"
#include "autoware/qcnet/trt_profile.hpp"
#include "autoware/qcnet/types.hpp"

#include <autoware/cuda_utils/cuda_unique_ptr.hpp>
#include <autoware/cuda_utils/stream_unique_ptr.hpp>
#include <autoware/tensorrt_common/tensorrt_common.hpp>
#include <autoware/tensorrt_common/utils.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace autoware::qcnet::stream
{
/// ONNX / engine configuration of the three streaming graphs.
struct TrtConfig
{
  tensorrt_common::TrtCommonConfig map;
  tensorrt_common::TrtCommonConfig step;
  tensorrt_common::TrtCommonConfig decoder;
};

/**
 * TensorRT execution of the streaming graphs exported by `export_stream_onnx.py` of the training
 * sandbox. The map encoding (`x_pl`, with the polygons it was computed from) and both agent caches
 * stay on the device; the step graph alternates between two cache buffers.
 *
 * Every engine has one optimization profile from `TrtProfile` (map: polygons and points; step:
 * agents and polygons; decoder: agents, targets and polygons). The number of slots and the cache
 * shapes are read from the step graph; `ModelSpec` is checked against the graphs.
 */
class QCNetTRT : public Runtime
{
public:
  QCNetTRT(const TrtConfig & config, const ModelSpec & spec, const TrtProfile & profile);
  ~QCNetTRT() override = default;

  int32_t num_slots() const override { return num_slots_; }
  tl::expected<void, std::string> encode_map(const QCNetInput & input) override;
  tl::expected<void, std::string> step(
    const QCNetInput & input, const std::vector<int32_t> & slots) override;
  tl::expected<QCNetOutput, std::string> decode(
    const QCNetInput & input, const std::vector<int32_t> & slots) override;
  void reset() override;

private:
  template <typename T>
  struct DeviceBuffer
  {
    cuda_utils::CudaUniquePtr<T[]> ptr;
    size_t capacity{0};
    void allocate(size_t n);
    void upload(const std::vector<T> & host, cudaStream_t stream) const;
  };

  std::optional<std::string> upload_agents(
    const QCNetInput & input, const std::vector<int32_t> & slots, bool with_velocity);

  ModelSpec spec_;
  TrtProfile profile_;
  std::unique_ptr<tensorrt_common::TrtCommon> map_trt_, step_trt_, decoder_trt_;
  cuda_utils::StreamUniquePtr stream_;

  int32_t num_slots_{0};
  int32_t hidden_dim_{0};
  nvinfer1::Dims feat_cache_dims_{}, out_cache_dims_{};
  int32_t num_polygons_{0};  // M of the current map encoding, 0 before the first

  // Map inputs; polygon_position / polygon_orientation are also step and decoder inputs.
  DeviceBuffer<float> polygon_position_d_, polygon_orientation_d_;
  DeviceBuffer<int32_t> polygon_type_d_, polygon_is_intersection_d_, polygon_edge_type_d_;
  DeviceBuffer<float> point_position_d_, point_orientation_d_, point_magnitude_d_;
  DeviceBuffer<int32_t> point_type_d_, point_side_d_;
  DeviceBuffer<uint8_t> point_valid_d_;
  DeviceBuffer<float> x_pl_d_;
  // Agent inputs shared by the step and decoder graphs.
  DeviceBuffer<float> agent_position_d_, agent_heading_d_, agent_velocity_d_;
  DeviceBuffer<uint8_t> agent_valid_d_;
  DeviceBuffer<int32_t> agent_type_d_, agent_slot_d_, target_index_d_;
  // Caches: [current, next] alternate after every step.
  std::array<DeviceBuffer<float>, 2> feat_cache_d_, out_cache_d_;
  size_t current_{0};
  DeviceBuffer<float> trajectories_d_, scores_d_;
};
}  // namespace autoware::qcnet::stream

#endif  // AUTOWARE__QCNET__STREAM__QCNET_TRT_HPP_
