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

#ifndef AUTOWARE__QCNET__SNAPSHOT__QCNET_TRT_HPP_
#define AUTOWARE__QCNET__SNAPSHOT__QCNET_TRT_HPP_

#include "autoware/qcnet/snapshot/runtime.hpp"
#include "autoware/qcnet/trt_profile.hpp"
#include "autoware/qcnet/types.hpp"

#include <autoware/cuda_utils/cuda_unique_ptr.hpp>
#include <autoware/cuda_utils/stream_unique_ptr.hpp>
#include <autoware/tensorrt_common/tensorrt_common.hpp>
#include <autoware/tensorrt_common/utils.hpp>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace autoware::qcnet::snapshot
{
/**
 * TensorRT execution of the exported QCNet graph with dynamic shapes.
 *
 * The engine is built (or loaded from `engine_path`) with one optimization profile from
 * `TrtProfile`; device buffers are allocated once for the profile maximum. `ModelSpec` is checked
 * against the model's static dimensions.
 */
class QCNetTRT : public Runtime
{
public:
  QCNetTRT(
    const tensorrt_common::TrtCommonConfig & config, const ModelSpec & spec,
    const TrtProfile & profile);
  ~QCNetTRT() override = default;

  tl::expected<QCNetOutput, std::string> infer(const QCNetInput & input) override;

  const TrtProfile & profile() const { return profile_; }

private:
  template <typename T>
  struct DeviceBuffer
  {
    cuda_utils::CudaUniquePtr<T[]> ptr;
    size_t capacity{0};
    void allocate(size_t n);
    void upload(const std::vector<T> & host, cudaStream_t stream) const;
  };

  void check_model() const;
  std::optional<std::string> check_input(const QCNetInput & input) const;

  ModelSpec spec_;
  TrtProfile profile_;
  std::unique_ptr<tensorrt_common::TrtCommon> trt_;
  cuda_utils::StreamUniquePtr stream_;

  DeviceBuffer<float> agent_position_d_, agent_heading_d_, agent_velocity_d_;
  DeviceBuffer<uint8_t> agent_valid_d_;
  DeviceBuffer<int32_t> agent_type_d_, target_index_d_;
  DeviceBuffer<float> polygon_position_d_, polygon_orientation_d_;
  DeviceBuffer<int32_t> polygon_type_d_, polygon_is_intersection_d_, polygon_edge_type_d_;
  DeviceBuffer<float> point_position_d_, point_orientation_d_, point_magnitude_d_;
  DeviceBuffer<int32_t> point_type_d_, point_side_d_;
  DeviceBuffer<uint8_t> point_valid_d_;
  DeviceBuffer<float> trajectories_d_, scores_d_;
};
}  // namespace autoware::qcnet::snapshot

#endif  // AUTOWARE__QCNET__SNAPSHOT__QCNET_TRT_HPP_
