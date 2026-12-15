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

#include "autoware/sparsedrive/detection3d/temporal_instance_memory.hpp"

#include <autoware/cuda_utils/cuda_check_error.hpp>
#include <autoware/cuda_utils/cuda_utils.hpp>

#include <algorithm>
#include <cstddef>
#include <memory>

namespace autoware::sparsedrive::detection3d
{

TemporalInstanceMemory::TemporalInstanceMemory(
  const std::size_t num_instances, const std::size_t embed_dims, const std::size_t anchor_dim,
  cudaStream_t stream)
: num_instances_(num_instances), embed_dims_(embed_dims), anchor_dim_(anchor_dim), stream_(stream)
{
  using autoware::cuda_utils::make_unique;
  const auto feature_size = num_instances_ * embed_dims_;
  const auto anchor_size = num_instances_ * anchor_dim_;
  instance_feature_in_d_ = make_unique<float[]>(feature_size);
  anchor_in_d_ = make_unique<float[]>(anchor_size);
  confidence_in_d_ = make_unique<float[]>(num_instances_);
  instance_feature_out_d_ = make_unique<float[]>(feature_size);
  anchor_out_d_ = make_unique<float[]>(anchor_size);
  confidence_out_d_ = make_unique<float[]>(num_instances_);
  autoware::cuda_utils::clear_async(instance_feature_in_d_.get(), feature_size, stream_);
  autoware::cuda_utils::clear_async(anchor_in_d_.get(), anchor_size, stream_);
  autoware::cuda_utils::clear_async(confidence_in_d_.get(), num_instances_, stream_);
}

void TemporalInstanceMemory::commit()
{
  const auto copy = [this](float * destination, const float * source, const std::size_t count) {
    CHECK_CUDA_ERROR(cudaMemcpyAsync(
      destination, source, count * sizeof(float), cudaMemcpyDeviceToDevice, stream_));
  };
  copy(instance_feature_in_d_.get(), instance_feature_out_d_.get(), num_instances_ * embed_dims_);
  copy(anchor_in_d_.get(), anchor_out_d_.get(), num_instances_ * anchor_dim_);
  copy(confidence_in_d_.get(), confidence_out_d_.get(), num_instances_);
}

}  // namespace autoware::sparsedrive::detection3d
