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

#ifndef AUTOWARE__SPARSEDRIVE__DETECTION3D__TEMPORAL_INSTANCE_MEMORY_HPP_
#define AUTOWARE__SPARSEDRIVE__DETECTION3D__TEMPORAL_INSTANCE_MEMORY_HPP_

#include <autoware/cuda_utils/cuda_unique_ptr.hpp>

#include <cuda_runtime_api.h>

#include <cstddef>

namespace autoware::sparsedrive::detection3d
{

/// The instances a temporal head keeps for the next frame: their features, anchors and
/// confidences.
///
/// The engine takes the memory of the last frame (`temp_instance_feature`, `temp_anchor`,
/// `temp_confidence`) and returns the memory of the next frame (`*_out`). The warp into the
/// incoming frame and the confidence decay run in the graph, so this class only holds the buffers
/// and feeds the outputs back. The memory starts zeroed, the closed gate of the first frame makes
/// the graph discard it.
class TemporalInstanceMemory
{
public:
  TemporalInstanceMemory(
    std::size_t num_instances, std::size_t embed_dims, std::size_t anchor_dim, cudaStream_t stream);

  /// Feed the memory outputs back as the next inputs. Enqueue after the engine on its stream.
  void commit();

  [[nodiscard]] float * instance_feature_in() const { return instance_feature_in_d_.get(); }
  [[nodiscard]] float * anchor_in() const { return anchor_in_d_.get(); }
  [[nodiscard]] float * confidence_in() const { return confidence_in_d_.get(); }
  [[nodiscard]] float * instance_feature_out() const { return instance_feature_out_d_.get(); }
  [[nodiscard]] float * anchor_out() const { return anchor_out_d_.get(); }
  [[nodiscard]] float * confidence_out() const { return confidence_out_d_.get(); }

  [[nodiscard]] std::size_t num_instances() const { return num_instances_; }
  [[nodiscard]] std::size_t embed_dims() const { return embed_dims_; }
  [[nodiscard]] std::size_t anchor_dim() const { return anchor_dim_; }

private:
  std::size_t num_instances_;
  std::size_t embed_dims_;
  std::size_t anchor_dim_;
  cudaStream_t stream_;

  autoware::cuda_utils::CudaUniquePtr<float[]> instance_feature_in_d_;
  autoware::cuda_utils::CudaUniquePtr<float[]> anchor_in_d_;
  autoware::cuda_utils::CudaUniquePtr<float[]> confidence_in_d_;
  autoware::cuda_utils::CudaUniquePtr<float[]> instance_feature_out_d_;
  autoware::cuda_utils::CudaUniquePtr<float[]> anchor_out_d_;
  autoware::cuda_utils::CudaUniquePtr<float[]> confidence_out_d_;
};

}  // namespace autoware::sparsedrive::detection3d

#endif  // AUTOWARE__SPARSEDRIVE__DETECTION3D__TEMPORAL_INSTANCE_MEMORY_HPP_
