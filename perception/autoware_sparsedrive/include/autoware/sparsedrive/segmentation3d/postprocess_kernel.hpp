// Copyright 2025 TIER IV, Inc.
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

#ifndef AUTOWARE__SPARSEDRIVE__SEGMENTATION3D__POSTPROCESS_KERNEL_HPP_
#define AUTOWARE__SPARSEDRIVE__SEGMENTATION3D__POSTPROCESS_KERNEL_HPP_

#include "autoware/sparsedrive/lidar/point_type.hpp"
#include "autoware/sparsedrive/segmentation3d/head_config.hpp"
#include "autoware/sparsedrive/segmentation3d/output_cloud.hpp"

#include <autoware/cuda_utils/cuda_check_error.hpp>
#include <autoware/cuda_utils/cuda_unique_ptr.hpp>

#include <cuda_runtime_api.h>

namespace autoware::sparsedrive::segmentation3d
{

// The segmentation head writes its clouds in the layouts of the lidar input
using lidar::can_convert_format;
using lidar::CloudFormat;
using lidar::CloudPointType;
using lidar::CloudPointTypeXYZI;
using lidar::CloudPointTypeXYZIRADRT;
using lidar::CloudPointTypeXYZIRC;
using lidar::CloudPointTypeXYZIRCAEDT;
using lidar::get_num_fields;
using lidar::get_point_step;
using lidar::parse_cloud_format_string;
using lidar::VoxelPointMapping;

using autoware::cuda_utils::CudaUniquePtr;

class PostprocessCuda
{
public:
  explicit PostprocessCuda(const HeadConfig & config, cudaStream_t stream);

  /// Publishes every row in input order. `input_features` holds one row of `feature_stride` floats
  /// per point, xyz first.
  std::size_t create_visualization_pointcloud(
    const float * input_features, std::int64_t feature_stride, const std::int64_t * pred_labels,
    VisualizationPoint * output_points, std::size_t num_classes, std::size_t num_points);

  /// Published rows keep their input order. `input_features` holds one row of `feature_stride`
  /// floats per point, xyz first.
  std::size_t create_segmentation_pointcloud(
    const float * input_features, std::int64_t feature_stride, const std::int64_t * pred_labels,
    const float * pred_probs, SegmentedPoint * output_points, std::size_t num_classes,
    std::size_t num_points);

  void reconstruct_partial(
    const std::int64_t * inverse_map, const std::int64_t * voxel_labels, const float * voxel_probs,
    std::int64_t * output_labels, float * output_probs, std::size_t num_classes,
    std::size_t num_cropped_points, std::size_t num_voxels);

  void reconstruct_full(
    const std::uint32_t * crop_mask, const std::uint32_t * crop_indices,
    const std::int64_t * inverse_map, const std::int64_t * voxel_labels, const float * voxel_probs,
    std::int64_t * output_labels, float * output_probs, std::size_t num_classes,
    std::size_t num_points, std::size_t num_voxels);

  /// Optional voxel mapping selects the source point of every voxel from the original input.
  /// Published rows keep their input order.
  std::size_t create_filtered_pointcloud(
    const void * compact_input_points, CloudFormat input_format, CloudFormat output_format,
    const float * pred_probs, void * output_points, std::size_t num_classes, std::size_t num_points,
    VoxelPointMapping voxel_mapping = {});

private:
  // Stable compaction: mark the rows to publish, prefix-sum the mask, then write each row at its
  // scanned offset, so every output cloud keeps the input order.
  void check_output_capacity(std::size_t num_points) const;
  void scan_keep_mask(std::size_t num_points);
  std::size_t read_output_count(std::size_t num_points);

  HeadConfig config_;

  CudaUniquePtr<std::uint32_t[]> keep_mask_d_{nullptr};
  CudaUniquePtr<std::uint32_t[]> output_offsets_d_{nullptr};
  CudaUniquePtr<std::uint8_t[]> scan_workspace_d_{nullptr};
  std::size_t scan_workspace_size_{0};
  std::size_t output_capacity_{0};
  CudaUniquePtr<float[]> color_map_d_{nullptr};
  CudaUniquePtr<std::uint8_t[]> class_id_to_classification_d_{nullptr};
  CudaUniquePtr<std::uint32_t[]> filter_class_indices_d_{nullptr};
  cudaStream_t stream_;
};

}  // namespace autoware::sparsedrive::segmentation3d

#endif  // AUTOWARE__SPARSEDRIVE__SEGMENTATION3D__POSTPROCESS_KERNEL_HPP_
