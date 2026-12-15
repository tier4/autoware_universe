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
#ifndef AUTOWARE__SPARSEDRIVE__LIDAR__PREPROCESS_KERNEL_HPP_
#define AUTOWARE__SPARSEDRIVE__LIDAR__PREPROCESS_KERNEL_HPP_

#include "autoware/sparsedrive/lidar/encoder_config.hpp"
#include "autoware/sparsedrive/lidar/point_type.hpp"

#include <autoware/cuda_utils/cuda_unique_ptr.hpp>

#include <cuda_runtime_api.h>

#include <cstddef>
#include <cstdint>
#include <vector>

namespace autoware::sparsedrive::lidar
{

struct SerializedPoolingDeviceStageView
{
  std::int64_t * indices{};
  std::int64_t * indptr{};
  std::int64_t * head_indices{};
  std::int64_t * cluster{};
  std::int32_t * grid_coord{};
  std::int64_t * serialized_code{};
  std::int64_t * serialized_order{};
  std::int64_t * serialized_inverse{};
  /// serialized_order padded to whole attention windows, [num_orders, padded_count].
  std::int64_t * patch_order{};
};

class PreprocessCuda
{
public:
  PreprocessCuda(const EncoderConfig & config, cudaStream_t stream);
  ~PreprocessCuda();

  /**
   * @brief Crops and voxelizes the lidar frame into padded voxels.
   *
   * `points` holds one `(x, y, z, intensity)` row per point. The crop drops out-of-range points
   * and the compaction preserves their order. The emitted voxels are sorted by their order-0
   * serialized code and hold the first `max_points_per_voxel` of their points in cropped order,
   * zero padded, which mirrors the training-time hard voxelization. The ordering is also required
   * by generate_serialized_pooling_metadata.
   *
   * @param points Input rows, laid out [num_points, num_point_feature_size].
   * @param num_points Number of input rows, at least one.
   * @param voxels Output padded voxel points, laid out
   * [num_voxels, max_points_per_voxel, num_point_feature_size].
   * @param num_points_per_voxel Output valid point count per voxel.
   * @param voxel_coords Output grid coordinates, laid out [num_voxels, 3].
   * @param serialized_code Output serialized codes, laid out [num_orders, num_voxels].
   * @param inverse_map Optional output mapping each cropped point to its voxel index. Skipped if
   * nullptr.
   * @param num_cropped_points Output number of in-range points.
   * @return Number of unique voxels. May exceed max_num_voxels, in which case only the first
   * max_num_voxels voxels were written to the outputs.
   */
  std::size_t generate_voxels(
    const float * points, std::size_t num_points, float * voxels,
    std::int32_t * num_points_per_voxel, std::int32_t * voxel_coords,
    std::int64_t * serialized_code, std::int64_t * inverse_map, std::size_t * num_cropped_points);

  /**
   * @brief Compacts the in-range points of the original input message.
   *
   * Must run after generate_voxels, whose crop mask and indices it consumes.
   *
   * @param source_points Message points in `input_format` layout.
   * @param input_format Point layout of `source_points`.
   * @param num_points Number of message points.
   * @param output_points Output in-range points, in `input_format` layout.
   */
  void extract_cropped_source_points(
    const void * source_points, CloudFormat input_format, std::size_t num_points,
    void * output_points);

  /**
   * @brief Builds the serialization inputs of every level the encoder and head graphs consume,
   * including each level's `patch_order` (see fill_patch_order_kernel).
   *
   * If a level would exceed its capacity (EncoderConfig::stage_voxel_capacity), the input is
   * truncated to the longest prefix whose levels all fit and the metadata is rebuilt from it.
   *
   * @param grid_coord Grid coordinates of the input voxels, laid out [num_voxels, 3].
   * @param serialized_code Codes of the first min(num_voxels, max_num_voxels) input voxels, laid
   * out [num_orders, that count].
   * @param num_voxels Number of input voxels.
   * @param stages Output device buffers to fill, one per pooling stage.
   * @param stage_counts Output voxel count per level on device, [num_stages + 1]; entry 0 is the
   * input count actually used.
   * @param stage_counts_host Pinned host copy of stage_counts, valid on return (synchronizes).
   * @pre The input voxels are sorted by their order-0 serialized code (`serialized_code` row 0),
   * as generateFeatures emits them. The coarser levels are derived with prefix scans that rely on
   * this ordering; an unsorted input silently produces wrong metadata. Asserted on device in
   * debug builds.
   */
  void generate_serialized_pooling_metadata(
    const std::int32_t * grid_coord, const std::int64_t * serialized_code, std::int64_t num_voxels,
    const std::vector<SerializedPoolingDeviceStageView> & stages, std::int64_t * stage_counts,
    std::int64_t * stage_counts_host);

  /**
   * @brief Input-level serialization order, laid out [num_orders, num_voxels]: the source of
   * input_level_patch_order() and input_level_serialized_inverse().
   *
   * Valid after generate_serialized_pooling_metadata; the buffer itself is stable for this object's
   * lifetime, so callers may bind it once. Non-const: the input-level buffers are handed straight
   * to TensorRT's setTensorAddress, which takes void *.
   */
  [[nodiscard]] std::int64_t * input_level_serialized_order() const
  {
    return input_level_order_d_.get();
  }
  /**
   * @brief Inverse permutation of input_level_serialized_order() per order, same layout, matching
   * the encoder's `serialized_inverse` input; same validity and binding rules.
   */
  [[nodiscard]] std::int64_t * input_level_serialized_inverse() const
  {
    return input_level_inverse_d_.get();
  }
  /**
   * @brief input_level_serialized_order() padded to whole attention windows, matching the encoder's
   * `patch_order` input: [num_orders, padded_voxel_count(num_voxels, 0)]. Same validity and
   * binding rules.
   */
  [[nodiscard]] std::int64_t * input_level_patch_order() const
  {
    return input_level_patch_order_d_.get();
  }

  [[nodiscard]] const std::uint32_t * crop_mask() const { return crop_mask_d_.get(); }
  [[nodiscard]] const std::uint32_t * crop_indices() const { return crop_indices_d_.get(); }
  /// In-range rows in cropped order.
  [[nodiscard]] const float * cropped_features() const { return cropped_points_d_.get(); }
  /// Valid after generate_voxels, until the next preprocessing call.
  [[nodiscard]] VoxelPointMapping voxel_point_mapping() const
  {
    return {sorted_code_indices_d_.get(), voxel_start_d_.get()};
  }

private:
  const EncoderConfig & config_;
  cudaStream_t stream_;

  // Derives every level from the first `num_voxels` input voxels; codes are read at `code_stride`.
  void build_serialized_pooling_levels(
    const std::int32_t * grid_coord, const std::int64_t * serialized_code, std::int64_t code_stride,
    std::int64_t num_voxels, const std::vector<SerializedPoolingDeviceStageView> & stages,
    std::int64_t * stage_counts);

  autoware::cuda_utils::CudaUniquePtr<float[]> cropped_points_d_{nullptr};
  autoware::cuda_utils::CudaUniquePtr<std::uint32_t[]> crop_mask_d_{nullptr};
  autoware::cuda_utils::CudaUniquePtr<std::uint32_t[]> crop_indices_d_{nullptr};

  // Voxelization keys: order-0 serialized (Morton) codes, unique per grid cell, so sorting by them
  // both deduplicates voxels and puts them in order-0 serialization order.
  autoware::cuda_utils::CudaUniquePtr<std::int64_t[]> codes_d_{nullptr};
  autoware::cuda_utils::CudaUniquePtr<std::int64_t[]> sorted_codes_d_{nullptr};
  // Original input indices, compacted and then sorted alongside the voxel codes.
  autoware::cuda_utils::CudaUniquePtr<std::uint32_t[]> code_indices_d_{nullptr};
  autoware::cuda_utils::CudaUniquePtr<std::uint32_t[]> sorted_code_indices_d_{nullptr};
  autoware::cuda_utils::CudaUniquePtr<std::uint32_t[]> unique_mask_d_{nullptr};
  autoware::cuda_utils::CudaUniquePtr<std::uint32_t[]> unique_indices_d_{nullptr};
  // Position in the sorted cropped points where each voxel's run starts.
  autoware::cuda_utils::CudaUniquePtr<std::uint32_t[]> voxel_start_d_{nullptr};
  autoware::cuda_utils::CudaUniquePtr<std::uint8_t[]> generate_voxels_workspace_d_{nullptr};
  std::size_t generate_voxels_workspace_size_{0};

  autoware::cuda_utils::CudaUniquePtrHost<std::uint32_t> num_cropped_points_;
  autoware::cuda_utils::CudaUniquePtrHost<std::uint32_t> num_unique_points_;
  cudaEvent_t num_cropped_points_copy_event_;
  cudaEvent_t num_unique_points_copy_event_;

  /// Serialization order of the input level (the deduplicated voxels generateFeatures emits),
  /// laid out [num_orders, num_voxels]. Row 0 is the identity; the remaining rows are the only
  /// sorts left in the pooling-metadata path.
  autoware::cuda_utils::CudaUniquePtr<std::int64_t[]> input_level_order_d_{nullptr};
  /// Inverse permutation of each input_level_order_d_ row, same layout; published via
  /// input_level_serialized_inverse().
  autoware::cuda_utils::CudaUniquePtr<std::int64_t[]> input_level_inverse_d_{nullptr};
  /// Each input_level_order_d_ row padded to whole attention windows; published via
  /// input_level_patch_order().
  autoware::cuda_utils::CudaUniquePtr<std::int64_t[]> input_level_patch_order_d_{nullptr};
  /// Keys for one of the input-level order sorts: each input voxel's code under the serialization
  /// order being sorted.
  autoware::cuda_utils::CudaUniquePtr<std::int64_t[]> order_sort_keys_d_{nullptr};
  /// Sorted-keys output; CUB requires the buffer, nothing reads it afterwards.
  autoware::cuda_utils::CudaUniquePtr<std::int64_t[]> order_sort_sorted_keys_d_{nullptr};
  /// Filled with 0..n-1 and sorted alongside the keys, which leaves it listing the voxel indices
  /// in ascending code order; written directly into the input_level_order_d_ row.
  autoware::cuda_utils::CudaUniquePtr<std::int64_t[]> order_sort_indices_d_{nullptr};
  /// Run-start flags: 1 where the parent voxel changes while walking a level, either in storage
  /// order (pooling) or as listed by one of its serialization orders; 0 elsewhere.
  autoware::cuda_utils::CudaUniquePtr<std::int64_t[]> run_flags_d_{nullptr};
  /// Inclusive scan of run_flags_d_, numbering each element's run; run id - 1 is the pooled-level
  /// slot the element scatters to.
  autoware::cuda_utils::CudaUniquePtr<std::int64_t[]> run_ids_d_{nullptr};
  autoware::cuda_utils::CudaUniquePtr<std::uint8_t[]> pooling_workspace_d_{nullptr};
  std::size_t pooling_workspace_size_{0};
  // Truncation walk: capacity per level, each stage's indptr pointer, and the resulting count.
  autoware::cuda_utils::CudaUniquePtr<std::int64_t[]> stage_capacity_d_{nullptr};
  autoware::cuda_utils::CudaUniquePtr<const std::int64_t *[]> stage_indptr_d_{nullptr};
  autoware::cuda_utils::CudaUniquePtr<std::int64_t> truncated_input_count_d_{nullptr};
  autoware::cuda_utils::CudaUniquePtrHost<std::int64_t> truncated_input_count_;
  int code_sort_end_bit_{64};
};

}  // namespace autoware::sparsedrive::lidar

#endif  // AUTOWARE__SPARSEDRIVE__LIDAR__PREPROCESS_KERNEL_HPP_
