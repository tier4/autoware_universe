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

#ifndef AUTOWARE__SPARSEDRIVE__ROS__OUTPUT_CLOUD_MESSAGES_HPP_
#define AUTOWARE__SPARSEDRIVE__ROS__OUTPUT_CLOUD_MESSAGES_HPP_

#include "autoware/sparsedrive/lidar/point_type.hpp"
#include "autoware/sparsedrive/segmentation3d/output_cloud.hpp"

#include <cuda_blackboard/cuda_pointcloud2.hpp>

#include <std_msgs/msg/header.hpp>

#include <cstddef>
#include <memory>
#include <optional>

namespace autoware::sparsedrive
{

/// The segmentation clouds a frame publishes.
struct OutputCloudSelection
{
  bool segmented{false};
  bool visualization{false};
  /// Point layout of the filtered cloud, nothing when the frame publishes none.
  std::optional<lidar::CloudFormat> filtered;
};

/// The messages of the segmentation clouds of one frame, null for a cloud the frame does not
/// publish. The model writes the points straight into their device buffers.
struct OutputCloudMessages
{
  std::unique_ptr<cuda_blackboard::CudaPointCloud2> segmented;
  std::unique_ptr<cuda_blackboard::CudaPointCloud2> visualization;
  std::unique_ptr<cuda_blackboard::CudaPointCloud2> filtered;

  /// Device buffers of the messages, the targets of the model frame.
  [[nodiscard]] segmentation3d::OutputCloudTargets targets() const;

  /// Stamp every message with the header and size it to the points the frame wrote.
  void finish(const std_msgs::msg::Header & header, const segmentation3d::OutputCloudSizes & sizes);
};

/// Allocate the messages of the selected clouds, each holding up to capacity points.
OutputCloudMessages allocate_output_clouds(
  const OutputCloudSelection & selection, std::size_t capacity);

}  // namespace autoware::sparsedrive

#endif  // AUTOWARE__SPARSEDRIVE__ROS__OUTPUT_CLOUD_MESSAGES_HPP_
