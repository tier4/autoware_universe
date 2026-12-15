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

#include "autoware/sparsedrive/ros/output_cloud_messages.hpp"

#include "autoware/sparsedrive/ros/point_cloud_conversions.hpp"

#include <cuda_blackboard/cuda_unique_ptr.hpp>

#include <cstdint>
#include <memory>
#include <utility>
#include <vector>

namespace autoware::sparsedrive
{
namespace
{

std::unique_ptr<cuda_blackboard::CudaPointCloud2> make_cloud(
  std::vector<sensor_msgs::msg::PointField> fields, const std::size_t point_step,
  const std::size_t capacity)
{
  auto cloud = std::make_unique<cuda_blackboard::CudaPointCloud2>();
  cloud->height = 1;
  cloud->fields = std::move(fields);
  cloud->is_bigendian = false;
  cloud->is_dense = true;
  cloud->point_step = static_cast<std::uint32_t>(point_step);
  cloud->data = cuda_blackboard::make_unique<std::uint8_t[]>(capacity * point_step);
  return cloud;
}

void finish_cloud(
  cuda_blackboard::CudaPointCloud2 & cloud, const std_msgs::msg::Header & header,
  const std::size_t num_points)
{
  cloud.header = header;
  cloud.width = static_cast<std::uint32_t>(num_points);
  cloud.row_step = cloud.width * cloud.point_step;
}

template <typename Point>
Point * device_points(const std::unique_ptr<cuda_blackboard::CudaPointCloud2> & cloud)
{
  return cloud ? reinterpret_cast<Point *>(cloud->data.get()) : nullptr;
}

}  // namespace

segmentation3d::OutputCloudTargets OutputCloudMessages::targets() const
{
  return segmentation3d::OutputCloudTargets{
    device_points<segmentation3d::SegmentedPoint>(segmented),
    device_points<segmentation3d::VisualizationPoint>(visualization),
    device_points<std::uint8_t>(filtered)};
}

void OutputCloudMessages::finish(
  const std_msgs::msg::Header & header, const segmentation3d::OutputCloudSizes & sizes)
{
  if (segmented) {
    finish_cloud(*segmented, header, sizes.segmented);
  }
  if (visualization) {
    finish_cloud(*visualization, header, sizes.visualization);
  }
  if (filtered) {
    finish_cloud(*filtered, header, sizes.filtered);
  }
}

OutputCloudMessages allocate_output_clouds(
  const OutputCloudSelection & selection, const std::size_t capacity)
{
  OutputCloudMessages messages;
  if (selection.segmented) {
    messages.segmented =
      make_cloud(segmented_cloud_fields(), sizeof(segmentation3d::SegmentedPoint), capacity);
  }
  if (selection.visualization) {
    messages.visualization = make_cloud(
      visualization_cloud_fields(), sizeof(segmentation3d::VisualizationPoint), capacity);
  }
  if (selection.filtered) {
    messages.filtered = make_cloud(
      cloud_fields(*selection.filtered), lidar::get_point_step(*selection.filtered), capacity);
  }
  return messages;
}

}  // namespace autoware::sparsedrive
