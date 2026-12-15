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

#ifndef AUTOWARE__SPARSEDRIVE__ROS__POINT_CLOUD_CONVERSIONS_HPP_
#define AUTOWARE__SPARSEDRIVE__ROS__POINT_CLOUD_CONVERSIONS_HPP_

#include "autoware/sparsedrive/lidar/point_cloud_view.hpp"
#include "autoware/sparsedrive/lidar/point_type.hpp"

#include <cuda_blackboard/cuda_pointcloud2.hpp>

#include <sensor_msgs/msg/point_field.hpp>

#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

namespace autoware::sparsedrive
{

/// Point layout of a cloud by its fields, UNKNOWN for a layout the model cannot read.
lidar::CloudFormat detect_cloud_format(const std::vector<sensor_msgs::msg::PointField> & fields);

/// View of the points of a cloud message, sharing its device memory. The message must outlive the
/// model frame that reads the view.
lidar::PointCloudView to_point_cloud_view(const cuda_blackboard::CudaPointCloud2 & cloud);

/// Fields of the segmented cloud, one SegmentedPoint per point.
std::vector<sensor_msgs::msg::PointField> segmented_cloud_fields();

/// Fields of the visualization cloud, one VisualizationPoint per point.
std::vector<sensor_msgs::msg::PointField> visualization_cloud_fields();

/// Fields of a cloud of a point layout.
/// @throws std::invalid_argument For the UNKNOWN layout.
std::vector<sensor_msgs::msg::PointField> cloud_fields(lidar::CloudFormat format);

/**
 * @brief The PointCloudClassification id the segmented points carry for every model class.
 *
 * @param class_names Segmentation class names, indexed by model output label.
 * @param class_mapping Class name to PointCloudClassification name, it may hold more classes.
 * @return One id per class name.
 * @throws std::runtime_error If a class name has no entry in the mapping.
 * @throws std::invalid_argument If a mapped value is not a PointCloudClassification name.
 */
std::vector<std::uint8_t> classification_ids(
  const std::vector<std::string> & class_names,
  const std::unordered_map<std::string, std::string> & class_mapping);

}  // namespace autoware::sparsedrive

#endif  // AUTOWARE__SPARSEDRIVE__ROS__POINT_CLOUD_CONVERSIONS_HPP_
