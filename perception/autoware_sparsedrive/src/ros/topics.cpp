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

#include "autoware/sparsedrive/ros/topics.hpp"

#include <memory>

namespace autoware::sparsedrive
{

NodeTopics create_topics(
  rclcpp::Node & node, const TopicSelection & selection, const TopicCallbacks & callbacks,
  [[maybe_unused]] cudaStream_t stream)
{
  using cuda_blackboard::CudaBlackboardSubscriber;
  using cuda_blackboard::CudaPointCloud2;
  NodeTopics topics;
  if (selection.use_lidar) {
    topics.pointcloud_sub = std::make_unique<CudaBlackboardSubscriber<CudaPointCloud2>>(
      node, "~/input/lidar/pointcloud", callbacks.pointcloud);
  }

  if (selection.use_segmentation3d) {
    topics.segmented_pointcloud_pub =
      std::make_unique<CloudPublisher>(node, "~/output/pointcloud/segmentation");
    topics.visualization_pointcloud_pub =
      std::make_unique<CloudPublisher>(node, "~/output/pointcloud/visualization");
    // The filtered cloud only removes the configured classes, so without them the topic would
    // repeat the input
    if (selection.use_segmentation3d_filter) {
      topics.filtered_pointcloud_pub =
        std::make_unique<CloudPublisher>(node, "~/output/pointcloud/filtered");
    }
  }
  if (selection.use_detection3d) {
    topics.detected_objects_pub =
      node.create_publisher<autoware_perception_msgs::msg::DetectedObjects>(
        "~/output/objects", rclcpp::QoS{1});
    topics.tracked_objects_pub =
      node.create_publisher<autoware_perception_msgs::msg::TrackedObjects>(
        "~/output/tracked_objects", rclcpp::QoS{1});
  }
  if (selection.use_motion) {
    topics.predicted_objects_pub =
      node.create_publisher<autoware_perception_msgs::msg::PredictedObjects>(
        "~/output/predicted_objects", rclcpp::QoS{1});
  }
  if (selection.use_online_map) {
    topics.online_map_pub = node.create_publisher<visualization_msgs::msg::MarkerArray>(
      "~/output/online_map", rclcpp::QoS{1});
  }
  return topics;
}

}  // namespace autoware::sparsedrive
