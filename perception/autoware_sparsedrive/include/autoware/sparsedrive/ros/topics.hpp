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

#ifndef AUTOWARE__SPARSEDRIVE__ROS__TOPICS_HPP_
#define AUTOWARE__SPARSEDRIVE__ROS__TOPICS_HPP_

#include "autoware/sparsedrive/visibility_control.hpp"

#include <cuda_blackboard/cuda_blackboard_publisher.hpp>
#include <cuda_blackboard/cuda_blackboard_subscriber.hpp>
#include <cuda_blackboard/cuda_pointcloud2.hpp>
#include <rclcpp/rclcpp.hpp>

#include <autoware_perception_msgs/msg/detected_objects.hpp>
#include <autoware_perception_msgs/msg/predicted_objects.hpp>
#include <autoware_perception_msgs/msg/tracked_objects.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <cuda_runtime_api.h>

#include <functional>
#include <memory>

namespace autoware::sparsedrive
{

/// The inputs and outputs a node advertises: the lidar input of a lidar model, outputs of the
/// enabled heads only.
struct TopicSelection
{
  bool use_lidar{false};
  bool use_detection3d{false};
  bool use_motion{false};
  bool use_segmentation3d{false};
  /// Whether the segmentation head filters classes, which adds the filtered cloud.
  bool use_segmentation3d_filter{false};
  bool use_online_map{false};
};

/// The callbacks of the input topics.
struct TopicCallbacks
{
  std::function<void(const std::shared_ptr<const cuda_blackboard::CudaPointCloud2> &)> pointcloud;
};

// The cuda_blackboard of this workspace (v0.2.0) has no CudaBlackboardAsyncPublisher, the clouds
// are published synchronously.
using CloudPublisher = cuda_blackboard::CudaBlackboardPublisher<cuda_blackboard::CudaPointCloud2>;

/// The subscriptions and publishers of a node, each set only when selected.
struct NodeTopics
{
  std::unique_ptr<cuda_blackboard::CudaBlackboardSubscriber<cuda_blackboard::CudaPointCloud2>>
    pointcloud_sub;
  std::unique_ptr<CloudPublisher> segmented_pointcloud_pub;
  std::unique_ptr<CloudPublisher> visualization_pointcloud_pub;
  std::unique_ptr<CloudPublisher> filtered_pointcloud_pub;
  rclcpp::Publisher<autoware_perception_msgs::msg::DetectedObjects>::SharedPtr detected_objects_pub;
  rclcpp::Publisher<autoware_perception_msgs::msg::TrackedObjects>::SharedPtr tracked_objects_pub;
  rclcpp::Publisher<autoware_perception_msgs::msg::PredictedObjects>::SharedPtr
    predicted_objects_pub;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr online_map_pub;
};

/// Whether a publisher is advertised and reaches a subscriber.
template <typename PublisherPtr>
[[nodiscard]] bool has_subscribers(const PublisherPtr & publisher)
{
  return publisher &&
         publisher->get_subscription_count() + publisher->get_intra_process_subscription_count() >
           0U;
}

/**
 * @brief Create the topics of a node.
 *
 * Inputs: ~/input/lidar/pointcloud.
 * Outputs: ~/output/objects and ~/output/tracked_objects with the detection head,
 * ~/output/predicted_objects with the motion head, ~/output/pointcloud/segmentation,
 * ~/output/pointcloud/visualization and, with a filter, ~/output/pointcloud/filtered with the
 * segmentation head, ~/output/online_map with the online map head.
 *
 * @param stream Consumer stream of the CUDA input messages, unused: the subscriber of the
 * cuda_blackboard of this workspace (v0.2.0) takes no consumer stream.
 */
SPARSEDRIVE_PUBLIC NodeTopics create_topics(
  rclcpp::Node & node, const TopicSelection & selection, const TopicCallbacks & callbacks,
  cudaStream_t stream);

}  // namespace autoware::sparsedrive

#endif  // AUTOWARE__SPARSEDRIVE__ROS__TOPICS_HPP_
