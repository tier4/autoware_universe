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

#ifndef AUTOWARE__SPARSEDRIVE__ROS__SPARSEDRIVE_NODE_HPP_
#define AUTOWARE__SPARSEDRIVE__ROS__SPARSEDRIVE_NODE_HPP_

#include "autoware/sparsedrive/ros/object_conversions.hpp"
#include "autoware/sparsedrive/ros/output_cloud_messages.hpp"
#include "autoware/sparsedrive/ros/parameters.hpp"
#include "autoware/sparsedrive/ros/rclcpp_logger.hpp"
#include "autoware/sparsedrive/ros/topics.hpp"
#include "autoware/sparsedrive/sparsedrive_config.hpp"
#include "autoware/sparsedrive/sparsedrive_trt.hpp"
#include "autoware/sparsedrive/visibility_control.hpp"

#include <autoware_utils/ros/debug_publisher.hpp>
#include <autoware_utils/ros/published_time_publisher.hpp>
#include <autoware_utils/system/stop_watch.hpp>
#include <rclcpp/rclcpp.hpp>

#include <std_msgs/msg/header.hpp>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace autoware::sparsedrive
{

/**
 * @brief The SparseDrive node for lidar models.
 *
 * Every point cloud triggers a frame.
 */
class SPARSEDRIVE_PUBLIC SparseDriveNode : public rclcpp::Node
{
public:
  explicit SparseDriveNode(const rclcpp::NodeOptions & options);

private:
  void pointcloud_callback(const std::shared_ptr<const cuda_blackboard::CudaPointCloud2> & msg_ptr);
  void run_frame(const std_msgs::msg::Header & header, FrameInputs & inputs);
  void publish_clouds(OutputCloudMessages && clouds);
  void publish_objects(
    const std_msgs::msg::Header & header, const std::vector<Box3D> & boxes,
    const std::optional<motion::Result> & motion);
  void publish_online_map(
    const std_msgs::msg::Header & header, const std::vector<online_map::Polyline> & polylines);
  /// Pose of the lidar frame in the world frame at the frame stamp, or nothing when TF cannot
  /// provide it. Without a TF buffer the frames need no relation and the pose is the identity.
  std::optional<StampedEgoPose> resolve_ego_pose(const std_msgs::msg::Header & header) const;
  /// The segmentation clouds with a subscriber, the filtered cloud in the layout of the input.
  [[nodiscard]] OutputCloudSelection requested_clouds(lidar::CloudFormat input_format) const;
  void publish_diagnostics(const std_msgs::msg::Header & header, const FrameOutputs & outputs);

  Selection selection_;
  std::string world_frame_id_;

  // Only the temporal memory of the detection head relates frames: without it the TF buffer and
  // its listener thread are never created.
  std::optional<tf2_ros::Buffer> tf_buffer_;
  std::optional<tf2_ros::TransformListener> tf_listener_;

  std::shared_ptr<const RclcppLogger> logger_;
  std::unique_ptr<SparseDriveTRT> model_ptr_{nullptr};
  // Points every segmentation cloud holds at most, 0 without a segmentation head
  std::size_t cloud_capacity_{0};
  NodeTopics topics_;

  std::vector<std::uint8_t> detection_labels_;
  std::optional<double> motion_step_seconds_;
  std::optional<OnlineMapPublishing> online_map_publishing_;
  // Identifies the tracks of this node run in their UUID
  std::uint64_t session_id_{0};
  bool use_velocity_{false};

  // debugger
  std::unique_ptr<autoware_utils::StopWatch<std::chrono::milliseconds>> stop_watch_ptr_{nullptr};
  std::unique_ptr<autoware_utils::DebugPublisher> debug_publisher_ptr_{nullptr};
  std::unique_ptr<autoware_utils::PublishedTimePublisher> published_time_pub_{nullptr};
};

}  // namespace autoware::sparsedrive

#endif  // AUTOWARE__SPARSEDRIVE__ROS__SPARSEDRIVE_NODE_HPP_
