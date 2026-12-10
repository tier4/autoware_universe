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

#ifndef QCNET_NODE_HPP_
#define QCNET_NODE_HPP_

#include "autoware/qcnet/pipeline.hpp"

#include <autoware_utils/ros/polling_subscriber.hpp>
#include <autoware_utils_debug/debug_publisher.hpp>
#include <autoware_utils_system/stop_watch.hpp>
#include <rclcpp/rclcpp.hpp>

#include <autoware_map_msgs/msg/lanelet_map_bin.hpp>
#include <autoware_perception_msgs/msg/predicted_objects.hpp>
#include <autoware_perception_msgs/msg/tracked_objects.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include <chrono>
#include <memory>
#include <string>

namespace autoware::qcnet
{
/**
 * ROS 2 node running QCNet on tracked objects with the Lanelet2 map and the ego odometry.
 */
class QCNetNode : public rclcpp::Node
{
public:
  using LaneletMapBin = autoware_map_msgs::msg::LaneletMapBin;
  using Odometry = nav_msgs::msg::Odometry;
  using PredictedObjects = autoware_perception_msgs::msg::PredictedObjects;
  using TrackedObjects = autoware_perception_msgs::msg::TrackedObjects;

  explicit QCNetNode(const rclcpp::NodeOptions & options);

private:
  void on_objects(const TrackedObjects::ConstSharedPtr objects_msg);
  void on_map(const LaneletMapBin::ConstSharedPtr map_msg);
  void on_debug(const PipelineStats & stats) const;

  rclcpp::Subscription<TrackedObjects>::SharedPtr objects_subscription_;
  rclcpp::Subscription<LaneletMapBin>::SharedPtr map_subscription_;
  autoware_utils::InterProcessPollingSubscriber<Odometry> odometry_subscription_{
    this, "~/input/odometry"};
  rclcpp::Publisher<PredictedObjects>::SharedPtr objects_publisher_;

  std::unique_ptr<PipelineBase> pipeline_;

  std::unique_ptr<autoware_utils_system::StopWatch<std::chrono::milliseconds>> stopwatch_;
  std::unique_ptr<autoware_utils_debug::DebugPublisher> debug_publisher_;
};
}  // namespace autoware::qcnet

#endif  // QCNET_NODE_HPP_
