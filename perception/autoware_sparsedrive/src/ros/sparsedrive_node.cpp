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

#include "autoware/sparsedrive/ros/sparsedrive_node.hpp"

#include "autoware/sparsedrive/ros/object_conversions.hpp"
#include "autoware/sparsedrive/ros/online_map_markers.hpp"
#include "autoware/sparsedrive/ros/parameters.hpp"
#include "autoware/sparsedrive/ros/point_cloud_conversions.hpp"

#include <tf2_eigen/tf2_eigen.hpp>

#include <autoware_internal_debug_msgs/msg/float64_stamped.hpp>
#include <autoware_internal_debug_msgs/msg/int64_stamped.hpp>

#include <tf2/exceptions.h>

#include <cstdint>
#include <memory>
#include <optional>
#include <random>
#include <string>
#include <utility>
#include <vector>

namespace autoware::sparsedrive
{

SparseDriveNode::SparseDriveNode(const rclcpp::NodeOptions & options) : Node("sparsedrive", options)
{
  auto parameters = declare_node_parameters(*this);
  selection_ = parameters.model.selection();
  if (parameters.detection3d) {
    const auto & publishing = *parameters.detection3d;
    detection_labels_ = publishing.labels;
    use_velocity_ = publishing.use_velocity;
    // Track ids restart with every run, the session keeps their UUIDs apart
    std::random_device random_device;
    session_id_ = (static_cast<std::uint64_t>(random_device()) << 32U) | random_device();
  }
  motion_step_seconds_ = parameters.motion_step_seconds;
  online_map_publishing_ = parameters.online_map;

  if (parameters.world_frame_id) {
    world_frame_id_ = *parameters.world_frame_id;
    tf_buffer_.emplace(this->get_clock());
    tf_listener_.emplace(*tf_buffer_);
  }

  logger_ = std::make_shared<const RclcppLogger>(get_logger());
  model_ptr_ = std::make_unique<SparseDriveTRT>(parameters.model, logger_);
  if (selection_.use_segmentation3d) {
    cloud_capacity_ = model_ptr_->segmentation_output_capacity();
  }

  const TopicSelection topic_selection{
    selection_.use_lidar,          selection_.use_detection3d,           selection_.use_motion,
    selection_.use_segmentation3d, parameters.use_segmentation3d_filter, selection_.use_online_map};
  const TopicCallbacks callbacks{[this](const auto & msg_ptr) { pointcloud_callback(msg_ptr); }};
  topics_ = create_topics(*this, topic_selection, callbacks, model_ptr_->stream());

  published_time_pub_ = std::make_unique<autoware_utils::PublishedTimePublisher>(this);
  {
    using autoware_utils::DebugPublisher;
    using autoware_utils::StopWatch;
    stop_watch_ptr_ = std::make_unique<StopWatch<std::chrono::milliseconds>>();
    debug_publisher_ptr_ = std::make_unique<DebugPublisher>(this, this->get_name());
    stop_watch_ptr_->tic("cyclic");
    stop_watch_ptr_->tic("processing/total");
  }

  const auto descriptor = rcl_interfaces::msg::ParameterDescriptor{}.set__read_only(true);
  if (this->declare_parameter<bool>("build_only", false, descriptor)) {
    RCLCPP_INFO(this->get_logger(), "TensorRT engines were built. Shutting down the node.");
    rclcpp::shutdown();
  }
}

std::optional<StampedEgoPose> SparseDriveNode::resolve_ego_pose(
  const std_msgs::msg::Header & header) const
{
  const double stamp_seconds = rclcpp::Time(header.stamp).seconds();
  // Without a temporal memory the pose of the frame cancels out
  if (!tf_buffer_) {
    return StampedEgoPose{stamp_seconds, Eigen::Isometry3d::Identity()};
  }
  try {
    const auto transform = tf_buffer_->lookupTransform(
      world_frame_id_, header.frame_id, header.stamp, rclcpp::Duration::from_seconds(0.5));
    return StampedEgoPose{stamp_seconds, tf2::transformToEigen(transform.transform)};
  } catch (const tf2::TransformException & exception) {
    RCLCPP_WARN_STREAM(get_logger(), exception.what());
    return std::nullopt;
  }
}

OutputCloudSelection SparseDriveNode::requested_clouds(const lidar::CloudFormat input_format) const
{
  OutputCloudSelection selection;
  selection.segmented = has_subscribers(topics_.segmented_pointcloud_pub);
  selection.visualization = has_subscribers(topics_.visualization_pointcloud_pub);
  if (has_subscribers(topics_.filtered_pointcloud_pub)) {
    selection.filtered = model_ptr_->filtered_cloud_format(input_format);
  }
  return selection;
}

void SparseDriveNode::pointcloud_callback(
  const std::shared_ptr<const cuda_blackboard::CudaPointCloud2> & msg_ptr)
{
  // The view shares the device memory of the message, which outlives the frame
  FrameInputs inputs;
  inputs.lidar_cloud = to_point_cloud_view(*msg_ptr);
  if (inputs.lidar_cloud->format == lidar::CloudFormat::UNKNOWN) {
    RCLCPP_ERROR_THROTTLE(
      get_logger(), *get_clock(), 5000, "The point layout of the input cloud is not supported.");
    return;
  }
  run_frame(msg_ptr->header, inputs);
}

void SparseDriveNode::run_frame(const std_msgs::msg::Header & header, FrameInputs & inputs)
{
  const bool objects = has_subscribers(topics_.detected_objects_pub) ||
                       has_subscribers(topics_.tracked_objects_pub) ||
                       has_subscribers(topics_.predicted_objects_pub);
  const bool online_map = has_subscribers(topics_.online_map_pub);
  const auto cloud_selection =
    cloud_capacity_ > 0 ? requested_clouds(inputs.lidar_cloud->format) : OutputCloudSelection{};
  if (
    !objects && !online_map && !cloud_selection.segmented && !cloud_selection.visualization &&
    !cloud_selection.filtered) {
    return;
  }
  stop_watch_ptr_->toc("processing/total", true);

  const auto ego_pose = resolve_ego_pose(header);
  if (!ego_pose) {
    RCLCPP_WARN(get_logger(), "The world transform is unavailable. Skipping inference.");
    return;
  }
  inputs.ego_pose = *ego_pose;

  auto clouds = allocate_output_clouds(cloud_selection, cloud_capacity_);
  const FrameRequest request{objects, online_map, clouds.targets()};
  FrameOutputs outputs;
  const bool succeeded = model_ptr_->infer(inputs, request, outputs);

  // The hand-over to the publish workers is part of `total_ms`, not of `postprocess_ms`.
  if (succeeded) {
    clouds.finish(header, outputs.clouds);
    publish_clouds(std::move(clouds));
  }
  if (outputs.boxes && objects) {
    publish_objects(header, *outputs.boxes, outputs.motion);
  }
  if (outputs.online_map && online_map) {
    publish_online_map(header, *outputs.online_map);
  }
  publish_diagnostics(header, outputs);
}

void SparseDriveNode::publish_clouds(OutputCloudMessages && clouds)
{
  if (clouds.segmented) {
    topics_.segmented_pointcloud_pub->publish(std::move(clouds.segmented));
  }
  if (clouds.visualization) {
    topics_.visualization_pointcloud_pub->publish(std::move(clouds.visualization));
  }
  if (clouds.filtered) {
    topics_.filtered_pointcloud_pub->publish(std::move(clouds.filtered));
  }
}

void SparseDriveNode::publish_diagnostics(
  const std_msgs::msg::Header & header, const FrameOutputs & outputs)
{
  const double cyclic_time_ms = stop_watch_ptr_->toc("cyclic", true);
  const double processing_time_ms = stop_watch_ptr_->toc("processing/total", true);
  const double pipeline_latency_ms =
    std::chrono::duration<double, std::milli>(
      std::chrono::nanoseconds((this->get_clock()->now() - header.stamp).nanoseconds()))
      .count();
  using autoware_internal_debug_msgs::msg::Float64Stamped;
  debug_publisher_ptr_->publish<Float64Stamped>("debug/cyclic_time_ms", cyclic_time_ms);
  debug_publisher_ptr_->publish<Float64Stamped>("debug/pipeline_latency_ms", pipeline_latency_ms);
  debug_publisher_ptr_->publish<Float64Stamped>(
    "debug/processing_time/total_ms", processing_time_ms);
  for (const auto & [topic, time_ms] : outputs.processing_times_ms) {
    debug_publisher_ptr_->publish<Float64Stamped>(topic, time_ms);
  }
}

void SparseDriveNode::publish_objects(
  const std_msgs::msg::Header & header, const std::vector<Box3D> & boxes,
  const std::optional<motion::Result> & motion)
{
  // The head keeps one query per object, so the boxes stay aligned with their tracks and
  // trajectories without a suppression.
  autoware_perception_msgs::msg::DetectedObjects detected_msg;
  detected_msg.header = header;
  detected_msg.objects.reserve(boxes.size());
  for (const auto & box3d : boxes) {
    autoware_perception_msgs::msg::DetectedObject object;
    box3d_to_detected_object(box3d, detection_labels_, use_velocity_, object);
    detected_msg.objects.emplace_back(std::move(object));
  }
  topics_.detected_objects_pub->publish(detected_msg);
  published_time_pub_->publish_if_subscribed(topics_.detected_objects_pub, header.stamp);

  // Every instance holding a track is published again under its track id
  autoware_perception_msgs::msg::TrackedObjects tracked_msg;
  tracked_msg.header = header;
  for (std::size_t index = 0; index < boxes.size(); ++index) {
    if (boxes[index].track_id >= 0) {
      tracked_msg.objects.push_back(detected_object_to_tracked_object(
        detected_msg.objects[index], track_uuid(session_id_, boxes[index].track_id)));
    }
  }
  topics_.tracked_objects_pub->publish(tracked_msg);
  published_time_pub_->publish_if_subscribed(topics_.tracked_objects_pub, header.stamp);
  if (!motion) {
    return;
  }

  // The tracked boxes once more with the trajectory modes of their query
  autoware_perception_msgs::msg::PredictedObjects predicted_msg;
  predicted_msg.header = header;
  std::size_t tracked_index = 0;
  for (std::size_t index = 0; index < boxes.size(); ++index) {
    if (boxes[index].track_id >= 0) {
      predicted_msg.objects.push_back(tracked_object_to_predicted_object(
        tracked_msg.objects[tracked_index++], motion->agents[index], *motion_step_seconds_));
    }
  }
  topics_.predicted_objects_pub->publish(predicted_msg);
  published_time_pub_->publish_if_subscribed(topics_.predicted_objects_pub, header.stamp);
}

void SparseDriveNode::publish_online_map(
  const std_msgs::msg::Header & header, const std::vector<online_map::Polyline> & polylines)
{
  // The polylines lie in the lidar frame of the input cloud
  topics_.online_map_pub->publish(to_online_map_markers(
    header, polylines, online_map_publishing_->class_names,
    online_map_publishing_->score_threshold));
}

}  // namespace autoware::sparsedrive

#include "rclcpp_components/register_node_macro.hpp"

RCLCPP_COMPONENTS_REGISTER_NODE(autoware::sparsedrive::SparseDriveNode)
