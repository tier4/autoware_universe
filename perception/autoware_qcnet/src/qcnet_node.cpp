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

#include "qcnet_node.hpp"

#include "autoware/qcnet/snapshot/pipeline.hpp"
#include "autoware/qcnet/snapshot/qcnet_trt.hpp"
#include "autoware/qcnet/stream/pipeline.hpp"
#include "autoware/qcnet/stream/qcnet_trt.hpp"
#include "autoware/qcnet/types.hpp"

#include <autoware/lanelet2_utils/conversion.hpp>
#include <autoware/tensorrt_common/utils.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include <autoware_internal_debug_msgs/msg/float64_stamped.hpp>

#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace autoware::qcnet
{
QCNetNode::QCNetNode(const rclcpp::NodeOptions & options) : rclcpp::Node("qcnet", options)
{
  using std::placeholders::_1;

  // Values fixed by the exported model (ml_package_qcnet.param.yaml).
  ModelSpec spec;
  spec.num_historical_steps = declare_parameter<int>("model_params.num_historical_steps");
  spec.num_future_steps = declare_parameter<int>("model_params.num_future_steps");
  spec.num_modes = declare_parameter<int>("model_params.num_modes");
  spec.time_step = declare_parameter<double>("model_params.time_step");
  const auto onnx_path = declare_parameter<std::string>("model_params.onnx_path");
  const auto engine_path = declare_parameter<std::string>("model_params.engine_path");
  const auto precision = declare_parameter<std::string>("model_params.trt_precision");
  const auto workspace_size = declare_parameter<int>("model_params.workspace_size");

  // Engine optimization profile, each axis as [min, opt, max] (the targets share the agents').
  const auto axis_profile = [this](const std::string & name) {
    const auto values = declare_parameter<std::vector<int64_t>>(name);
    if (values.size() != 3) {
      throw std::invalid_argument(name + " must be [min, opt, max]");
    }
    return AxisProfile{
      static_cast<int32_t>(values[0]), static_cast<int32_t>(values[1]),
      static_cast<int32_t>(values[2])};
  };
  TrtProfile profile;
  profile.agents = axis_profile("profile.num_agents");
  profile.targets = profile.agents;
  profile.polygons = axis_profile("profile.num_polygons");
  profile.points = axis_profile("profile.num_points");

  PipelineParams params;
  params.max_interpolation_gap = declare_parameter<double>("preprocess.max_interpolation_gap");
  params.interpolation_tolerance = declare_parameter<double>("preprocess.interpolation_tolerance");
  params.history_timeout = declare_parameter<double>("preprocess.history_timeout");
  params.map_radius = declare_parameter<double>("preprocess.map_radius");
  params.lane_point_spacing = declare_parameter<double>("preprocess.lane_point_spacing");
  params.max_lane_length = declare_parameter<double>("preprocess.max_lane_length");
  params.heading.min_speed = declare_parameter<double>("preprocess.heading_min_speed");
  params.heading.flip_hold_time = declare_parameter<double>("preprocess.heading_flip_hold_time");
  params.stream.map_radius = declare_parameter<double>("streaming.map_radius");
  params.stream.map_update_distance = declare_parameter<double>("streaming.map_update_distance");
  params.max_num_polygons = static_cast<size_t>(profile.polygons.max);
  params.preprocess.max_num_agents = static_cast<size_t>(profile.agents.max);
  params.preprocess.max_num_points = static_cast<size_t>(profile.points.max);
  params.postprocess.score_threshold = declare_parameter<double>("postprocess.score_threshold");
  params.postprocess.stationary_distance =
    declare_parameter<double>("postprocess.stationary_distance");

  const auto workspace = 1ULL << static_cast<unsigned>(workspace_size);
  if (declare_parameter<bool>("model_params.streaming")) {
    const auto load_config = [&](const std::string & name) {
      return tensorrt_common::TrtCommonConfig(
        declare_parameter<std::string>("model_params." + name + "_onnx_path"), precision, "",
        workspace);
    };
    stream::TrtConfig config{load_config("map"), load_config("step"), load_config("decoder")};
    auto runtime = std::make_unique<stream::QCNetTRT>(config, spec, profile);
    RCLCPP_INFO(get_logger(), "Streaming inference with %d agent slots.", runtime->num_slots());
    pipeline_ = std::make_unique<stream::Pipeline>(spec, params, std::move(runtime));
  } else {
    const tensorrt_common::TrtCommonConfig config(onnx_path, precision, engine_path, workspace);
    auto runtime = std::make_unique<snapshot::QCNetTRT>(config, spec, profile);
    pipeline_ = std::make_unique<snapshot::Pipeline>(spec, params, std::move(runtime));
  }

  if (declare_parameter<bool>("build_only", false)) {
    RCLCPP_INFO(get_logger(), "TensorRT engine file is built and exit.");
    rclcpp::shutdown();
    return;
  }

  objects_subscription_ = create_subscription<TrackedObjects>(
    "~/input/objects", rclcpp::QoS{1}, std::bind(&QCNetNode::on_objects, this, _1));
  map_subscription_ = create_subscription<LaneletMapBin>(
    "~/input/vector_map", rclcpp::QoS{1}.transient_local(),
    std::bind(&QCNetNode::on_map, this, _1));
  objects_publisher_ = create_publisher<PredictedObjects>("~/output/objects", rclcpp::QoS{1});

  stopwatch_ = std::make_unique<autoware_utils_system::StopWatch<std::chrono::milliseconds>>();
  stopwatch_->tic("cyclic_time");
  stopwatch_->tic("processing_time");
  debug_publisher_ = std::make_unique<autoware_utils_debug::DebugPublisher>(this, get_name());
}

void QCNetNode::on_map(const LaneletMapBin::ConstSharedPtr map_msg)
{
  pipeline_->set_map(autoware::experimental::lanelet2_utils::from_autoware_map_msgs(*map_msg));
}

void QCNetNode::on_objects(const TrackedObjects::ConstSharedPtr objects_msg)
{
  stopwatch_->toc("processing_time", true);

  const auto odometry_msg = odometry_subscription_.take_data();
  if (!odometry_msg) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000, "No ego odometry received yet; skipping.");
    return;
  }
  if (!pipeline_->has_map()) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "No lanelet map received yet.");
  }
  if (objects_msg->objects.empty()) {
    PredictedObjects empty;
    empty.header = objects_msg->header;
    objects_publisher_->publish(empty);
    return;
  }

  const auto result = pipeline_->run(*objects_msg, *odometry_msg);
  if (!result) {
    RCLCPP_ERROR_THROTTLE(
      get_logger(), *get_clock(), 5000, "QCNet inference failed: %s", result.error().c_str());
    return;
  }
  objects_publisher_->publish(result->objects);

  // ...publish processing time and the other debug information
  this->on_debug(result->stats);
}

void QCNetNode::on_debug(const PipelineStats & stats)
{
  if (stats.num_dropped_agents > 0) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "%zu agents beyond the maximum of profile.num_agents were dropped.",
      stats.num_dropped_agents);
  }
  if (stats.num_truncated_polygons > 0) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "%zu polygons have more points than the maximum of profile.num_points and were truncated.",
      stats.num_truncated_polygons);
  }
  RCLCPP_DEBUG(
    get_logger(), "agents=%d targets=%d polygons=%d points=%d", stats.num_agents, stats.num_targets,
    stats.num_polygons, stats.num_points);

  const auto cyclic_time_ms = stopwatch_->toc("cyclic_time", true);
  const auto processing_time_ms = stopwatch_->toc("processing_time", true);
  debug_publisher_->publish<autoware_internal_debug_msgs::msg::Float64Stamped>(
    "debug/cyclic_time_ms", cyclic_time_ms);
  debug_publisher_->publish<autoware_internal_debug_msgs::msg::Float64Stamped>(
    "debug/processing_time_ms", processing_time_ms);
}
}  // namespace autoware::qcnet

RCLCPP_COMPONENTS_REGISTER_NODE(autoware::qcnet::QCNetNode)
