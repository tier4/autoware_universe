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

#include "autoware/ml_planner/ml_planner_node.hpp"

#include "autoware/ml_planner/constants.hpp"
#include "autoware/ml_planner/dimensions.hpp"
#include "autoware/ml_planner/preprocessing/preprocessing_utils.hpp"
#include "autoware/ml_planner/utils/marker_utils.hpp"
#include "autoware/ml_planner/utils/model_metadata.hpp"
#include "autoware/ml_planner/utils/object_remap.hpp"
#include "autoware/ml_planner/utils/utils.hpp"
#include "autoware/ml_planner/utils/virtual_motion_experiment.hpp"

#include <autoware_utils_uuid/uuid_helper.hpp>
#include <rclcpp/duration.hpp>
#include <rclcpp/logging.hpp>
#include <xtensor/xview.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#ifndef ML_PLANNER_WEIGHT_MAJOR_VERSION
#error "ML_PLANNER_WEIGHT_MAJOR_VERSION must be defined by CMake"
#endif

namespace autoware::ml_planner
{
using diagnostic_msgs::msg::DiagnosticStatus;

namespace
{
// Ego velocity [m/s] written into the model input while the start service is enabled.
constexpr float start_service_ego_velocity_mps = 1.0F;
}  // namespace

MLPlanner::MLPlanner(const rclcpp::NodeOptions & options)
: Node("ml_planner", options), generator_uuid_(autoware_utils_uuid::generate_uuid())
{
  // Initialize the node
  pub_trajectory_ = this->create_publisher<Trajectory>("~/output/trajectory", 1);
  pub_trajectories_ = this->create_publisher<CandidateTrajectories>("~/output/trajectories", 1);
  pub_objects_ =
    this->create_publisher<PredictedObjects>("~/output/predicted_objects", rclcpp::QoS(1));
  pub_route_marker_ = this->create_publisher<MarkerArray>("~/debug/route_marker", 10);
  pub_lane_marker_ = this->create_publisher<MarkerArray>("~/debug/lane_marker", 10);
  pub_linestring_marker_ = this->create_publisher<MarkerArray>("~/debug/linestring_marker", 10);
  pub_turn_indicators_ =
    this->create_publisher<TurnIndicatorsCommand>("~/output/turn_indicators", 1);
  pub_traffic_signal_ = this->create_publisher<autoware_perception_msgs::msg::TrafficLightGroup>(
    "~/output/debug/traffic_signal", 1);
  debug_processing_time_detail_pub_ = this->create_publisher<autoware_utils::ProcessingTimeDetail>(
    "~/debug/processing_time_detail_ms", 1);
  debug_processing_time_pub_ =
    this->create_publisher<autoware_internal_debug_msgs::msg::Float64Stamped>(
      "~/debug/processing_time_ms", 1);
  time_keeper_ = std::make_shared<autoware_utils::TimeKeeper>(debug_processing_time_detail_pub_);
  pub_inference_time_ =
    this->create_publisher<std_msgs::msg::Float64>("~/debug/inference_time_ms", 1);
  pub_raw_trajectory_ =
    this->create_publisher<Trajectory>("~/debug/optimization/raw_trajectory", 1);
  pub_optimization_status_ =
    this->create_publisher<std_msgs::msg::Int32>("~/debug/optimization/solver_status", 1);
  pub_optimization_time_ =
    this->create_publisher<std_msgs::msg::Float64>("~/debug/optimization/solve_time_ms", 1);
  pub_avoidance_trajectory_ =
    this->create_publisher<Trajectory>("~/debug/road_border_avoidance/adjusted_trajectory", 1);
  pub_avoidance_shifted_count_ = this->create_publisher<std_msgs::msg::Int32>(
    "~/debug/road_border_avoidance/shifted_point_count", 1);
  pub_pre_stop_fixing_trajectory_ =
    this->create_publisher<Trajectory>("~/debug/stop_point_fixing/unfixed_trajectory", 1);
  pub_virtual_pose_ =
    this->create_publisher<geometry_msgs::msg::PoseStamped>("~/debug/virtual_pose/pose", 1);
  pub_virtual_pose_vehicle_marker_ =
    this->create_publisher<MarkerArray>("~/debug/virtual_pose/vehicle_marker", 1);

  set_up_params();
  vehicle_info_ = autoware::vehicle_info_utils::VehicleInfoUtils(*this).getVehicleInfo();
  RCLCPP_INFO_STREAM(
    get_logger(),
    "vehicle_info: wheel_base_m=" << vehicle_info_.wheel_base_m
                                  << ", front_overhang_m=" << vehicle_info_.front_overhang_m
                                  << ", rear_overhang_m=" << vehicle_info_.rear_overhang_m
                                  << ", left_overhang_m=" << vehicle_info_.left_overhang_m
                                  << ", right_overhang_m=" << vehicle_info_.right_overhang_m
                                  << ", wheel_tread_m=" << vehicle_info_.wheel_tread_m);

  // Create core instance
  core_ = std::make_unique<MLPlannerCore>(params_, vehicle_info_);

  planning_factor_interface_ =
    std::make_unique<autoware::planning_factor_interface::PlanningFactorInterface>(
      this, "ml_planner");

  diagnostics_inference_ = std::make_unique<DiagnosticsInterface>(this, "inference_status");
  try {
    load_model();
    if (params_.build_only) {
      RCLCPP_INFO(get_logger(), "Build only mode enabled. Exiting after loading model.");
      std::exit(EXIT_SUCCESS);
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR_STREAM(get_logger(), e.what() << ". Inference will be disabled.");
    if (params_.build_only) {
      RCLCPP_ERROR(get_logger(), "Build only mode: exiting due to model load failure.");
      std::exit(EXIT_FAILURE);
    }
  }

  timer_ = rclcpp::create_timer(
    this, get_clock(), rclcpp::Rate(params_.planning_frequency_hz).period(),
    std::bind(&MLPlanner::on_timer, this));

  sub_map_ = create_subscription<HADMapBin>(
    "~/input/vector_map", rclcpp::QoS{1}.transient_local(),
    std::bind(&MLPlanner::on_map, this, std::placeholders::_1));

  // Parameter Callback
  set_param_res_ = add_on_set_parameters_callback(
    std::bind(&MLPlanner::on_parameter, this, std::placeholders::_1));

  srv_start_ = this->create_service<std_srvs::srv::SetBool>(
    "~/service/start",
    std::bind(&MLPlanner::on_start_service, this, std::placeholders::_1, std::placeholders::_2));
}

void MLPlanner::on_start_service(
  const std_srvs::srv::SetBool::Request::SharedPtr request,
  const std_srvs::srv::SetBool::Response::SharedPtr response)
{
  start_velocity_override_enabled_ = request->data;
  RCLCPP_INFO(
    get_logger(), "Start service: ego velocity override %s",
    start_velocity_override_enabled_ ? "enabled (1 m/s)" : "disabled");
  response->success = true;
  response->message = start_velocity_override_enabled_ ? "ego velocity override enabled (1 m/s)"
                                                       : "ego velocity override disabled";
}

void MLPlanner::set_up_params()
{
  // node params
  params_.base_model_directory =
    this->declare_parameter<std::string>("model.base_model_directory", "");
  params_.onnx_model_filename =
    this->declare_parameter<std::string>("model.onnx_model_filename", "ml_planner_sampler.onnx");
  params_.backend = this->declare_parameter<std::string>("model.backend", "tensorrt");
  params_.trt_precision = this->declare_parameter<std::string>("model.precision", "fp32");
  params_.use_cuda_graph = this->declare_parameter<bool>("model.use_cuda_graph", true);
  params_.plugins_path = this->declare_parameter<std::string>("plugins_path", "");
  params_.build_only = this->declare_parameter<bool>("build_only", false);
  params_.planning_frequency_hz = this->declare_parameter<double>("planning_frequency_hz", 10.0);
  remap_unsupported_objects_to_pedestrian_ =
    this->declare_parameter<bool>("remap_unsupported_objects_to_pedestrian", false);
  params_.traffic_light_group_msg_timeout_seconds =
    this->declare_parameter<double>("traffic_light_group_msg_timeout_seconds", 0.2);
  params_.batch_size = this->declare_parameter<int>("batch_size", 1);
  params_.noise_scale_list = this->declare_parameter<std::vector<double>>("noise_scale", {1.0});

  // trajectory optimization params
  auto & opt = params_.trajectory_optimization;
  opt.enable = this->declare_parameter<bool>("trajectory_optimization.enable", false);
  opt.weight_longitudinal =
    this->declare_parameter<double>("trajectory_optimization.weight_longitudinal", 0.5);
  opt.weight_lateral =
    this->declare_parameter<double>("trajectory_optimization.weight_lateral", 0.5);
  opt.weight_yaw = this->declare_parameter<double>("trajectory_optimization.weight_yaw", 0.05);
  opt.weight_velocity =
    this->declare_parameter<double>("trajectory_optimization.weight_velocity", 0.01);
  opt.weight_steering_angle =
    this->declare_parameter<double>("trajectory_optimization.weight_steering_angle", 1.0);
  opt.weight_acceleration =
    this->declare_parameter<double>("trajectory_optimization.weight_acceleration", 0.0);
  opt.weight_jerk = this->declare_parameter<double>("trajectory_optimization.weight_jerk", 0.1);
  opt.weight_steering_rate =
    this->declare_parameter<double>("trajectory_optimization.weight_steering_rate", 10.0);
  opt.terminal_weight_scale =
    this->declare_parameter<double>("trajectory_optimization.terminal_weight_scale", 2.5);
  opt.goal.weight_longitudinal =
    this->declare_parameter<double>("trajectory_optimization.goal.weight_longitudinal", 5.0);
  opt.goal.weight_lateral =
    this->declare_parameter<double>("trajectory_optimization.goal.weight_lateral", 5.0);
  opt.goal.weight_yaw =
    this->declare_parameter<double>("trajectory_optimization.goal.weight_yaw", 0.5);
  opt.goal.weight_velocity =
    this->declare_parameter<double>("trajectory_optimization.goal.weight_velocity", 0.1);
  opt.goal.snap_distance_m =
    this->declare_parameter<double>("trajectory_optimization.goal.snap_distance_m", 1.0);
  opt.goal.unlatch_horizon_s =
    this->declare_parameter<double>("trajectory_optimization.goal.unlatch_horizon_s", 8.0);
  opt.goal.unlatch_min_speed_mps =
    this->declare_parameter<double>("trajectory_optimization.goal.unlatch_min_speed_mps", 3.0);
  opt.min_velocity_mps =
    this->declare_parameter<double>("trajectory_optimization.min_velocity_mps", 0.0);
  opt.max_velocity_mps =
    this->declare_parameter<double>("trajectory_optimization.max_velocity_mps", 30.0);
  opt.min_acceleration_mps2 =
    this->declare_parameter<double>("trajectory_optimization.min_acceleration_mps2", -4.0);
  opt.max_acceleration_mps2 =
    this->declare_parameter<double>("trajectory_optimization.max_acceleration_mps2", 3.0);
  opt.min_jerk_mps3 =
    this->declare_parameter<double>("trajectory_optimization.min_jerk_mps3", -5.0);
  opt.max_jerk_mps3 = this->declare_parameter<double>("trajectory_optimization.max_jerk_mps3", 5.0);
  opt.max_steering_rate_rps =
    this->declare_parameter<double>("trajectory_optimization.max_steering_rate_rps", 1.0);
  opt.steering_angle_margin_rad =
    this->declare_parameter<double>("trajectory_optimization.steering_angle_margin_rad", 0.0);
  opt.max_lateral_acceleration_mps2 =
    this->declare_parameter<double>("trajectory_optimization.max_lateral_acceleration_mps2", 3.0);
  opt.max_sqp_iterations =
    this->declare_parameter<int>("trajectory_optimization.max_sqp_iterations", 50);
  auto & temporal = opt.temporal_consistency;
  temporal.enable =
    this->declare_parameter<bool>("trajectory_optimization.temporal_consistency.enable", false);
  temporal.weight_longitudinal = this->declare_parameter<double>(
    "trajectory_optimization.temporal_consistency.weight_longitudinal", 0.4);
  temporal.weight_lateral = this->declare_parameter<double>(
    "trajectory_optimization.temporal_consistency.weight_lateral", 2.0);
  temporal.weight_yaw =
    this->declare_parameter<double>("trajectory_optimization.temporal_consistency.weight_yaw", 0.2);
  temporal.weight_velocity = this->declare_parameter<double>(
    "trajectory_optimization.temporal_consistency.weight_velocity", 0.4);
  temporal.decay_time_constant_s = this->declare_parameter<double>(
    "trajectory_optimization.temporal_consistency.decay_time_constant_s", 1.0);
  temporal.far_weight_ratio = this->declare_parameter<double>(
    "trajectory_optimization.temporal_consistency.far_weight_ratio", 0.05);
#ifndef AUTOWARE_ML_PLANNER_USE_ACADOS
  if (opt.enable) {
    RCLCPP_WARN(
      get_logger(),
      "trajectory_optimization.enable is true but this build has no acados support; "
      "trajectory optimization is disabled.");
    opt.enable = false;
  }
#endif

  // road border avoidance params
  auto & avoidance = params_.road_border_avoidance;
  avoidance.enable = this->declare_parameter<bool>("road_border_avoidance.enable", false);
  avoidance.start_time_s =
    this->declare_parameter<double>("road_border_avoidance.start_time_s", 0.0);
  avoidance.footprint_margin_m =
    this->declare_parameter<double>("road_border_avoidance.footprint_margin_m", 0.2);
  avoidance.search_radius_m =
    this->declare_parameter<double>("road_border_avoidance.search_radius_m", 120.0);
  avoidance.shift_step_m =
    this->declare_parameter<double>("road_border_avoidance.shift_step_m", 0.1);
  avoidance.max_lateral_shift_m =
    this->declare_parameter<double>("road_border_avoidance.max_lateral_shift_m", 1.5);
  avoidance.propagate_shift =
    this->declare_parameter<bool>("road_border_avoidance.propagate_shift", true);

  // stop point fixing params
  auto & stop_fixing = params_.stop_point_fixing;
  stop_fixing.enable = this->declare_parameter<bool>("stop_point_fixing.enable", false);
  stop_fixing.velocity_threshold_mps =
    this->declare_parameter<double>("stop_point_fixing.velocity_threshold_mps", 0.3);
  stop_fixing.min_deceleration_duration_sec =
    this->declare_parameter<double>("stop_point_fixing.min_deceleration_duration_sec", 1.0);

  params_.turn_indicator_hold_duration_sec =
    this->declare_parameter<double>("turn_indicator_hold_duration_sec", 0.0);
  // virtual pose params
  auto & virtual_pose = params_.virtual_pose;
  virtual_pose.enable = this->declare_parameter<bool>("virtual_pose.enable", false);
  virtual_pose.max_longitudinal_error_m =
    this->declare_parameter<double>("virtual_pose.max_longitudinal_error_m", 5.0);
  virtual_pose.max_lateral_error_m =
    this->declare_parameter<double>("virtual_pose.max_lateral_error_m", 3.0);
  virtual_pose.max_yaw_error_deg =
    this->declare_parameter<double>("virtual_pose.max_yaw_error_deg", 20.0);
  virtual_pose.hold_max_speed_mps =
    this->declare_parameter<double>("virtual_pose.hold_max_speed_mps", 0.1);
  virtual_pose.hold_position_tolerance_m =
    this->declare_parameter<double>("virtual_pose.hold_position_tolerance_m", 0.2);
  virtual_pose.hold_yaw_tolerance_deg =
    this->declare_parameter<double>("virtual_pose.hold_yaw_tolerance_deg", 0.5);

  // planning factor params
  planning_factor_params_.enable_stop =
    this->declare_parameter<bool>("planning_factor.enable_stop", false);
  planning_factor_params_.enable_slowdown =
    this->declare_parameter<bool>("planning_factor.enable_slowdown", false);
  planning_factor_params_.detection_config.stop_velocity_threshold =
    this->declare_parameter<double>("planning_factor.stop_velocity_threshold", 0.1);
  planning_factor_params_.detection_config.stop_keep_duration_threshold =
    this->declare_parameter<double>("planning_factor.stop_keep_duration_threshold", 1.0);
  planning_factor_params_.detection_config.slowdown_accel_threshold =
    this->declare_parameter<double>("planning_factor.slowdown_accel_threshold", -0.3);

  // debug params
  debug_params_.publish_debug_map =
    this->declare_parameter<bool>("debug_params.publish_debug_map", false);
  debug_params_.publish_debug_route =
    this->declare_parameter<bool>("debug_params.publish_debug_route", true);
  debug_params_.publish_debug_linestrings =
    this->declare_parameter<bool>("debug_params.publish_debug_linestrings", true);
  // Keep the existing experiment GUI parameter contract. ML intervention is unsupported here.
  const double inference_steering_blend =
    this->declare_parameter<double>("virtual_pose.experiment.inference_steering_blend", 0.0);
  const double inference_yaw_rate_blend =
    this->declare_parameter<double>("virtual_pose.experiment.inference_yaw_rate_blend", 0.0);
  debug_params_.experiment_optimizer_steering_blend =
    this->declare_parameter<double>("virtual_pose.experiment.optimizer_steering_blend", 0.0);
  if (
    inference_steering_blend != 0.0 || inference_yaw_rate_blend != 0.0 ||
    !utils::motion_experiment::valid_blend(debug_params_.experiment_optimizer_steering_blend)) {
    throw std::invalid_argument(
      "optimizer-only experiment: inference blends must be zero; optimizer blend must be in [0, "
      "1]");
  }
}

void MLPlanner::fill_model_key_values()
{
  diagnostics_inference_->add_key_value("backend", params_.backend);
  diagnostics_inference_->add_key_value("model_loaded", core_->is_model_loaded());
  if (!params_.model_path.empty()) {
    diagnostics_inference_->add_key_value("onnx_model_path", params_.model_path);
  }
}

void MLPlanner::publish_inference_status(const int8_t level, const std::string & message)
{
  diagnostics_inference_->clear();
  fill_model_key_values();
  if (level > DiagnosticStatus::OK) {
    diagnostics_inference_->update_level_and_message(level, message);
  }
  diagnostics_inference_->publish(get_clock()->now());
}

void MLPlanner::load_model()
{
  publish_inference_status(DiagnosticStatus::WARN, "Loading model");
  core_->update_params(params_);

  const std::filesystem::path base_dir(params_.base_model_directory);
  params_.model_path = (base_dir / params_.onnx_model_filename).string();

  std::string sha256;
  try {
    // Verify the model against metadata.json before building the engine:
    // SHA-256 first, then the major version this node is built against.
    const auto metadata_path = utils::model_metadata_path(params_.model_path);
    const auto metadata = utils::load_model_metadata(metadata_path);
    sha256 = utils::verify_model_sha256(metadata, params_.model_path);
    RCLCPP_INFO_STREAM(
      get_logger(), "Model metadata (" << metadata_path << "):\n"
                                       << metadata.dump(2));
    utils::verify_model_major_version(metadata, ML_PLANNER_WEIGHT_MAJOR_VERSION);

    core_->load_model();
  } catch (const std::exception & e) {
    model_load_error_ = e.what();
    publish_inference_status(DiagnosticStatus::ERROR, *model_load_error_);
    throw;
  }
  model_load_error_.reset();
  publish_inference_status(DiagnosticStatus::OK);

  RCLCPP_INFO_STREAM(
    get_logger(), "Loaded model_path=" << params_.model_path << " (sha256=" << sha256 << ")");
}

SetParametersResult MLPlanner::on_parameter(const std::vector<rclcpp::Parameter> & parameters)
{
  using autoware_utils::update_param;
  MLPlannerParams new_params = params_;
  MLPlannerPlanningFactorParams new_planning_factor_params = planning_factor_params_;
  MLPlannerDebugParams new_debug_params = debug_params_;
  bool new_remap_unsupported_objects_to_pedestrian = remap_unsupported_objects_to_pedestrian_;
  bool requested_build_only = params_.build_only;

  update_param<std::string>(
    parameters, "model.base_model_directory", new_params.base_model_directory);
  update_param<std::string>(
    parameters, "model.onnx_model_filename", new_params.onnx_model_filename);
  update_param<std::string>(parameters, "model.backend", new_params.backend);
  update_param<std::string>(parameters, "model.precision", new_params.trt_precision);
  update_param<bool>(parameters, "model.use_cuda_graph", new_params.use_cuda_graph);
  update_param<std::string>(parameters, "plugins_path", new_params.plugins_path);
  update_param<bool>(parameters, "build_only", requested_build_only);
  update_param<double>(parameters, "planning_frequency_hz", new_params.planning_frequency_hz);
  update_param<bool>(
    parameters, "remap_unsupported_objects_to_pedestrian",
    new_remap_unsupported_objects_to_pedestrian);
  update_param<double>(
    parameters, "traffic_light_group_msg_timeout_seconds",
    new_params.traffic_light_group_msg_timeout_seconds);
  update_param<int>(parameters, "batch_size", new_params.batch_size);
  update_param<std::vector<double>>(parameters, "noise_scale", new_params.noise_scale_list);

  auto & opt = new_params.trajectory_optimization;
  update_param<bool>(parameters, "trajectory_optimization.enable", opt.enable);
  update_param<double>(
    parameters, "trajectory_optimization.weight_longitudinal", opt.weight_longitudinal);
  update_param<double>(parameters, "trajectory_optimization.weight_lateral", opt.weight_lateral);
  update_param<double>(parameters, "trajectory_optimization.weight_yaw", opt.weight_yaw);
  update_param<double>(parameters, "trajectory_optimization.weight_velocity", opt.weight_velocity);
  update_param<double>(
    parameters, "trajectory_optimization.weight_steering_angle", opt.weight_steering_angle);
  update_param<double>(
    parameters, "trajectory_optimization.weight_acceleration", opt.weight_acceleration);
  update_param<double>(parameters, "trajectory_optimization.weight_jerk", opt.weight_jerk);
  update_param<double>(
    parameters, "trajectory_optimization.weight_steering_rate", opt.weight_steering_rate);
  update_param<double>(
    parameters, "trajectory_optimization.terminal_weight_scale", opt.terminal_weight_scale);
  update_param<double>(
    parameters, "trajectory_optimization.goal.weight_longitudinal", opt.goal.weight_longitudinal);
  update_param<double>(
    parameters, "trajectory_optimization.goal.weight_lateral", opt.goal.weight_lateral);
  update_param<double>(parameters, "trajectory_optimization.goal.weight_yaw", opt.goal.weight_yaw);
  update_param<double>(
    parameters, "trajectory_optimization.goal.weight_velocity", opt.goal.weight_velocity);
  update_param<double>(
    parameters, "trajectory_optimization.goal.snap_distance_m", opt.goal.snap_distance_m);
  update_param<double>(
    parameters, "trajectory_optimization.goal.unlatch_horizon_s", opt.goal.unlatch_horizon_s);
  update_param<double>(
    parameters, "trajectory_optimization.goal.unlatch_min_speed_mps",
    opt.goal.unlatch_min_speed_mps);
  update_param<double>(
    parameters, "trajectory_optimization.min_velocity_mps", opt.min_velocity_mps);
  update_param<double>(
    parameters, "trajectory_optimization.max_velocity_mps", opt.max_velocity_mps);
  update_param<double>(
    parameters, "trajectory_optimization.min_acceleration_mps2", opt.min_acceleration_mps2);
  update_param<double>(
    parameters, "trajectory_optimization.max_acceleration_mps2", opt.max_acceleration_mps2);
  update_param<double>(parameters, "trajectory_optimization.min_jerk_mps3", opt.min_jerk_mps3);
  update_param<double>(parameters, "trajectory_optimization.max_jerk_mps3", opt.max_jerk_mps3);
  update_param<double>(
    parameters, "trajectory_optimization.max_steering_rate_rps", opt.max_steering_rate_rps);
  update_param<double>(
    parameters, "trajectory_optimization.steering_angle_margin_rad", opt.steering_angle_margin_rad);
  update_param<double>(
    parameters, "trajectory_optimization.max_lateral_acceleration_mps2",
    opt.max_lateral_acceleration_mps2);
  update_param<int>(
    parameters, "trajectory_optimization.max_sqp_iterations", opt.max_sqp_iterations);
  auto & temporal = opt.temporal_consistency;
  update_param<bool>(
    parameters, "trajectory_optimization.temporal_consistency.enable", temporal.enable);
  update_param<double>(
    parameters, "trajectory_optimization.temporal_consistency.weight_longitudinal",
    temporal.weight_longitudinal);
  update_param<double>(
    parameters, "trajectory_optimization.temporal_consistency.weight_lateral",
    temporal.weight_lateral);
  update_param<double>(
    parameters, "trajectory_optimization.temporal_consistency.weight_yaw", temporal.weight_yaw);
  update_param<double>(
    parameters, "trajectory_optimization.temporal_consistency.weight_velocity",
    temporal.weight_velocity);
  update_param<double>(
    parameters, "trajectory_optimization.temporal_consistency.decay_time_constant_s",
    temporal.decay_time_constant_s);
  update_param<double>(
    parameters, "trajectory_optimization.temporal_consistency.far_weight_ratio",
    temporal.far_weight_ratio);

  auto & avoidance = new_params.road_border_avoidance;
  update_param<bool>(parameters, "road_border_avoidance.enable", avoidance.enable);
  update_param<double>(parameters, "road_border_avoidance.start_time_s", avoidance.start_time_s);
  update_param<double>(
    parameters, "road_border_avoidance.footprint_margin_m", avoidance.footprint_margin_m);
  update_param<double>(
    parameters, "road_border_avoidance.search_radius_m", avoidance.search_radius_m);
  update_param<double>(parameters, "road_border_avoidance.shift_step_m", avoidance.shift_step_m);
  update_param<double>(
    parameters, "road_border_avoidance.max_lateral_shift_m", avoidance.max_lateral_shift_m);
  update_param<bool>(
    parameters, "road_border_avoidance.propagate_shift", avoidance.propagate_shift);

  auto & stop_fixing = new_params.stop_point_fixing;
  update_param<bool>(parameters, "stop_point_fixing.enable", stop_fixing.enable);
  update_param<double>(
    parameters, "stop_point_fixing.velocity_threshold_mps", stop_fixing.velocity_threshold_mps);
  update_param<double>(
    parameters, "stop_point_fixing.min_deceleration_duration_sec",
    stop_fixing.min_deceleration_duration_sec);

  update_param<double>(
    parameters, "turn_indicator_hold_duration_sec", new_params.turn_indicator_hold_duration_sec);
  auto & virtual_pose = new_params.virtual_pose;
  update_param<bool>(parameters, "virtual_pose.enable", virtual_pose.enable);
  update_param<double>(
    parameters, "virtual_pose.max_longitudinal_error_m", virtual_pose.max_longitudinal_error_m);
  update_param<double>(
    parameters, "virtual_pose.max_lateral_error_m", virtual_pose.max_lateral_error_m);
  update_param<double>(
    parameters, "virtual_pose.max_yaw_error_deg", virtual_pose.max_yaw_error_deg);
  update_param<double>(
    parameters, "virtual_pose.hold_max_speed_mps", virtual_pose.hold_max_speed_mps);
  update_param<double>(
    parameters, "virtual_pose.hold_position_tolerance_m", virtual_pose.hold_position_tolerance_m);
  update_param<double>(
    parameters, "virtual_pose.hold_yaw_tolerance_deg", virtual_pose.hold_yaw_tolerance_deg);

  update_param<bool>(
    parameters, "planning_factor.enable_stop", new_planning_factor_params.enable_stop);
  update_param<bool>(
    parameters, "planning_factor.enable_slowdown", new_planning_factor_params.enable_slowdown);
  update_param<double>(
    parameters, "planning_factor.stop_velocity_threshold",
    new_planning_factor_params.detection_config.stop_velocity_threshold);
  update_param<double>(
    parameters, "planning_factor.stop_keep_duration_threshold",
    new_planning_factor_params.detection_config.stop_keep_duration_threshold);
  update_param<double>(
    parameters, "planning_factor.slowdown_accel_threshold",
    new_planning_factor_params.detection_config.slowdown_accel_threshold);

  update_param<bool>(
    parameters, "debug_params.publish_debug_map", new_debug_params.publish_debug_map);
  update_param<bool>(
    parameters, "debug_params.publish_debug_route", new_debug_params.publish_debug_route);
  update_param<bool>(
    parameters, "debug_params.publish_debug_linestrings",
    new_debug_params.publish_debug_linestrings);
  double inference_steering_blend = 0.0;
  double inference_yaw_rate_blend = 0.0;
  update_param<double>(
    parameters, "virtual_pose.experiment.inference_steering_blend", inference_steering_blend);
  update_param<double>(
    parameters, "virtual_pose.experiment.inference_yaw_rate_blend", inference_yaw_rate_blend);
  update_param<double>(
    parameters, "virtual_pose.experiment.optimizer_steering_blend",
    new_debug_params.experiment_optimizer_steering_blend);

  auto failure = [](const std::string & reason) {
    SetParametersResult result;
    result.successful = false;
    result.reason = reason;
    return result;
  };
  if (
    inference_steering_blend != 0.0 || inference_yaw_rate_blend != 0.0 ||
    !utils::motion_experiment::valid_blend(new_debug_params.experiment_optimizer_steering_blend)) {
    return failure(
      "optimizer-only experiment: inference blends must be zero; optimizer blend must be in [0, "
      "1]");
  }
  if (requested_build_only != params_.build_only) {
    return failure("build_only is a startup-only parameter and cannot be changed at runtime");
  }
  if (new_params.trt_precision != "fp32" && new_params.trt_precision != "fp16") {
    return failure("model.precision must be either 'fp32' or 'fp16'");
  }
  const bool valid_backend = new_params.backend == "tensorrt"
#ifdef AUTOWARE_ML_PLANNER_USE_ONNXRUNTIME
                             || new_params.backend == "ort_cpu" ||
                             new_params.backend == "ort_cuda" ||
                             new_params.backend == "ort_tensorrt"
#endif
    ;
  if (!valid_backend) {
    std::string reason = "model.backend must be 'tensorrt'";
#ifdef AUTOWARE_ML_PLANNER_USE_ONNXRUNTIME
    reason += ", 'ort_cpu', 'ort_cuda', or 'ort_tensorrt'";
#else
    reason += "; ONNX Runtime support is not available in this build";
#endif
    return failure(reason);
  }
  if (
    new_params.batch_size < 1 || new_params.batch_size > 2 ||
    new_params.noise_scale_list.size() != static_cast<size_t>(new_params.batch_size)) {
    return failure(
      "batch_size must be 1 or 2 and noise_scale must contain exactly batch_size values");
  }
  if (new_params.planning_frequency_hz <= 0.0) {
    return failure("planning_frequency_hz must be greater than zero");
  }
  if (new_params.traffic_light_group_msg_timeout_seconds < 0.0) {
    return failure("traffic_light_group_msg_timeout_seconds must be non-negative");
  }
#ifndef AUTOWARE_ML_PLANNER_USE_ACADOS
  if (opt.enable) {
    return failure("trajectory optimization is not available in this build");
  }
#endif
  const std::array<double, 13> weights{
    opt.weight_longitudinal,
    opt.weight_lateral,
    opt.weight_yaw,
    opt.weight_velocity,
    opt.weight_steering_angle,
    opt.weight_acceleration,
    opt.weight_jerk,
    opt.weight_steering_rate,
    opt.terminal_weight_scale,
    opt.goal.weight_longitudinal,
    opt.goal.weight_lateral,
    opt.goal.weight_yaw,
    opt.goal.weight_velocity};
  if (std::any_of(weights.begin(), weights.end(), [](const double value) { return value < 0.0; })) {
    return failure("trajectory optimization weights must be non-negative");
  }
  if (opt.min_velocity_mps > opt.max_velocity_mps) {
    return failure("trajectory_optimization.min_velocity_mps must not exceed max_velocity_mps");
  }
  if (opt.goal.snap_distance_m < 0.0) {
    return failure("trajectory_optimization.goal.snap_distance_m must be non-negative");
  }
  if (opt.goal.unlatch_min_speed_mps < 0.0) {
    return failure("trajectory_optimization.goal.unlatch_min_speed_mps must be non-negative");
  }
  if (opt.min_acceleration_mps2 > opt.max_acceleration_mps2) {
    return failure(
      "trajectory_optimization.min_acceleration_mps2 must not exceed max_acceleration_mps2");
  }
  if (opt.min_jerk_mps3 > opt.max_jerk_mps3) {
    return failure("trajectory_optimization.min_jerk_mps3 must not exceed max_jerk_mps3");
  }
  if (
    opt.max_steering_rate_rps < 0.0 || opt.max_lateral_acceleration_mps2 < 0.0 ||
    opt.max_sqp_iterations < 1) {
    return failure("trajectory optimization limits and max_sqp_iterations must be positive");
  }
  if (
    opt.steering_angle_margin_rad < 0.0 ||
    opt.steering_angle_margin_rad >= vehicle_info_.max_steer_angle_rad) {
    return failure(
      "trajectory_optimization.steering_angle_margin_rad must be non-negative and below the "
      "vehicle's max_steer_angle");
  }
  {
    const auto & temporal = opt.temporal_consistency;
    if (
      temporal.weight_longitudinal < 0.0 || temporal.weight_lateral < 0.0 ||
      temporal.weight_yaw < 0.0 || temporal.weight_velocity < 0.0) {
      return failure("temporal consistency weights must be non-negative");
    }
    if (temporal.far_weight_ratio < 0.0 || temporal.far_weight_ratio > 1.0) {
      return failure("temporal_consistency.far_weight_ratio must be within [0, 1]");
    }
  }
  if (
    avoidance.start_time_s < 0.0 || avoidance.footprint_margin_m < 0.0 ||
    avoidance.search_radius_m < 0.0 || avoidance.shift_step_m <= 0.0 ||
    avoidance.max_lateral_shift_m < 0.0) {
    return failure(
      "road border avoidance distances must be non-negative and shift_step_m positive");
  }
  if (stop_fixing.velocity_threshold_mps < 0.0 || stop_fixing.min_deceleration_duration_sec < 0.0) {
    return failure("stop point fixing thresholds must be non-negative");
  }
  if (new_params.turn_indicator_hold_duration_sec < 0.0) {
    return failure("turn_indicator_hold_duration_sec must be non-negative");
  }
  if (
    virtual_pose.max_longitudinal_error_m < 0.0 || virtual_pose.max_lateral_error_m < 0.0 ||
    virtual_pose.max_yaw_error_deg < 0.0 || virtual_pose.hold_max_speed_mps < 0.0 ||
    virtual_pose.hold_position_tolerance_m < 0.0 || virtual_pose.hold_yaw_tolerance_deg < 0.0) {
    return failure("virtual pose reset limits and hold tolerances must be non-negative");
  }

  const bool reload_model = new_params.base_model_directory != params_.base_model_directory ||
                            new_params.onnx_model_filename != params_.onnx_model_filename ||
                            new_params.plugins_path != params_.plugins_path ||
                            new_params.batch_size != params_.batch_size ||
                            new_params.backend != params_.backend ||
                            new_params.trt_precision != params_.trt_precision ||
                            new_params.use_cuda_graph != params_.use_cuda_graph;
  const bool recreate_timer = new_params.planning_frequency_hz != params_.planning_frequency_hz;
  const MLPlannerParams old_params = params_;
  const MLPlannerPlanningFactorParams old_planning_factor_params = planning_factor_params_;
  const MLPlannerDebugParams old_debug_params = debug_params_;
  const bool old_remap_unsupported_objects_to_pedestrian = remap_unsupported_objects_to_pedestrian_;

  try {
    core_->update_params(new_params);
    params_ = new_params;
    planning_factor_params_ = new_planning_factor_params;
    debug_params_ = new_debug_params;
    remap_unsupported_objects_to_pedestrian_ = new_remap_unsupported_objects_to_pedestrian;
    if (reload_model) {
      load_model();
    }
    if (recreate_timer) {
      timer_ = rclcpp::create_timer(
        this, get_clock(), rclcpp::Rate(params_.planning_frequency_hz).period(),
        std::bind(&MLPlanner::on_timer, this));
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR_STREAM(get_logger(), e.what() << ". Failed to update parameters.");
    try {
      core_->update_params(old_params);
      params_ = old_params;
      planning_factor_params_ = old_planning_factor_params;
      debug_params_ = old_debug_params;
      remap_unsupported_objects_to_pedestrian_ = old_remap_unsupported_objects_to_pedestrian;
      if (reload_model) {
        load_model();
      }
    } catch (const std::exception & rollback_error) {
      RCLCPP_ERROR_STREAM(
        get_logger(),
        "Failed to restore parameters after update failure: " << rollback_error.what());
    }
    return failure(e.what());
  }

  SetParametersResult result;
  result.successful = true;
  result.reason = "success";
  return result;
}

void MLPlanner::publish_first_traffic_light_on_route() const
{
  const auto msg = core_->get_first_traffic_light_on_route();
  pub_traffic_signal_->publish(msg);
}

void MLPlanner::publish_debug_markers(
  const TensorMap & input_data_map, const Eigen::Matrix4d & ego_to_map_transform,
  const rclcpp::Time & timestamp) const
{
  if (debug_params_.publish_debug_route) {
    auto lifetime = rclcpp::Duration::from_seconds(0.2);
    // All waypoints of one batch entry as one polyline
    auto route_markers = utils::create_map_polyline_marker(
      ego_to_map_transform, input_data_map.at("route_waypoints"),
      {1, 1, NUM_ROUTE_WAYPOINTS, ROUTE_WAYPOINTS_SHAPE[2]}, timestamp, lifetime,
      {0.8f, 0.8f, 0.8f, 0.8f}, "route_waypoints", "map");
    pub_route_marker_->publish(route_markers);
  }

  if (debug_params_.publish_debug_map) {
    auto lifetime = rclcpp::Duration::from_seconds(0.2);
    auto lane_markers = utils::create_lane_marker(
      ego_to_map_transform, input_data_map.at("lanes"),
      std::vector<int64_t>(LANES_SHAPE.begin(), LANES_SHAPE.end()), timestamp, lifetime,
      {0.1, 0.1, 0.7, 0.8}, "map");
    pub_lane_marker_->publish(lane_markers);
  }

  if (debug_params_.publish_debug_linestrings) {
    auto lifetime = rclcpp::Duration::from_seconds(0.2);
    auto map_markers = utils::create_map_polyline_marker(
      ego_to_map_transform, input_data_map.at("stop_lines"),
      std::vector<int64_t>(STOP_LINES_SHAPE.begin(), STOP_LINES_SHAPE.end()), timestamp, lifetime,
      {1.0f, 0.65f, 0.0f, 0.8f}, "stop_line", "map");
    auto road_border_markers = utils::create_map_polyline_marker(
      ego_to_map_transform, input_data_map.at("road_borders"),
      std::vector<int64_t>(ROAD_BORDERS_SHAPE.begin(), ROAD_BORDERS_SHAPE.end()), timestamp,
      lifetime, {0.8f, 0.0f, 0.2f, 0.8f}, "road_border", "map");
    map_markers.markers.insert(
      map_markers.markers.end(), road_border_markers.markers.begin(),
      road_border_markers.markers.end());
    pub_linestring_marker_->publish(map_markers);
  }

  if (params_.virtual_pose.enable) {
    // Red at the virtual pose while it applies, yellow on the vehicle while it waits for Autoware
    // to drive (manual mode, an override).
    const bool active = core_->virtual_pose_active();
    if (active) {
      geometry_msgs::msg::PoseStamped virtual_pose;
      virtual_pose.header.stamp = timestamp;
      virtual_pose.header.frame_id = "map";
      virtual_pose.pose = core_->ego_pose();
      pub_virtual_pose_->publish(virtual_pose);
    }
    MarkerArray vehicle_marker;
    vehicle_marker.markers.push_back(utils::create_vehicle_marker(
      core_->ego_pose(), vehicle_info_, vehicle_mesh_, timestamp,
      rclcpp::Duration::from_seconds(0.2),
      active ? std::array<float, 4>{1.0f, 0.1f, 0.1f, 0.4f}
             : std::array<float, 4>{1.0f, 0.9f, 0.1f, 0.4f},
      "virtual_pose_vehicle"));
    pub_virtual_pose_vehicle_marker_->publish(vehicle_marker);
  }
}

void MLPlanner::on_timer()
{
  // Timer callback function
  autoware_utils_debug::ScopedTimeTrack st(__func__, *time_keeper_);
  stop_watch_ptr_ = std::make_unique<autoware_utils_system::StopWatch<std::chrono::milliseconds>>();
  stop_watch_ptr_->tic("processing_time");

  const rclcpp::Time current_time(get_clock()->now());

  diagnostics_inference_->clear();
  fill_model_key_values();

  if (!core_->is_model_loaded()) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *this->get_clock(), constants::LOG_THROTTLE_INTERVAL_MS,
      "Model not loaded. Inference is disabled. Check model.* parameters.");
    diagnostics_inference_->update_level_and_message(
      DiagnosticStatus::ERROR, model_load_error_.value_or("Model not loaded"));
    diagnostics_inference_->publish(current_time);
    return;
  }

  if (!core_->is_map_loaded()) {
    RCLCPP_INFO_THROTTLE(
      get_logger(), *this->get_clock(), constants::LOG_THROTTLE_INTERVAL_MS,
      "Waiting for map data...");
    diagnostics_inference_->update_level_and_message(DiagnosticStatus::WARN, "Map data not loaded");
    diagnostics_inference_->publish(current_time);
    return;
  }

  // Take data from subscribers
  auto objects = sub_tracked_objects_.take_data();
  if (remap_unsupported_objects_to_pedestrian_) {
    // Rewrite here, before the messages reach the core buffers, so that the preprocessing
    // pipeline sees ordinary PEDESTRIAN objects and needs no knowledge of this feature.
    objects = utils::remap_unsupported_objects_to_pedestrian(objects);
  }
  auto ego_kinematic_state = sub_current_odometry_.take_data();
  auto traffic_signals = sub_traffic_signals_.take_data();
  auto temp_route_ptr = route_subscriber_.take_data();
  auto turn_indicators_ptr = sub_turn_indicators_.take_data();
  auto steering_reports = sub_steering_.take_data();
  auto acceleration_ptr = sub_acceleration_.take_data();
  if (const auto control_mode_ptr = sub_control_mode_.take_data()) {
    control_mode_ = control_mode_ptr->mode;
  }
  if (const auto robot_description = sub_robot_description_.take_data()) {
    vehicle_mesh_ = utils::find_link_mesh(robot_description->data, "base_link");
  }
  if (params_.virtual_pose.enable && !control_mode_) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *this->get_clock(), constants::LOG_THROTTLE_INTERVAL_MS,
      "Control mode is not available: the virtual pose stays on the vehicle");
  }
  core_->set_autoware_in_control(control_mode_ == ControlModeReport::AUTONOMOUS);

  if (traffic_signals.empty()) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), constants::LOG_THROTTLE_INTERVAL_MS,
      "no traffic signal received. traffic light info will not be updated");
  }

  auto buffer_result = core_->update_buffer(
    ego_kinematic_state, objects, traffic_signals, turn_indicators_ptr, steering_reports,
    temp_route_ptr);
  if (!buffer_result) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *this->get_clock(), constants::LOG_THROTTLE_INTERVAL_MS,
      "Failed to update input buffers: %s", buffer_result.error().c_str());
    diagnostics_inference_->update_level_and_message(DiagnosticStatus::WARN, buffer_result.error());
    diagnostics_inference_->publish(current_time);
    return;
  }

  auto input_data_result = core_->create_input_data(buffer_result.value());
  if (!input_data_result) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *this->get_clock(), constants::LOG_THROTTLE_INTERVAL_MS,
      "Failed to create input data: %s", input_data_result.error().c_str());
    diagnostics_inference_->update_level_and_message(
      DiagnosticStatus::WARN, input_data_result.error());
    diagnostics_inference_->publish(current_time);
    return;
  }
  TensorMap input_data_map = std::move(input_data_result.value());
  const rclcpp::Time frame_time = core_->frame_time();

  if (start_velocity_override_enabled_) {
    auto & ego_agent_past = input_data_map.at("ego_agent_past");
    // The last history timestep holds the current measured ego velocity. Once the vehicle has
    // actually reached the overridden velocity the override is no longer needed, so stop it
    // automatically instead of waiting for the service to be called with false.
    const auto latest_timestep_idx = static_cast<std::size_t>(ego_agent_past.shape(1)) - 1;
    const float measured_ego_velocity_mps =
      ego_agent_past(0, latest_timestep_idx, EGO_AGENT_PAST_IDX_VELOCITY);
    if (measured_ego_velocity_mps >= start_service_ego_velocity_mps) {
      start_velocity_override_enabled_ = false;
      RCLCPP_INFO(
        get_logger(),
        "Start service: ego velocity override disabled automatically (measured %.2f m/s reached "
        "%.2f m/s)",
        measured_ego_velocity_mps, start_service_ego_velocity_mps);
    } else {
      // Make the model plan as if the vehicle were already moving: overwrite every ego
      // velocity entry of the input (all history timesteps, all batches) with 1 m/s.
      xt::view(ego_agent_past, xt::all(), xt::all(), EGO_AGENT_PAST_IDX_VELOCITY) =
        start_service_ego_velocity_mps;
    }
  }

  const Eigen::Matrix4d ego_to_map_transform = utils::pose_to_matrix4d(core_->ego_pose());
  publish_debug_markers(input_data_map, ego_to_map_transform, frame_time);

  publish_first_traffic_light_on_route();

  // Calculate and record metrics for diagnostics using core
  diagnostics_inference_->add_key_value(
    "valid_lane_count", core_->count_valid_elements(input_data_map, "lanes"));
  diagnostics_inference_->add_key_value(
    "valid_route_count", core_->count_valid_elements(input_data_map, "route_waypoints"));
  diagnostics_inference_->add_key_value(
    "valid_intersection_area_count",
    core_->count_valid_elements(input_data_map, "intersection_area"));
  diagnostics_inference_->add_key_value(
    "valid_stop_line_count", core_->count_valid_elements(input_data_map, "stop_lines"));
  diagnostics_inference_->add_key_value(
    "valid_road_border_count", core_->count_valid_elements(input_data_map, "road_borders"));
  diagnostics_inference_->add_key_value(
    "valid_neighbor_count", core_->count_valid_elements(input_data_map, "neighbor_agents_past"));

  // normalization of data
  preprocess::normalize_input_data(input_data_map);
  if (!utils::check_input_map(input_data_map)) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *this->get_clock(), constants::LOG_THROTTLE_INTERVAL_MS,
      "Input data contains invalid values");
    diagnostics_inference_->update_level_and_message(
      DiagnosticStatus::WARN, "Input data contains invalid values");
    diagnostics_inference_->publish(current_time);
    return;
  }

  // Run inference using core
  auto inference_result = core_->run_inference(input_data_map);

  if (!inference_result) {
    RCLCPP_WARN_STREAM_THROTTLE(
      get_logger(), *this->get_clock(), constants::LOG_THROTTLE_INTERVAL_MS,
      "Inference failed: " << inference_result.error());
    diagnostics_inference_->update_level_and_message(
      DiagnosticStatus::ERROR, inference_result.error());
    diagnostics_inference_->publish(frame_time);
    return;
  }

  std_msgs::msg::Float64 inference_time_msg;
  inference_time_msg.data = inference_result->inference_time_ms;
  pub_inference_time_->publish(inference_time_msg);

  double current_steering_angle_rad = core_->current_steering_angle();
  // Optimizer-only intervention, AFTER inference. No changes to any input tensor.
  // With blend == 0 the original steering acquisition and output call are preserved.
  if (
    debug_params_.experiment_optimizer_steering_blend > 0.0 && core_->virtual_pose_active() &&
    params_.trajectory_optimization.enable) {
    const auto & ego = input_data_map.at("ego_agent_past");
    const auto & history = buffer_result.value().ego_history;
    const double measured = current_steering_angle_rad;
    utils::motion_experiment::Estimate estimate;
    // Normalization scales XY only; the yaw sin/cos columns are unchanged.
    // Use the newest odometry speed, NOT the start service's overwritten tensor speed.
    if (
      ego.dimension() == 3 && ego.shape(0) > 0 && ego.shape(1) >= 3 &&
      ego.shape(2) >= static_cast<size_t>(EGO_HISTORY_DIM) && !history.empty()) {
      const size_t hi = ego.shape(1) - 1;
      const size_t lo = hi - 2;
      const double yaw_lo =
        std::atan2(ego(0, lo, EGO_AGENT_PAST_IDX_SIN), ego(0, lo, EGO_AGENT_PAST_IDX_COS));
      const double yaw_hi =
        std::atan2(ego(0, hi, EGO_AGENT_PAST_IDX_SIN), ego(0, hi, EGO_AGENT_PAST_IDX_COS));
      const double speed = static_cast<float>(history.back().twist.twist.linear.x);
      estimate = utils::motion_experiment::estimate(
        yaw_lo, yaw_hi, (hi - lo) * constants::PREDICTION_TIME_STEP_S, speed,
        vehicle_info_.wheel_base_m, vehicle_info_.max_steer_angle_rad,
        constants::MOVING_VELOCITY_THRESHOLD_MPS);
      if (estimate.steering_valid && std::isfinite(measured)) {
        current_steering_angle_rad = utils::motion_experiment::blend(
          measured, estimate.steering, debug_params_.experiment_optimizer_steering_blend);
      }
    }
    diagnostics_inference_->add_key_value("vp_exp_optimizer_only", 1);
    diagnostics_inference_->add_key_value("vp_exp_active", 1);
    diagnostics_inference_->add_key_value("vp_exp_inference_steering_blend", 0.0);
    diagnostics_inference_->add_key_value("vp_exp_inference_yaw_rate_blend", 0.0);
    diagnostics_inference_->add_key_value(
      "vp_exp_optimizer_steering_blend", debug_params_.experiment_optimizer_steering_blend);
    diagnostics_inference_->add_key_value("vp_exp_measured_optimizer_steering", measured);
    diagnostics_inference_->add_key_value(
      "vp_exp_estimated_steering_valid", estimate.steering_valid ? 1 : 0);
    if (estimate.steering_valid) {
      diagnostics_inference_->add_key_value("vp_exp_estimated_steering", estimate.steering);
    }
    diagnostics_inference_->add_key_value("vp_exp_optimizer_steering", current_steering_angle_rad);
  }
  const double current_acceleration_mps2 =
    acceleration_ptr ? acceleration_ptr->accel.accel.linear.x : 0.0;

  PlannerOutput planner_output;
  try {
    planner_output = core_->create_planner_output(
      *inference_result, frame_time, generator_uuid_, current_steering_angle_rad,
      current_acceleration_mps2);
  } catch (const std::exception & e) {
    RCLCPP_ERROR_STREAM(get_logger(), "Postprocessing failed: " << e.what());
    diagnostics_inference_->update_level_and_message(DiagnosticStatus::ERROR, e.what());
    diagnostics_inference_->publish(frame_time);
    return;
  }

  // The trajectory is only published when the optimization produced one. A failed cycle is
  // skipped rather than falling back to the raw model output, which the optimization never
  // validated and which carries no velocity profile consistent with the ego state. The next
  // cycle is expected to recover, so this is a skip and not an escalation.
  if (planner_output.trajectory) {
    pub_trajectory_->publish(*planner_output.trajectory);
  }
  if (!planner_output.candidate_trajectories.candidate_trajectories.empty()) {
    pub_trajectories_->publish(planner_output.candidate_trajectories);
  }
  // Perception output and the turn indicator command do not come from the optimization, so
  // they are published either way.
  pub_objects_->publish(planner_output.predicted_objects);
  pub_turn_indicators_->publish(planner_output.turn_indicators_command);

  const auto & avoidance_debug = planner_output.avoidance_debug;
  if (avoidance_debug.active) {
    if (planner_output.avoidance_adjusted_trajectory) {
      pub_avoidance_trajectory_->publish(*planner_output.avoidance_adjusted_trajectory);
    }
    std_msgs::msg::Int32 shifted_count_msg;
    shifted_count_msg.data = avoidance_debug.shifted_points + avoidance_debug.unresolved_points;
    pub_avoidance_shifted_count_->publish(shifted_count_msg);
    if (avoidance_debug.unresolved_points > 0) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *this->get_clock(), constants::LOG_THROTTLE_INTERVAL_MS,
        "Road border avoidance could not clear %d trajectory points within the maximum "
        "lateral shift.",
        avoidance_debug.unresolved_points);
    }
  }

  const auto & optimization_debug = planner_output.optimization_debug;
  if (optimization_debug.attempted || avoidance_debug.active) {
    if (planner_output.raw_trajectory) {
      pub_raw_trajectory_->publish(*planner_output.raw_trajectory);
    }
  }
  if (planner_output.pre_stop_fixing_trajectory) {
    pub_pre_stop_fixing_trajectory_->publish(*planner_output.pre_stop_fixing_trajectory);
  }
  if (optimization_debug.attempted) {
    std_msgs::msg::Int32 status_msg;
    status_msg.data = optimization_debug.solver_status;
    pub_optimization_status_->publish(status_msg);
    std_msgs::msg::Float64 solve_time_msg;
    solve_time_msg.data = optimization_debug.solve_time_ms;
    pub_optimization_time_->publish(solve_time_msg);
    if (!optimization_debug.optimized) {
      // status 0 with no solution means the solve never ran - the model output was too
      // short to build the horizon from - which is a different problem from a solver that
      // ran and failed. Either way the cycle is skipped.
      if (optimization_debug.solver_status == 0) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *this->get_clock(), constants::LOG_THROTTLE_INTERVAL_MS,
          "Trajectory optimization did not run (model output too short); skipping this "
          "cycle.");
      } else {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *this->get_clock(), constants::LOG_THROTTLE_INTERVAL_MS,
          "Trajectory optimization failed (acados status %d); skipping this cycle.",
          optimization_debug.solver_status);
      }
      // WARN, not ERROR: a skipped cycle is expected to be recovered by the next one, so it
      // should be visible without escalating into an MRM.
      diagnostics_inference_->update_level_and_message(
        DiagnosticStatus::WARN, "Trajectory optimization failed, cycle skipped");
    }
  }

  if (planner_output.trajectory) {
    publish_planning_factor(*planner_output.trajectory);
  }

  // Publish diagnostics
  diagnostics_inference_->publish(frame_time);
  autoware_internal_debug_msgs::msg::Float64Stamped processing_time_msg;
  processing_time_msg.stamp = get_clock()->now();
  processing_time_msg.data = stop_watch_ptr_->toc("processing_time", true);
  debug_processing_time_pub_->publish(processing_time_msg);
}

void MLPlanner::publish_planning_factor(const Trajectory & trajectory)
{
  const auto & points = trajectory.points;
  const auto detection_result =
    detect_planning_factors(points, planning_factor_params_.detection_config);

  if (planning_factor_params_.enable_stop && detection_result.stop) {
    const auto & stop = *detection_result.stop;
    planning_factor_interface_->add(
      points, stop.ego_pose, stop.stop_pose, PlanningFactor::STOP,
      autoware_internal_planning_msgs::msg::SafetyFactorArray{});
  }

  if (planning_factor_params_.enable_slowdown && detection_result.slowdown) {
    const auto & slowdown = *detection_result.slowdown;
    planning_factor_interface_->add(
      points, slowdown.ego_pose, slowdown.start_pose, slowdown.end_pose, PlanningFactor::SLOW_DOWN,
      autoware_internal_planning_msgs::msg::SafetyFactorArray{}, true, slowdown.start_velocity,
      slowdown.end_velocity);
  }

  planning_factor_interface_->publish();
}

void MLPlanner::on_map(const HADMapBin::ConstSharedPtr map_msg)
{
  lanelet_map_ptr_ = autoware::experimental::lanelet2_utils::from_autoware_map_msgs(*map_msg);
  core_->set_map(lanelet_map_ptr_);
}

}  // namespace autoware::ml_planner
#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(autoware::ml_planner::MLPlanner)
