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

#include "autoware/trajectory_validator/filters/traffic_rule/traffic_light_filter.hpp"

#include <autoware/motion_utils/distance/distance.hpp>
#include <autoware/traffic_light_utils/traffic_light_utils.hpp>

#include <autoware_internal_planning_msgs/msg/control_point.hpp>
#include <autoware_internal_planning_msgs/msg/planning_factor.hpp>

#include <algorithm>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace
{
std::string get_signal_label(
  const autoware_perception_msgs::msg::TrafficLightGroup & signal,
  const validator::Params::TrafficLight & params)
{
  const bool is_red = autoware::traffic_light_utils::hasTrafficLightShapeAndColor(
    signal.elements, autoware_perception_msgs::msg::TrafficLightElement::CIRCLE,
    autoware_perception_msgs::msg::TrafficLightElement::RED);
  const bool is_amber = autoware::traffic_light_utils::hasTrafficLightShapeAndColor(
    signal.elements, autoware_perception_msgs::msg::TrafficLightElement::CIRCLE,
    autoware_perception_msgs::msg::TrafficLightElement::AMBER);
  const bool is_unknown = autoware::traffic_light_utils::hasTrafficLightColor(
    signal.elements, autoware_perception_msgs::msg::TrafficLightElement::UNKNOWN);

  if (is_red) return "red";
  if (is_amber) {
    if (params.treat_amber_light_as_red_light) return "amber as red";
    return "amber";
  }
  if (is_unknown && params.treat_unknown_light_as_red_light) return "unknown as red";
  return "unknown";
}

std::optional<std::string> is_invalid_input(
  const autoware::trajectory_validator::FilterContext & context,
  const std::shared_ptr<autoware::vehicle_info_utils::VehicleInfo> & vehicle_info)
{
  if (!context.lanelet_map) {
    return "Lanelet map is not available in the context.";
  }

  if (!context.route) {
    return "Route is not available in the context.";
  }

  if (!vehicle_info) {
    return "Vehicle info is not set.";
  }

  if (!context.traffic_light_signals) {
    return "Traffic light signals are not available in the context.";
  }

  if (!context.odometry || !context.acceleration) {
    return "Odometry or acceleration is not available in the context.";
  }

  return std::nullopt;
}

autoware::traffic_light_compliance_checker::Parameters to_checker_params(
  const validator::Params::TrafficLight & params)
{
  autoware::traffic_light_compliance_checker::Parameters p{};
  p.deceleration_limit = params.amber_rejection.can_stop_decel;
  p.jerk_limit = params.amber_rejection.can_stop_jerk;
  p.delay_response_time = params.stopping_params.delay_response_time;
  p.crossing_time_limit = params.amber_rejection.crossing_time_limit;
  p.treat_amber_light_as_red_light = params.treat_amber_light_as_red_light;
  p.treat_unknown_light_as_red_light = params.treat_unknown_light_as_red_light;
  p.enable_arrow_aware_amber_passing = params.enable_arrow_aware_amber_passing;
  p.stop_overshoot_margin = params.stop_overshoot_margin;
  p.allow_if_cannot_stop_distance = params.allow_if_cannot_stop_distance;
  p.min_lookahead_distance = params.min_lookahead_distance;
  p.status_tracker_parameters.stable_duration_threshold_red = params.stable_duration_threshold_red;
  p.status_tracker_parameters.stable_duration_threshold_amber =
    params.stable_duration_threshold_amber;
  p.status_tracker_parameters.stable_duration_threshold_unknown =
    params.stable_duration_threshold_unknown;
  p.ego_stopped_velocity_threshold = params.ego_stopped_velocity_threshold;
  p.checked_trajectory_length.deceleration_limit = params.stopping_params.nominal_decel;
  p.checked_trajectory_length.jerk_limit = params.stopping_params.nominal_jerk;
  p.amber_rejection.hysteresis_duration = params.amber_rejection.hysteresis_duration;
  p.amber_rejection.reject_if_stop_detected = params.amber_rejection.reject_if_stop_detected;
  return p;
}
}  // namespace

namespace autoware::trajectory_validator::plugin::traffic_rule
{

TrafficLightFilter::TrafficLightFilter() : ValidatorInterface("traffic_light_filter")
{
}

void TrafficLightFilter::update_parameters(const validator::Params & params)
{
  params_ = params.traffic_light;
  if (checker_) {
    checker_->update_parameters(to_checker_params(params_));
  }
}

void TrafficLightFilter::set_vehicle_info(const VehicleInfo & vehicle_info)
{
  ValidatorInterface::set_vehicle_info(vehicle_info);
  checker_ = std::make_unique<traffic_light_compliance_checker::TrafficLightComplianceChecker>(
    to_checker_params(params_), vehicle_info);
}

TrafficLightFilter::result_t TrafficLightFilter::is_feasible(
  const CandidateTrajectory & candidate_trajectory, const FilterContext & context)
{
  const auto & traj_points = candidate_trajectory.points;
  if (const auto has_invalid_input = is_invalid_input(context, vehicle_info_ptr_)) {
    return tl::make_unexpected(*has_invalid_input);
  }

  if (!checker_) {
    return tl::make_unexpected("Compliance checker is not initialized.");
  }

  const auto current_time = rclcpp::Time(context.odometry->header.stamp);

  if (!last_frame_time_ || *last_frame_time_ != current_time) {
    aggregated_rejections_.clear();
    stopping_distance_ = StoppingDistance{};
    last_frame_time_ = current_time;
  }

  if (!stopping_distance_.nominal) {
    stopping_distance_.nominal = autoware::motion_utils::calculate_stop_distance(
      context.odometry->twist.twist.linear.x, context.acceleration->accel.accel.linear.x,
      params_.stopping_params.nominal_decel, params_.stopping_params.nominal_jerk,
      params_.stopping_params.delay_response_time);
  }

  if (!stopping_distance_.minimum) {
    stopping_distance_.minimum = autoware::motion_utils::calculate_stop_distance(
      context.odometry->twist.twist.linear.x, context.acceleration->accel.accel.linear.x,
      params_.stopping_params.decel_limit, params_.stopping_params.jerk_limit,
      params_.stopping_params.delay_response_time);
  }

  const traffic_light_compliance_checker::Inputs inputs{
    traj_points,
    context.lanelet_map,
    *context.route,
    *context.traffic_light_signals,
    current_time,
    context.odometry->twist.twist.linear.x,
    context.acceleration->accel.accel.linear.x};

  const auto result = checker_->check(inputs);
  if (!result) {
    return tl::make_unexpected(result.error());
  }

  bool is_crossing_red = false;
  bool is_crossing_amber = false;
  double red_arc_length_to_stop_line = std::numeric_limits<double>::max();
  double amber_arc_length_to_stop_line = std::numeric_limits<double>::max();

  for (const auto & violation : result->violations) {
    if (violation.type == traffic_light_compliance_checker::ViolationType::RED_LIGHT) {
      is_crossing_red = true;
      red_arc_length_to_stop_line =
        std::min(red_arc_length_to_stop_line, violation.arc_length_to_cross_point);
    } else if (violation.type == traffic_light_compliance_checker::ViolationType::AMBER_LIGHT) {
      is_crossing_amber = true;
      amber_arc_length_to_stop_line =
        std::min(amber_arc_length_to_stop_line, violation.arc_length_to_cross_point);
    }
  }

  update_debug_data(
    result->violations, *context.traffic_light_signals, current_time,
    context.odometry->pose.pose.position.z);

  std::vector<MetricReport> metrics;

  auto make_risk = [&](const bool is_crossing, const double arc_length_to_stop_line) {
    RiskLevel risk_level;
    risk_level.level = is_crossing ? get_risk_level(arc_length_to_stop_line) : RiskLevel::SAFE;
    return risk_level;
  };

  metrics.push_back(
    autoware_internal_planning_msgs::build<MetricReport>()
      .validator_name(get_name())
      .validator_category(category())
      .metric_name("check_crossing_red_light")
      .metric_value(0.0)
      .risk(make_risk(is_crossing_red, red_arc_length_to_stop_line)));

  metrics.push_back(
    autoware_internal_planning_msgs::build<MetricReport>()
      .validator_name(get_name())
      .validator_category(category())
      .metric_name("check_crossing_amber_light")
      .metric_value(0.0)
      .risk(make_risk(is_crossing_amber, amber_arc_length_to_stop_line)));

  auto planning_factors = [&]() {
    autoware_internal_planning_msgs::msg::PlanningFactorArray planning_factors;
    if (!is_crossing_red && !is_crossing_amber) return planning_factors;

    auto control_point =
      autoware_internal_planning_msgs::build<autoware_internal_planning_msgs::msg::ControlPoint>()
        .pose(context.odometry->pose.pose)
        .velocity(0.0)
        .shift_length(0.0)
        .distance(0.0);
    const auto detail = is_crossing_red ? "red_light_violation" : "amber_light_violation";
    auto planning_factor =
      autoware_internal_planning_msgs::build<autoware_internal_planning_msgs::msg::PlanningFactor>()
        .module("traffic_light_filter")
        .is_driving_forward(true)
        .control_points({control_point})
        .behavior(autoware_internal_planning_msgs::msg::PlanningFactor::STOP)
        .detail(detail)
        .safety_factors(autoware_internal_planning_msgs::msg::SafetyFactorArray{});
    planning_factors.factors.push_back(planning_factor);
    return planning_factors;
  }();

  return ValidationResult{std::move(metrics), std::move(planning_factors)};
}

RiskLevel::_level_type TrafficLightFilter::get_risk_level(
  const double arc_length_to_stop_line) const
{
  const auto ego_front_to_stop_line =
    arc_length_to_stop_line - vehicle_info_ptr_->max_longitudinal_offset_m;

  static constexpr double near_stop_line_threshold = 5.0;

  if (ego_front_to_stop_line <= near_stop_line_threshold) {
    return RiskLevel::DANGER;
  }

  static constexpr double tolerance = 0.1;
  if (
    stopping_distance_.nominal &&
    ego_front_to_stop_line > (*stopping_distance_.nominal - tolerance)) {
    return RiskLevel::LOW_CAUTION;
  }

  if (
    stopping_distance_.minimum &&
    ego_front_to_stop_line > (*stopping_distance_.minimum - tolerance)) {
    return RiskLevel::HIGH_CAUTION;
  }

  return RiskLevel::DANGER;
}

void TrafficLightFilter::update_debug_data(
  const std::vector<traffic_light_compliance_checker::Violation> & violations,
  const autoware_perception_msgs::msg::TrafficLightGroupArray & traffic_light_signals,
  const rclcpp::Time & current_time, const double z)
{
  for (const auto & violation : violations) {
    auto & info = aggregated_rejections_[violation.traffic_light_id];
    info.rejection_count++;
    if (info.rejection_count == 1) {
      info.stop_line_pos.x = violation.stop_line.front().x();
      info.stop_line_pos.y = violation.stop_line.front().y();
      info.stop_line_pos.z = z;

      auto it = std::find_if(
        traffic_light_signals.traffic_light_groups.begin(),
        traffic_light_signals.traffic_light_groups.end(),
        [&](const auto & g) { return g.traffic_light_group_id == violation.traffic_light_id; });

      if (it != traffic_light_signals.traffic_light_groups.end()) {
        info.signal_label = get_signal_label(*it, params_);
      } else {
        info.signal_label = "unknown";
      }
    }
  }
  debug_markers_.markers.clear();
  visualization_msgs::msg::Marker marker;
  marker.header.frame_id = "map";
  marker.header.stamp = current_time;
  marker.ns = "rejection_info";
  marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.scale.z = 0.5;
  marker.color.a = 0.9;
  for (const auto & [tl_id, info] : aggregated_rejections_) {
    marker.id = static_cast<int>(debug_markers_.markers.size());
    marker.pose.position = info.stop_line_pos;
    marker.pose.position.z += 2.0;

    if (info.signal_label == "red" || info.signal_label == "amber as red") {
      marker.color.r = 1.0;
      marker.color.g = 0.0;
      marker.color.b = 0.0;
    } else {
      marker.color.r = 1.0;
      marker.color.g = 0.5;
      marker.color.b = 0.0;
    }

    marker.text = "TL: " + std::to_string(tl_id) + ", " + info.signal_label +
                  ", Rejections: " + std::to_string(info.rejection_count);

    debug_markers_.markers.push_back(marker);
  }
}

}  // namespace autoware::trajectory_validator::plugin::traffic_rule

#include <pluginlib/class_list_macros.hpp>
namespace traffic_rule = autoware::trajectory_validator::plugin::traffic_rule;
PLUGINLIB_EXPORT_CLASS(
  traffic_rule::TrafficLightFilter, autoware::trajectory_validator::plugin::ValidatorInterface)
