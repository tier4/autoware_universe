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

#ifndef AUTOWARE__TENSORRT_E2E__PROVIDERS__CONTEXT_INPUT_PROVIDER_HPP_
#define AUTOWARE__TENSORRT_E2E__PROVIDERS__CONTEXT_INPUT_PROVIDER_HPP_

#include "autoware/tensorrt_e2e/curvature_bias.hpp"
#include "autoware/tensorrt_e2e/input_provider.hpp"
#include "autoware/tensorrt_e2e/nav_map.hpp"
#include "autoware/tensorrt_e2e/signal_history.hpp"
#include "autoware/tensorrt_e2e/start_accel.hpp"

#include <autoware/diffusion_planner/conversion/agent.hpp>
#include <autoware/diffusion_planner/preprocessing/lane_segments.hpp>
#include <autoware/diffusion_planner/preprocessing/traffic_signals.hpp>
#include <autoware/vehicle_info_utils/vehicle_info.hpp>
#include <autoware_utils/ros/polling_subscriber.hpp>
#include <rclcpp/rclcpp.hpp>

#include <autoware_map_msgs/msg/lanelet_map_bin.hpp>
#include <autoware_perception_msgs/msg/traffic_light_group_array.hpp>
#include <autoware_planning_msgs/msg/lanelet_route.hpp>
#include <autoware_vehicle_msgs/msg/turn_indicators_report.hpp>

#include <lanelet2_core/LaneletMap.h>

#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace autoware::tensorrt_e2e
{

/**
 * @class ContextInputProvider
 * @brief Produces the diffusion-planner-style context tensors, each one optional.
 *
 * Claimable tensors (fixed names — they are the contract of the diffusion planner feature
 * pipeline, which this provider reuses):
 * `ego_current_state`, `ego_agent_past`, `static_objects`,
 * `lanes`, `lanes_speed_limit`, `lanes_has_speed_limit`,
 * `route_lanes`, `route_lanes_speed_limit`, `route_lanes_has_speed_limit`,
 * `polygons`, `line_strings`, `goal_pose`, `ego_shape`, `turn_indicators`.
 *
 * Free dimensions (history length, lane/route segment count) are taken from
 * the engine manifest. Every subscription is created in the constructor, whether or not
 * the model turns out to claim the tensor behind it -- the same set, the same QoS and
 * the same moment as autoware_diffusion_planner, whose node declares them all as
 * members. A polling subscription costs nothing to hold; what it buys is that the
 * latched inputs (map, route) are there before the engines finish building, and that
 * anything wrong with a subscription fails before any GPU work, not after it.
 */
class ContextInputProvider : public InputProviderInterface
{
public:
  //! (wheel base, length, width) in metres, the model's `ego_shape` input.
  struct EgoShape
  {
    double wheel_base;
    double length;
    double width;
  };

  //! @param map_options how the map becomes tensors: the model's training
  //!   convention (its `context.line_string_max_step_m` is this provider's).
  ContextInputProvider(
    rclcpp::Node & node, const autoware::vehicle_info_utils::VehicleInfo & vehicle_info,
    const autoware::diffusion_planner::MapConversionOptions & map_options = {},
    const std::optional<EgoShape> & training_ego_shape = std::nullopt);

  std::string name() const override { return "context"; }
  std::vector<std::string> claim_inputs(const std::vector<TensorSpec> & engine_inputs) override;
  void on_published(const TensorMap & outputs, const EgoFrame & ego) override;
  bool collect(
    const EgoFrame & ego, const rclcpp::Time & now, TensorMap & inputs,
    std::string & error) override;

private:
  using TrafficLightGroupArray = autoware_perception_msgs::msg::TrafficLightGroupArray;
  using TurnIndicatorsReport = autoware_vehicle_msgs::msg::TurnIndicatorsReport;
  using LaneletRoute = autoware_planning_msgs::msg::LaneletRoute;
  using LaneletMapBin = autoware_map_msgs::msg::LaneletMapBin;

  //! The producer's traffic-light rule, into traffic_light_id_map_ (see the .cpp).
  void select_traffic_signals_at(
    const std::vector<TrafficLightGroupArray::ConstSharedPtr> & incoming,
    const rclcpp::Time & frame_stamp);

  void create_subscriptions();
  void on_map(const LaneletMapBin::ConstSharedPtr map_msg);

  bool collect_ego_tensors(const EgoFrame & ego, TensorMap & inputs, std::string & error);
  bool collect_map_tensors(const EgoFrame & ego, TensorMap & inputs, std::string & error);
  bool collect_route_tensors(const EgoFrame & ego, TensorMap & inputs, std::string & error);
  bool collect_turn_indicator_tensor(TensorMap & inputs, std::string & error);
  /**
   * @brief A model trained without the HD map (`training.hd_map_free` with a navigation map): the HD tensors
   *        just built are replaced as training replaced them. The route, built from the HD route as usual, is
   *        snapped onto the navigation map (`nav_map::sd_inputs`) at the cloud pose, where training's map is, then
   *        moved into the planning frame with the roads near the ego; every other map input is zero
   *        (`strip_hd_map`).
   */
  bool apply_nav_map(const EgoFrame & ego, TensorMap & inputs, std::string & error);

  rclcpp::Node & node_;

  // Vehicle geometry (same derivation as the diffusion planner's VehicleSpec)
  double wheel_base_;
  double vehicle_length_;
  double vehicle_width_;

  // Deployment parameters
  double traffic_light_msg_timeout_s_{0.2};
  //! `context.turn_indicators.enabled`. Off for a network whose graph carries the
  //! input only to keep a stable signature and never reads it: nothing is
  //! subscribed and the tensor is a constant built once at claim time.
  bool turn_indicators_enabled_{true};
  autoware::diffusion_planner::MapConversionOptions map_options_;
  bool use_time_interpolation_{true};
  //! `context.nav_map.path`: the area's `.navmap` (OnePlanner export_nav_map.py); empty: the HD map as is.
  std::optional<nav_map::NavMap> nav_map_;

  // Claims and engine-derived dimensions. A claim is active when its shape is non-empty.
  std::vector<int64_t> ego_current_state_shape_;
  std::vector<int64_t> ego_agent_past_shape_;
  std::vector<int64_t> static_objects_shape_;
  std::vector<int64_t> lanes_shape_;
  std::vector<int64_t> lanes_speed_limit_shape_;
  std::vector<int64_t> lanes_has_speed_limit_shape_;
  std::vector<int64_t> route_lanes_shape_;
  std::vector<int64_t> route_lanes_speed_limit_shape_;
  std::vector<int64_t> route_lanes_has_speed_limit_shape_;
  //! `lanes_on_route` `[1, S, 2]`: per lane slot, whether the mission route runs through it
  //! and how far along the route it lies. Derived from the lane and route selections of the
  //! same tick, so it needs both `lanes` and `route_lanes`.
  std::vector<int64_t> lanes_on_route_shape_;
  //! Segment table indices behind this tick's `lanes` slots, kept for `lanes_on_route`.
  std::vector<int64_t> lane_segment_indices_;
  std::vector<int64_t> polygons_shape_;
  std::vector<int64_t> line_strings_shape_;
  std::vector<int64_t> goal_pose_shape_;
  std::vector<int64_t> ego_shape_shape_;
  std::vector<int64_t> turn_indicators_shape_;
  std::vector<int64_t> sensor_latency_shape_;  //!< Planning-time graphs only.
  //! `ego_curvature_bias` `[1, 1]`, complementary-steer graphs only; its filter ticks once
  //! per collect, on the values that tick's `ego_current_state` carries.
  std::vector<int64_t> curvature_bias_shape_;
  bool curvature_bias_enabled_{false};
  std::optional<CurvatureBiasFilter> curvature_bias_;
  std::optional<rclcpp::Time> curvature_bias_stamp_;
  //! `start_accel_previous` / `start_accel_dt` `[1, 1]`, predicted-start graphs only: the
  //! `start_accel` the graph returned with the last published plan, and its planning time.
  std::vector<int64_t> start_accel_previous_shape_;
  std::vector<int64_t> start_accel_dt_shape_;
  StartAccelState start_accel_;
  //! `lane_signals` / `route_signals` `[1, rows, steps, 5]`, signal-history graphs only;
  //! each row followed by its segment over the ticks (cleared when the map is rebuilt).
  std::vector<int64_t> lane_signals_shape_;
  std::vector<int64_t> route_signals_shape_;
  bool signal_history_enabled_{false};
  std::optional<SignalHistory> lane_signal_history_;
  std::optional<SignalHistory> route_signal_history_;
  std::vector<float> turn_indicators_constant_;

  // Subscriptions, created in the constructor (see the class comment). Turn indicators
  // are the one exception: `context.turn_indicators.enabled` false means the deployment
  // has decided the network never reads them, and nothing is subscribed.
  std::unique_ptr<autoware_utils::InterProcessPollingSubscriber<
    TrafficLightGroupArray, autoware_utils::polling_policy::All>>
    sub_traffic_signals_;
  std::unique_ptr<autoware_utils::InterProcessPollingSubscriber<TurnIndicatorsReport>>
    sub_turn_indicators_;
  std::unique_ptr<autoware_utils::InterProcessPollingSubscriber<
    LaneletRoute, autoware_utils::polling_policy::Newest>>
    sub_route_;
  rclcpp::Subscription<LaneletMapBin>::SharedPtr sub_map_;

  // State (mirrors DiffusionPlannerCore)
  std::deque<TurnIndicatorsReport> turn_indicators_history_;
  std::map<lanelet::Id, autoware::diffusion_planner::preprocess::TrafficSignalStamped>
    traffic_light_id_map_;
  //! Under the producer convention: every recent TrafficLightGroupArray, by stamp,
  //! so a frame can take the latest one at or before its LiDAR stamp (see collect()).
  std::deque<TrafficLightGroupArray::ConstSharedPtr> traffic_light_messages_;
  std::unique_ptr<autoware::diffusion_planner::preprocess::LaneSegmentContext>
    lane_segment_context_;
  //! Why the latched map could not be turned into lane segments, if it could not. The
  //! tensors stay unavailable either way; this only distinguishes "no map yet" from
  //! "the map that arrived is unusable" in the diagnostic.
  std::string map_error_;
  LaneletRoute::ConstSharedPtr route_ptr_;
};

}  // namespace autoware::tensorrt_e2e

#endif  // AUTOWARE__TENSORRT_E2E__PROVIDERS__CONTEXT_INPUT_PROVIDER_HPP_
