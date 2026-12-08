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

#ifndef AUTOWARE__TRAJECTORY_VALIDATOR__FILTERS__SAFETY__TRAJECTORY_FEASIBILITY_FILTER_HPP_
#define AUTOWARE__TRAJECTORY_VALIDATOR__FILTERS__SAFETY__TRAJECTORY_FEASIBILITY_FILTER_HPP_

#include "autoware/trajectory_validator/validator_interface.hpp"

#include <array>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace autoware::trajectory_validator::plugin::safety
{
/**
 * @brief TrajectoryFeasibilityFilter class - checks if the trajectory respects vehicle
 * feasibility constraints (e.g., max speed, max acceleration/deceleration).
 */
class TrajectoryFeasibilityFilter final : public plugin::ValidatorInterface
{
public:
  TrajectoryFeasibilityFilter();

  result_t is_feasible(
    const CandidateTrajectory & candidate_trajectory, const FilterContext & context) final;

  void update_parameters(const validator::Params & params) final;

private:
  /** @brief State to allow the deceleration after ego enters a lower speed limit lanelet. */
  struct SpeedLimitTransition
  {
    std::optional<double> prev_speed_limit;     //!< Speed limit at ego in the last update (m/s)
    double speed_limit_tolerance{0.0};          //!< Tolerance of `prev_speed_limit` (m/s)
    double last_limit_drop_time{0.0};           //!< Time of the last speed limit drop (s)
    double last_limit_drop_allowed_speed{0.0};  //!< Allowed speed before the last drop (m/s)
    double transition_speed{0.0};               //!< Speed allowed while ego decelerates (m/s)
  };

  SpeedLimitTransition update_speed_limit_transition(
    const SpeedLimitTransition & state, const FilterContext & context) const;

  MetricReport check_speed(
    const CandidateTrajectory & candidate_trajectory, const FilterContext & context) const;
  MetricReport check_lanelet_speed_limit(
    const CandidateTrajectory & candidate_trajectory, const FilterContext & context) const;
  MetricReport check_acceleration(
    const CandidateTrajectory & candidate_trajectory, const FilterContext & context) const;
  MetricReport check_deceleration(
    const CandidateTrajectory & candidate_trajectory, const FilterContext & context) const;
  MetricReport check_yaw_deviation(
    const CandidateTrajectory & candidate_trajectory, const FilterContext & context) const;
  MetricReport check_velocity_deviation(
    const CandidateTrajectory & candidate_trajectory, const FilterContext & context) const;
  MetricReport check_lateral_acceleration(
    const CandidateTrajectory & candidate_trajectory, const FilterContext & context) const;
  MetricReport check_distance_deviation(
    const CandidateTrajectory & candidate_trajectory, const FilterContext & context) const;
  MetricReport check_steering_angle(
    const CandidateTrajectory & candidate_trajectory, const FilterContext & context) const;
  MetricReport check_steering_rate(
    const CandidateTrajectory & candidate_trajectory, const FilterContext & context) const;
  MetricReport check_switch_acceleration(
    const CandidateTrajectory & candidate_trajectory, const FilterContext & context) const;

  using Checker = MetricReport (TrajectoryFeasibilityFilter::*)(
    const CandidateTrajectory &, const FilterContext &) const;

  inline static const std::array<Checker, 11> checkers_ = {{
    &TrajectoryFeasibilityFilter::check_speed,
    &TrajectoryFeasibilityFilter::check_lanelet_speed_limit,
    &TrajectoryFeasibilityFilter::check_acceleration,
    &TrajectoryFeasibilityFilter::check_deceleration,
    &TrajectoryFeasibilityFilter::check_velocity_deviation,
    &TrajectoryFeasibilityFilter::check_lateral_acceleration,
    &TrajectoryFeasibilityFilter::check_distance_deviation,
    &TrajectoryFeasibilityFilter::check_yaw_deviation,
    &TrajectoryFeasibilityFilter::check_steering_angle,
    &TrajectoryFeasibilityFilter::check_steering_rate,
    &TrajectoryFeasibilityFilter::check_switch_acceleration,
  }};  //!< Array of checker functions

  validator::Params::TrajectoryFeasibility params_;  //!< Parameters for this filter
  SpeedLimitTransition speed_limit_transition_;      //!< State for the lanelet speed limit check
};

// --- Helper functions for constraint checks ---

/**
 * @brief Check if the trajectory respects the maximum speed constraint.
 *
 * @param traj_points Vector of trajectory points to check
 * @param max_speed Maximum allowed speed (m/s)
 * @return Pair of max observation and a boolean indicating if no point violated
 */
std::pair<double, bool> is_speed_ok(const TrajectoryPoints & traj_points, double max_speed);

/** @brief Interpolate the speed limit tolerance (m/s) from the table, clamped at both ends. */
double calc_speed_limit_tolerance_mps(
  double speed_limit_mps, const std::vector<double> & speed_limits_kmph,
  const std::vector<double> & tolerances_kmph);

/**
 * @brief Check if the trajectory respects the speed limit of the lanelet nearest to the ego pose.
 *
 * The allowed speed is `max(speed_limit + tolerance, transition_speed)`.
 *
 * @param traj_points Vector of trajectory points to check
 * @param context Evaluation context containing current odometry and the lanelet map
 * @param speed_limit_tolerance Speed above the speed limit that is still allowed (m/s)
 * @param transition_speed Speed allowed while ego decelerates after a speed limit drop (m/s)
 * @return Pair of the observed speed and a boolean indicating if the speed limit was not violated.
 * Returns `{0.0, true}` if odometry or the lanelet map is unavailable, and reports the observed
 * speed as OK if no nearby lanelet declares a speed limit.
 */
std::pair<double, bool> is_lanelet_speed_limit_ok(
  const TrajectoryPoints & traj_points, const FilterContext & context,
  double speed_limit_tolerance = 0.0, double transition_speed = 0.0);

/**
 * @brief Check if the trajectory respects the maximum acceleration constraint.
 *
 * @param traj_points Vector of trajectory points to check
 * @param max_acceleration Maximum allowed acceleration (m/s^2)
 * @return Pair of max observation and a boolean indicating if no point violated
 */
std::pair<double, bool> is_acceleration_ok(
  const TrajectoryPoints & traj_points, double max_acceleration);

/**
 * @brief Check if the trajectory respects the maximum deceleration constraint.
 *
 * @param traj_points Vector of trajectory points to check
 * @param max_deceleration Maximum allowed deceleration (m/s^2, positive value representing
 * deceleration)
 * @return Pair of max observation and a boolean indicating if no point violated
 */
std::pair<double, bool> is_deceleration_ok(
  const TrajectoryPoints & traj_points, double max_deceleration);

/**
 * @brief Check if the trajectory respects the maximum yaw deviation from the ego pose.
 *
 * @param traj_points Vector of trajectory points to check
 * @param context Evaluation context containing current odometry
 * @param max_yaw_deviation Maximum allowed absolute yaw deviation (rad)
 * @return Pair of max observation and a boolean indicating if no point violated
 */
std::pair<double, bool> is_yaw_deviation_ok(
  const TrajectoryPoints & traj_points, const FilterContext & context, double max_yaw_deviation);

/**
 * @brief Check if the trajectory respects the maximum speed deviation from the ego speed.
 *
 * @param traj_points Vector of trajectory points to check
 * @param context Evaluation context containing current odometry
 * @param max_velocity_deviation Maximum allowed absolute velocity deviation (m/s)
 * @return Pair of max observation and a boolean indicating if no point violated
 */
std::pair<double, bool> is_velocity_deviation_ok(
  const TrajectoryPoints & traj_points, const FilterContext & context,
  double max_velocity_deviation);

/**
 * @brief Check if the trajectory respects the maximum lateral acceleration constraint.
 *
 * The lateral acceleration at each point is `v^2 * curvature`. The curvature is estimated from
 * three points spread at least a fixed arc length (1.0 m) apart so that densely sampled sections
 * (e.g. right after the vehicle starts moving) do not produce spurious spikes. Points whose
 * curvature cannot be estimated are skipped.
 *
 * @param traj_points Vector of trajectory points to check
 * @param max_lateral_acceleration Maximum allowed absolute lateral acceleration (m/s^2)
 * @return Pair of max observation and a boolean indicating if no point violated
 */
std::pair<double, bool> is_lateral_acceleration_ok(
  const TrajectoryPoints & traj_points, double max_lateral_acceleration);

/**
 * @brief Check if the trajectory respects the maximum lateral distance deviation from the ego pose.
 *
 * @param traj_points Vector of trajectory points to check
 * @param context Evaluation context containing current odometry
 * @param max_distance_deviation Maximum allowed absolute lateral distance deviation (m)
 * @return Pair of max observation and a boolean indicating if no point violated
 */
std::pair<double, bool> is_distance_deviation_ok(
  const TrajectoryPoints & traj_points, const FilterContext & context,
  double max_distance_deviation);

/**
 * @brief Interpolate the maximum steering angle (rad) at the given speed from the table, clamped at
 * both ends.
 *
 * @param speed_mps Speed at the trajectory point (m/s)
 * @param velocities_kmph Speeds of the table, in strictly increasing order (km/h)
 * @param max_steering_angles Maximum steering angle at each speed of the table (rad)
 * @param default_max_steering_angle Limit used if the table is empty or invalid (rad)
 * @return Maximum allowed steering angle at `speed` (rad)
 */
double calc_max_steering_angle(
  double speed_mps, const std::vector<double> & velocities_kmph,
  const std::vector<double> & max_steering_angles, double default_max_steering_angle);

/**
 * @brief Check if the trajectory respects the speed-dependent maximum steering angle constraint.
 *
 * The steering angle is derived from the path curvature with the bicycle model. The curvature is
 * estimated the same way as in `is_lateral_acceleration_ok()`, i.e. from three points spread at
 * least a fixed arc length (1.0 m) apart. The limit at each point comes from
 * `calc_max_steering_angle()` with the speed at that point.
 *
 * @param traj_points Vector of trajectory points to check
 * @param vehicle_info Vehicle information needed to calculate steering angle
 * @param max_steering_angle Maximum allowed steering angle if the table is empty or invalid (rad)
 * @param velocities_kmph Speeds of the steering angle table (km/h)
 * @param max_steering_angles Maximum steering angle at each speed of the table (rad)
 * @return Pair of max observation and a boolean indicating if no point violated
 */
std::pair<double, bool> is_steering_angle_ok(
  const TrajectoryPoints & traj_points, const VehicleInfo & vehicle_info, double max_steering_angle,
  const std::vector<double> & velocities_kmph = {},
  const std::vector<double> & max_steering_angles = {});

/**
 * @brief Check if the trajectory respects the maximum steering rate constraint.
 *
 * The steering rate at each point is the change of steering angle between the two points used to
 * estimate its curvature (at least 1.0 m away on each side), divided by the time between them.
 * Differencing over this span instead of between adjacent points keeps the rate stable where the
 * trajectory is densely sampled.
 *
 * @param traj_points Vector of trajectory points to check
 * @param vehicle_info Vehicle information needed to calculate steering rate
 * @param max_steering_rate Maximum allowed steering rate (rad/s)
 * @return Pair of max observation and a boolean indicating if no point violated
 */
std::pair<double, bool> is_steering_rate_ok(
  const TrajectoryPoints & traj_points, const VehicleInfo & vehicle_info, double max_steering_rate);

/**
 * @brief Check continuity of near-ego acceleration when the candidate comes from another generator.
 *
 * Candidates with the same source prefix, a missing previous selection, and missing ego state are
 * skipped. The source is the generator name up to the first '_', so SafetyPlanner_Normal and
 * SafetyPlanner_Cautious are the same source. The check fails when the interpolated trajectory
 * acceleration at the ego pose is more than `max_switch_accel_delta` above, or more than
 * `max_switch_decel_delta` below, ego acceleration.
 *
 * @param generator_name Name of the candidate's generator. An empty name skips the check.
 * @return Signed acceleration difference (candidate minus ego, m/s^2) and whether the check passed.
 *         A skipped check returns `{0.0, true}`.
 */
std::pair<double, bool> is_switch_acceleration_ok(
  const TrajectoryPoints & traj_points, const std::string & generator_name,
  const FilterContext & context, bool enable, double max_switch_accel_delta,
  double max_switch_decel_delta);
}  // namespace autoware::trajectory_validator::plugin::safety
#endif  // AUTOWARE__TRAJECTORY_VALIDATOR__FILTERS__SAFETY__TRAJECTORY_FEASIBILITY_FILTER_HPP_
