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

// Simulation-only virtual-motion sensitivity experiment.
#ifndef AUTOWARE__ML_PLANNER__UTILS__VIRTUAL_MOTION_EXPERIMENT_HPP_
#define AUTOWARE__ML_PLANNER__UTILS__VIRTUAL_MOTION_EXPERIMENT_HPP_
#include <algorithm>
#include <cmath>

namespace autoware::ml_planner::utils::motion_experiment
{
struct Estimate
{
  double steering{0.0};
  double rate{0.0};
  bool steering_valid{false};
  bool rate_valid{false};
};
inline bool valid_blend(double a)
{
  return std::isfinite(a) && a >= 0.0 && a <= 1.0;
}
inline double blend(double m, double v, double a)
{
  return (1.0 - a) * m + a * v;
}
inline Estimate estimate(
  double lo, double hi, double dt, double speed, double wheelbase, double max_steer,
  double min_speed)
{
  Estimate e;
  if (
    !std::isfinite(lo) || !std::isfinite(hi) || !std::isfinite(dt) || dt <= 0.0 ||
    !std::isfinite(speed) || !std::isfinite(wheelbase) || wheelbase <= 0.0 ||
    !std::isfinite(max_steer) || max_steer <= 0.0) {
    return e;
  }
  if (std::abs(speed) < min_speed) {
    // At low speed steering is unobservable from yaw motion. Keep original steering.
    e.rate_valid = true;
    return e;
  }
  const double d = hi - lo;
  const double r = std::atan2(std::sin(d), std::cos(d)) / dt;
  // Reject large discontinuities instead of silently interpreting them as vehicle motion.
  if (!std::isfinite(r) || std::abs(r) > 0.95) {
    return e;
  }
  e.rate = r;
  e.rate_valid = true;
  e.steering = std::clamp(std::atan(wheelbase * r / speed), -max_steer, max_steer);
  e.steering_valid = true;
  return e;
}
}  // namespace autoware::ml_planner::utils::motion_experiment
#endif
