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

#ifndef AUTOWARE__TENSORRT_E2E__DERIVED_CONTRACT_HPP_
#define AUTOWARE__TENSORRT_E2E__DERIVED_CONTRACT_HPP_

#include <array>
#include <string>
#include <string_view>

namespace autoware::tensorrt_e2e
{

/**
 * @brief The derived-data conventions (e2e-data-producer ``format_version``) whose inputs
 * this node feeds a model trained with recorded ego dynamics; see initialize_pipeline().
 *
 * derived-v10: the ego state of 9 (measured steering_tire_angle, unmodified yaw rate, twist
 * at or before and pose at the LiDAR time) and the producer's map conversion
 * (MapConversionOptions::oneplanner_derived_v10).
 *
 * derived-v12 feeds the same. 11 added the real frame timestamps and interpolates the
 * native-rate ego poses at them, as this node interpolates its ego history on the model's
 * 0.1 s grid (context.use_time_interpolation); 12 added each lanes / route row's lanelet ID,
 * which no model reads. Built from v10 and from v12, the same training rows give every
 * model input bit-identical except the ego history, within 3.2 mm.
 *
 * derived-v13 (the producer's T4Scene recordings) takes the two definitions from where this
 * node takes them: heading is the body x axis's direction, atan2(R10, R00) (tf2::getYaw),
 * and ego_shape is the vehicle's vehicle_info.param.yaml (wheel base; front overhang + wheel
 * base + rear overhang; left overhang + wheel tread + right overhang). So a derived-v13 model
 * is fed this vehicle's vehicle_info, not the training table (ego_shape_from_training_table).
 *
 * scene-v1 (models trained on public Scene windows) is fed vehicle_info as well, the map of
 * MapConversionOptions::scene_v1 (vehicle lanes only; the speed limit as km/h / 3.6), and
 * the ego dynamics T4Scene records them (interpolated_ego_dynamics). Its map slots are
 * selected, ordered and written around the planning pose (map_at_planning_pose).
 */
inline constexpr std::array<std::string_view, 4> DERIVED_CONTRACTS{
  "derived-v10", "derived-v12", "derived-v13", "scene-v1"};

inline bool feeds_derived_contract(std::string_view contract)
{
  for (const auto fed : DERIVED_CONTRACTS) {
    if (contract == fed) {
      return true;
    }
  }
  return false;
}

/**
 * @brief Whether a model of ``contract`` learned ego_shape from the producer's former
 * per-vehicle table (TRAINING_EGO_SHAPES; the taxi 4.34 m long) rather than from
 * vehicle_info: derived-v10 and derived-v12 did.
 */
inline bool ego_shape_from_training_table(std::string_view contract)
{
  return contract == "derived-v10" || contract == "derived-v12";
}

/**
 * @brief Whether a model of ``contract`` learned its ego dynamics from the Scene rows: the
 * twist interpolated at the planning stamp, the acceleration and steering interpolated or
 * held by T4Scene's rule (TimestampedBuffer::interpolate_or_hold), and no VelocityReport or
 * heading_rate fallback. The derived-v* contracts read the latest sample at or before it.
 */
inline bool interpolated_ego_dynamics(std::string_view contract)
{
  return contract == "scene-v1";
}

/**
 * @brief Whether a model of ``contract`` sees its map slots selected, ordered and written
 * around the planning pose: scene-v1 windows re-express the map at T + L with the window's own
 * frame (OnePlanner ``map_slots(scene, row, context, frame)``). The derived-v* models were
 * trained with the crop, the slot order and the route start at the cloud pose and the points
 * moved into the planning frame afterwards. Under ``cloud_stamp`` the two poses are one.
 */
inline bool map_at_planning_pose(std::string_view contract)
{
  return contract == "scene-v1";
}

//! The conventions as a message lists them: 'derived-v10', ..., 'scene-v1'.
inline std::string derived_contracts_text()
{
  std::string text;
  for (const auto fed : DERIVED_CONTRACTS) {
    text += (text.empty() ? "'" : ", '") + std::string(fed) + "'";
  }
  return text;
}

}  // namespace autoware::tensorrt_e2e

#endif  // AUTOWARE__TENSORRT_E2E__DERIVED_CONTRACT_HPP_
