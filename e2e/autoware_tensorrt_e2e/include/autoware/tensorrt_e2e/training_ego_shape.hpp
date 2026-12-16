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

#pragma once
#include <array>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>
namespace autoware::tensorrt_e2e {
// e2e-data-producer make_derived VEHICLE_DIMENSIONS for the vehicles the
// derived-v10 and derived-v12 training data was recorded on: jpntaxi (prd_jt) and
// j6 (x2_dev, 71 % of the training scenes in both). A model trained on those learned
// ego_shape from this table, not from vehicle_info, so it is fed the entry of the
// vehicle it runs on; from derived-v13 on, the data carries vehicle_info's own
// dimensions (the taxi 4.40 m long), and the table only names the vehicle.
struct TrainingEgoShape {
  const char *vehicle;
  double wheel_base;
  double length;
  double width;
};
inline constexpr std::array<TrainingEgoShape, 2> TRAINING_EGO_SHAPES{{
    {"jpntaxi", 2.75, 4.34, 1.84},
    {"j6", 4.76012, 7.2369, 2.42741},
}};
// The two wheel bases are 2 m apart; anything farther than this from both is a
// vehicle the model never trained on.
inline constexpr double TRAINING_WHEEL_BASE_TOLERANCE_M = 0.5;
inline const TrainingEgoShape &training_ego_shape_for(double wheel_base_m) {
  const TrainingEgoShape *best = &TRAINING_EGO_SHAPES[0];
  for (const auto &shape : TRAINING_EGO_SHAPES) {
    if (std::abs(shape.wheel_base - wheel_base_m) <
        std::abs(best->wheel_base - wheel_base_m)) {
      best = &shape;
    }
  }
  if (!(std::abs(best->wheel_base - wheel_base_m) <=
        TRAINING_WHEEL_BASE_TOLERANCE_M)) {
    throw std::runtime_error(
        "vehicle_info wheel base " + std::to_string(wheel_base_m) +
        " m matches no vehicle the model was trained on (jpntaxi 2.75 m, j6 "
        "4.76 m)");
  }
  return *best;
}

// How far vehicle_info's dimensions may lie from a shape the model trained on (metres):
// the package states them to 4 decimals, so anything beyond a centimetre is another vehicle.
inline constexpr double TRAINED_EGO_SHAPE_TOLERANCE_M = 0.01;

/**
 * @brief Why vehicle_info's (wheel base, length, width) is not a shape the model trained on, or
 * an empty string when it is one.
 *
 * ``trained`` is the package's ``training_ego_shapes`` parameter: [wheel_base, length, width]
 * per vehicle, as the training recordings state their ego shape (OnePlanner's exporter writes
 * it from them). A model fed vehicle_info (derived-v13, scene-v1) learned exactly those
 * dimensions, so a stale or pinned vehicle_info file must refuse the launch instead of being
 * fed silently.
 */
inline std::string trained_ego_shape_mismatch(
  const std::vector<double> & trained, double wheel_base, double length, double width)
{
  if (trained.empty() || trained.size() % 3 != 0) {
    return "training_ego_shapes must hold [wheel_base, length, width] per vehicle, got " +
           std::to_string(trained.size()) + " values";
  }
  std::string known;
  for (std::size_t i = 0; i < trained.size(); i += 3) {
    if (
      std::abs(trained[i] - wheel_base) <= TRAINED_EGO_SHAPE_TOLERANCE_M &&
      std::abs(trained[i + 1] - length) <= TRAINED_EGO_SHAPE_TOLERANCE_M &&
      std::abs(trained[i + 2] - width) <= TRAINED_EGO_SHAPE_TOLERANCE_M) {
      return "";
    }
    known += (known.empty() ? "(" : ", (") + std::to_string(trained[i]) + ", " +
             std::to_string(trained[i + 1]) + ", " + std::to_string(trained[i + 2]) + ")";
  }
  return "vehicle_info gives ego shape (" + std::to_string(wheel_base) + ", " +
         std::to_string(length) + ", " + std::to_string(width) +
         ") m, which is none the model trained on: " + known +
         ". Pass the vehicle's own vehicle_info.param.yaml (its *_description package), not a "
         "pinned or stale copy.";
}
} // namespace autoware::tensorrt_e2e
