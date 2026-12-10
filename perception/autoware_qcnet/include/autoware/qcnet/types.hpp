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

#ifndef AUTOWARE__QCNET__TYPES_HPP_
#define AUTOWARE__QCNET__TYPES_HPP_

#include <autoware_perception_msgs/msg/object_classification.hpp>

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace autoware::qcnet
{
/// Values fixed by the exported ONNX model (`model_params` in ml_package_qcnet.param.yaml).
struct ModelSpec
{
  int32_t num_historical_steps{50};  // history steps fed to the network (T_h)
  int32_t num_future_steps{60};      // predicted steps per mode (T_f)
  int32_t num_modes{6};              // trajectories per target (K)
  double time_step{0.1};             // [s] between consecutive steps
};

/// Agent types, in the order of the vocabulary the network was trained with.
enum class AgentType : int32_t {
  VEHICLE = 0,
  PEDESTRIAN = 1,
  MOTORCYCLIST = 2,
  CYCLIST = 3,
  BUS = 4,
  STATIC = 5,
  BACKGROUND = 6,
  CONSTRUCTION = 7,
  RIDERLESS_BICYCLE = 8,
  UNKNOWN = 9,
};

/// Map polygon types (`_polygon_types`).
enum class PolygonType : int32_t { VEHICLE = 0, BIKE = 1, BUS = 2, PEDESTRIAN = 3 };

/// `polygon_is_intersection` index into [True, False, None].
enum class IntersectionFlag : int32_t { TRUE_ = 0, FALSE_ = 1, NONE = 2 };

/// Map point (lane mark) types.
enum class PointType : int32_t {
  DASH_SOLID_YELLOW = 0,
  DASH_SOLID_WHITE = 1,
  DASHED_WHITE = 2,
  DASHED_YELLOW = 3,
  DOUBLE_SOLID_YELLOW = 4,
  DOUBLE_SOLID_WHITE = 5,
  DOUBLE_DASH_YELLOW = 6,
  DOUBLE_DASH_WHITE = 7,
  SOLID_YELLOW = 8,
  SOLID_WHITE = 9,
  SOLID_DASH_WHITE = 10,
  SOLID_DASH_YELLOW = 11,
  SOLID_BLUE = 12,
  NONE = 13,
  UNKNOWN = 14,
  CROSSWALK = 15,
  CENTERLINE = 16,
};

/// Side of a map point within its polygon (`_point_sides`).
enum class PointSide : int32_t { LEFT = 0, RIGHT = 1, CENTER = 2 };

/// Polygon-to-polygon edge types (`_polygon_to_polygon_types`), stored as `[dst, src]`.
enum class EdgeType : int32_t { NONE = 0, PRED = 1, SUCC = 2, LEFT = 3, RIGHT = 4 };

/// Map an Autoware object label to the agent type used in training.
inline AgentType to_agent_type(const uint8_t label)
{
  using autoware_perception_msgs::msg::ObjectClassification;

  switch (label) {
    case ObjectClassification::CAR:
    case ObjectClassification::TRUCK:
    case ObjectClassification::TRAILER:
      return AgentType::VEHICLE;
    case ObjectClassification::BUS:
      return AgentType::BUS;
    case ObjectClassification::PEDESTRIAN:
      return AgentType::PEDESTRIAN;
    case ObjectClassification::MOTORCYCLE:
      return AgentType::MOTORCYCLIST;
    case ObjectClassification::BICYCLE:
      return AgentType::CYCLIST;
    default:
      return AgentType::UNKNOWN;
  }
}

/// Host-side network inputs, row-major and contiguous, in a frame centered on the ego.
struct QCNetInput
{
  int32_t num_agents{0};    // N
  int32_t num_targets{0};   // T
  int32_t num_polygons{0};  // M
  int32_t num_points{0};    // P (points per polygon, padded)

  std::vector<float> agent_position;  // [N, T_h, 2]
  std::vector<float> agent_heading;   // [N, T_h]
  std::vector<float> agent_velocity;  // [N, T_h, 2]
  std::vector<uint8_t> agent_valid;   // [N, T_h] (bool)
  std::vector<int32_t> agent_type;    // [N]
  std::vector<int32_t> target_index;  // [T]

  std::vector<float> polygon_position;           // [M, 2]
  std::vector<float> polygon_orientation;        // [M]
  std::vector<int32_t> polygon_type;             // [M]
  std::vector<int32_t> polygon_is_intersection;  // [M]
  std::vector<int32_t> polygon_edge_type;        // [M, M] as [dst * M + src]

  std::vector<float> point_position;     // [M, P, 2]
  std::vector<float> point_orientation;  // [M, P]
  std::vector<float> point_magnitude;    // [M, P]
  std::vector<int32_t> point_type;       // [M, P]
  std::vector<int32_t> point_side;       // [M, P]
  std::vector<uint8_t> point_valid;      // [M, P] (bool)
};

/// Network outputs for the T targets.
struct QCNetOutput
{
  int32_t num_targets{0};
  std::vector<float> trajectories;  // [T, K, T_f, 2], each target's own frame
  std::vector<float> scores;        // [T, K] logits
};
}  // namespace autoware::qcnet

#endif  // AUTOWARE__QCNET__TYPES_HPP_
