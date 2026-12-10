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

#ifndef AUTOWARE__QCNET__PIPELINE_HPP_
#define AUTOWARE__QCNET__PIPELINE_HPP_

#include "autoware/qcnet/agent_history.hpp"
#include "autoware/qcnet/heading_resolver.hpp"
#include "autoware/qcnet/lanelet_map.hpp"
#include "autoware/qcnet/postprocess.hpp"
#include "autoware/qcnet/preprocess.hpp"
#include "autoware/qcnet/stream/params.hpp"
#include "autoware/qcnet/track_histories.hpp"
#include "autoware/qcnet/types.hpp"

#include <tl_expected/expected.hpp>

#include <autoware_perception_msgs/msg/predicted_objects.hpp>
#include <autoware_perception_msgs/msg/tracked_objects.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include <lanelet2_core/LaneletMap.h>

#include <cstddef>
#include <memory>
#include <string>

namespace autoware::qcnet
{
struct PipelineParams
{
  double max_interpolation_gap{0.5};     // [s] longest observation gap bridged by interpolation
  double interpolation_tolerance{0.05};  // [s] a grid step this close to an observation copies it
  double history_timeout{1.0};           // [s] unobserved agents are forgotten after this
  double map_radius{150.0};              // [m] polygons within this distance of the ego are used
  size_t max_num_polygons{256};          // M is capped to this (nearest to the ego are kept)
  double lane_point_spacing{2.0};        // [m] resampling of lane boundaries
  double max_lane_length{30.0};          // [m] longer lanes are split
  HeadingParams heading;
  qcnet::stream::Params stream;
  PreprocessParams preprocess;
  PostprocessParams postprocess;
};

/// Sizes of one `run`, for logging.
struct PipelineStats
{
  int32_t num_agents{0};
  int32_t num_targets{0};
  int32_t num_polygons{0};
  int32_t num_points{0};
  size_t num_dropped_agents{0};
  size_t num_truncated_polygons{0};
};

/// The outcome of one `run`: the objects to publish and how they were produced.
struct PipelineResult
{
  autoware_perception_msgs::msg::PredictedObjects objects;
  PipelineStats stats;
};

/// What the node calls: `snapshot::Pipeline` (full history window per message) or
/// `stream::Pipeline`.
class PipelineBase
{
public:
  using PredictedObjects = autoware_perception_msgs::msg::PredictedObjects;
  using TrackedObjects = autoware_perception_msgs::msg::TrackedObjects;
  using Odometry = nav_msgs::msg::Odometry;

  virtual ~PipelineBase() = default;
  virtual void set_map(const lanelet::LaneletMapConstPtr & map) = 0;
  virtual bool has_map() const = 0;
  virtual tl::expected<PipelineResult, std::string> run(
    const TrackedObjects & objects, const Odometry & odometry) = 0;
};
}  // namespace autoware::qcnet

#endif  // AUTOWARE__QCNET__PIPELINE_HPP_
