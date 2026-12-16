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

#ifndef AUTOWARE__QCNET__POSTPROCESS_HPP_
#define AUTOWARE__QCNET__POSTPROCESS_HPP_

#include "autoware/qcnet/preprocess.hpp"
#include "autoware/qcnet/types.hpp"

#include <autoware_perception_msgs/msg/predicted_object.hpp>
#include <autoware_perception_msgs/msg/predicted_objects.hpp>
#include <autoware_perception_msgs/msg/tracked_object.hpp>
#include <autoware_perception_msgs/msg/tracked_objects.hpp>

#include <vector>

namespace autoware::qcnet
{
struct PostprocessParams
{
  double score_threshold{0.0};  // modes with a lower probability are dropped
  // A mode whose waypoints all stay within this distance [m] of the current position keeps the
  // current heading at every pose (0 disables it): a stationary object's waypoints jitter by a few
  // centimetres, and headings taken from that jitter point anywhere.
  double stationary_distance{0.0};
};

/**
 * Turns the network outputs into `PredictedObjects`. Every tracked object of the input message is
 * published with its K predicted modes; an object the network did not decode (not predictable, or
 * dropped beyond the agent limit) is published without predicted paths.
 */
class Postprocessor
{
public:
  using PredictedObject = autoware_perception_msgs::msg::PredictedObject;
  using PredictedObjects = autoware_perception_msgs::msg::PredictedObjects;
  using PredictedPath = autoware_perception_msgs::msg::PredictedPath;
  using TrackedObject = autoware_perception_msgs::msg::TrackedObject;
  using TrackedObjects = autoware_perception_msgs::msg::TrackedObjects;

  Postprocessor(const ModelSpec & spec, const PostprocessParams & params);

  /// Every object without predicted paths (nothing was decoded).
  PredictedObjects without_paths(const TrackedObjects & objects) const;

  /// @param output Network outputs for `pre.input.target_index`.
  PredictedObjects process(
    const QCNetOutput & output, const PreprocessResult & pre, const TrackedObjects & objects) const;

  /// Predicted paths of one target: modes sorted by probability, in the map frame.
  std::vector<PredictedPath> to_predicted_paths(
    const QCNetOutput & output, size_t target, const AgentMeta & meta,
    const TrackedObject & object) const;

private:
  ModelSpec spec_;
  PostprocessParams params_;
};

/// Mode probabilities from the logits (softmax).
std::vector<double> softmax(const float * logits, size_t num);
}  // namespace autoware::qcnet

#endif  // AUTOWARE__QCNET__POSTPROCESS_HPP_
