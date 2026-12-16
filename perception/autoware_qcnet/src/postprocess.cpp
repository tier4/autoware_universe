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

#include "autoware/qcnet/postprocess.hpp"

#include "autoware/qcnet/conversion.hpp"

#include <autoware_utils_geometry/geometry.hpp>
#include <rclcpp/duration.hpp>

#include <algorithm>
#include <cmath>
#include <numeric>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace autoware::qcnet
{
namespace
{
using autoware_perception_msgs::msg::PredictedObject;
using autoware_perception_msgs::msg::PredictedPath;
using autoware_perception_msgs::msg::TrackedObject;

PredictedObject from_tracked_object(const TrackedObject & input)
{
  PredictedObject output;
  output.classification = input.classification;
  output.object_id = input.object_id;
  output.shape = input.shape;
  output.existence_probability = input.existence_probability;
  output.kinematics.initial_pose_with_covariance = input.kinematics.pose_with_covariance;
  output.kinematics.initial_twist_with_covariance = input.kinematics.twist_with_covariance;
  output.kinematics.initial_acceleration_with_covariance =
    input.kinematics.acceleration_with_covariance;
  return output;
}

/// A path through `waypoints` (map frame) starting at the object's current position with the
/// heading the prediction was made in (`yaw`). Each pose faces the next waypoint, or keeps the
/// previous heading when the object does not move. A path that never leaves `stationary_distance`
/// of the current position keeps `yaw` throughout.
PredictedPath to_predicted_path(
  const double confidence, const std::vector<Eigen::Vector2d> & waypoints,
  const TrackedObject & object, const double yaw, const double time_step,
  const double stationary_distance)
{
  PredictedPath output;
  output.confidence = static_cast<float>(confidence);
  output.time_step = rclcpp::Duration::from_seconds(time_step);
  output.path.resize(waypoints.size() + 1);
  output.path[0] = object.kinematics.pose_with_covariance.pose;
  output.path[0].orientation = autoware_utils_geometry::create_quaternion_from_yaw(yaw);
  const double z = output.path[0].position.z;
  const Eigen::Vector2d start(output.path[0].position.x, output.path[0].position.y);
  const bool stationary = std::all_of(waypoints.begin(), waypoints.end(), [&](const auto & w) {
    return (w - start).norm() < stationary_distance;
  });
  for (size_t i = 0; i < waypoints.size(); ++i) {
    auto & pose = output.path[i + 1];
    pose.position.x = waypoints[i].x();
    pose.position.y = waypoints[i].y();
    pose.position.z = z;
    const auto & prev = output.path[i].position;
    constexpr double kMinStep = 1e-3;  // [m]
    if (stationary || std::hypot(pose.position.x - prev.x, pose.position.y - prev.y) < kMinStep) {
      pose.orientation = output.path[i].orientation;
    } else {
      const auto yaw = autoware_utils_geometry::calc_azimuth_angle(prev, pose.position);
      pose.orientation = autoware_utils_geometry::create_quaternion_from_yaw(yaw);
    }
  }
  return output;
}
}  // namespace

std::vector<double> softmax(const float * logits, const size_t num)
{
  std::vector<double> out(num);
  const double max = *std::max_element(logits, logits + num);
  double sum = 0.0;
  for (size_t k = 0; k < num; ++k) {
    out[k] = std::exp(static_cast<double>(logits[k]) - max);
    sum += out[k];
  }
  for (auto & v : out) {
    v /= sum;
  }
  return out;
}

Postprocessor::Postprocessor(const ModelSpec & spec, const PostprocessParams & params)
: spec_(spec), params_(params)
{
}

std::vector<Postprocessor::PredictedPath> Postprocessor::to_predicted_paths(
  const QCNetOutput & output, const size_t target, const AgentMeta & meta,
  const TrackedObject & object) const
{
  const auto num_modes = static_cast<size_t>(spec_.num_modes);
  const auto num_future = static_cast<size_t>(spec_.num_future_steps);
  const auto probabilities = softmax(output.scores.data() + target * num_modes, num_modes);
  std::vector<size_t> order(num_modes);
  std::iota(order.begin(), order.end(), 0);
  std::stable_sort(order.begin(), order.end(), [&](const size_t a, const size_t b) {
    return probabilities[a] > probabilities[b];
  });

  // Target frame -> map frame: origin at the current position, x along the current heading.
  const double c = std::cos(meta.yaw);
  const double s = std::sin(meta.yaw);
  std::vector<PredictedPath> paths;
  for (const auto k : order) {
    if (probabilities[k] < params_.score_threshold) {
      continue;
    }
    std::vector<Eigen::Vector2d> waypoints;
    waypoints.reserve(num_future);
    for (size_t f = 0; f < num_future; ++f) {
      const auto idx = ((target * num_modes + k) * num_future + f) * 2;
      const double lx = output.trajectories[idx];
      const double ly = output.trajectories[idx + 1];
      waypoints.emplace_back(c * lx - s * ly + meta.x, s * lx + c * ly + meta.y);
    }
    paths.push_back(to_predicted_path(
      probabilities[k], waypoints, object, meta.yaw, spec_.time_step, params_.stationary_distance));
  }
  return paths;
}

Postprocessor::PredictedObjects Postprocessor::without_paths(const TrackedObjects & objects) const
{
  PredictedObjects out;
  out.header = objects.header;
  out.objects.reserve(objects.objects.size());
  for (const auto & object : objects.objects) {
    out.objects.push_back(from_tracked_object(object));
  }
  return out;
}

Postprocessor::PredictedObjects Postprocessor::process(
  const QCNetOutput & output, const PreprocessResult & pre, const TrackedObjects & objects) const
{
  // Agent id -> (row in the output, meta) for the targets.
  std::unordered_map<std::string, std::pair<size_t, const AgentMeta *>> targets;
  for (size_t t = 0; t < pre.input.target_index.size(); ++t) {
    const auto & meta = pre.agents[static_cast<size_t>(pre.input.target_index[t])];
    targets.emplace(meta.id, std::make_pair(t, &meta));
  }

  PredictedObjects out;
  out.header = objects.header;
  out.objects.reserve(objects.objects.size());
  for (const auto & object : objects.objects) {
    auto predicted = from_tracked_object(object);
    const auto it = targets.find(to_agent_id(object));
    if (it != targets.end()) {
      predicted.kinematics.predicted_paths =
        to_predicted_paths(output, it->second.first, *it->second.second, object);
    }
    out.objects.push_back(std::move(predicted));
  }
  return out;
}
}  // namespace autoware::qcnet
