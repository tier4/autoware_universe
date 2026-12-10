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

#include "autoware/qcnet/track_histories.hpp"

#include "autoware/qcnet/conversion.hpp"

#include <string>
#include <vector>

namespace autoware::qcnet
{
TrackHistories::TrackHistories(
  const ModelSpec & spec, const double max_interpolation_gap, const double history_timeout,
  const HeadingParams & heading)
: keep_duration_(
    spec.num_historical_steps * spec.time_step + max_interpolation_gap + history_timeout),
  history_timeout_(history_timeout),
  heading_(heading),
  ego_(kEgoId, AgentType::VEHICLE, keep_duration_)
{
}

std::vector<std::string> TrackHistories::update(
  const autoware_perception_msgs::msg::TrackedObjects & objects,
  const nav_msgs::msg::Odometry & odometry, const double stamp)
{
  std::vector<std::string> reversed;
  if (stamp < ego_.latest_stamp() - history_timeout_) {
    // Time jumped back (e.g. a replayed log): every buffered observation is in the future.
    ego_ = AgentHistory(kEgoId, AgentType::VEHICLE, keep_duration_);
    tracks_.clear();
    heading_resolvers_.clear();
  }
  ego_.push(to_observation(odometry));
  for (const auto & object : objects.objects) {
    const auto id = to_agent_id(object);
    auto it = tracks_.find(id);
    if (it == tracks_.end()) {
      it = tracks_.emplace(id, AgentHistory(id, to_agent_type(object), keep_duration_)).first;
    }
    it->second.set_type(to_agent_type(object));
    it->second.set_predictable(is_predictable(object));
    auto resolver = heading_resolvers_.try_emplace(id, heading_).first;
    const auto heading = resolver->second.update(object.kinematics, stamp);
    if (heading.reversed) {
      it->second.reverse_headings();
      reversed.push_back(id);
    }
    it->second.push(to_observation(object, stamp, heading.yaw));
  }
  for (auto it = tracks_.begin(); it != tracks_.end();) {
    if (it->second.latest_stamp() < stamp - history_timeout_) {
      heading_resolvers_.erase(it->first);
      it = tracks_.erase(it);
    } else {
      ++it;
    }
  }
  return reversed;
}
}  // namespace autoware::qcnet
