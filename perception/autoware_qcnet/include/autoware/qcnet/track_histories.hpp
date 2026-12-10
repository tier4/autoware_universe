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

#ifndef AUTOWARE__QCNET__TRACK_HISTORIES_HPP_
#define AUTOWARE__QCNET__TRACK_HISTORIES_HPP_

#include "autoware/qcnet/agent_history.hpp"
#include "autoware/qcnet/heading_resolver.hpp"
#include "autoware/qcnet/types.hpp"

#include <autoware_perception_msgs/msg/tracked_objects.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include <string>
#include <unordered_map>
#include <vector>

namespace autoware::qcnet
{
/**
 * Timestamped observations of the ego and of every tracked object, with their resolved headings.
 * Objects not observed for `history_timeout` are forgotten.
 */
class TrackHistories
{
public:
  static constexpr const char * kEgoId = "ego";

  TrackHistories(
    const ModelSpec & spec, double max_interpolation_gap, double history_timeout,
    const HeadingParams & heading);

  /**
   * Add the ego observation and every object of `objects` at `stamp`, then forget stale objects.
   * When `stamp` is more than `history_timeout` older than the latest ego observation (time jumped
   * back), every history is forgotten first.
   * @return Ids whose heading convention was reversed by this update (their buffered headings are
   *   reversed too).
   */
  std::vector<std::string> update(
    const autoware_perception_msgs::msg::TrackedObjects & objects,
    const nav_msgs::msg::Odometry & odometry, double stamp);

  const AgentHistory & ego() const { return ego_; }
  const AgentHistory & at(const std::string & id) const { return tracks_.at(id); }
  const std::unordered_map<std::string, AgentHistory> & tracks() const { return tracks_; }

private:
  double keep_duration_;
  double history_timeout_;
  HeadingParams heading_;
  AgentHistory ego_;
  std::unordered_map<std::string, AgentHistory> tracks_;
  std::unordered_map<std::string, HeadingResolver> heading_resolvers_;
};
}  // namespace autoware::qcnet

#endif  // AUTOWARE__QCNET__TRACK_HISTORIES_HPP_
