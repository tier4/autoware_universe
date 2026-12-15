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

#ifndef AUTOWARE__SPARSEDRIVE__DETECTION3D__HEAD_CONFIG_HPP_
#define AUTOWARE__SPARSEDRIVE__DETECTION3D__HEAD_CONFIG_HPP_

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace autoware::sparsedrive::detection3d
{

/// Classes, score thresholds and layout of the Sparse4D detection head.
///
/// The head has num_anchor queries of embed_dims channels, the num_temp_instances most confident
/// of them carried to the next frame. A gap to the last frame outside [min_time_interval,
/// max_time_interval] seconds restarts the memory, the first frame of a stream assumes
/// default_time_interval. A query starts a track once its score reaches track_birth_score.
/// detection_score_thresholds holds one threshold per distance bin and class, bin major.
class HeadConfig
{
public:
  HeadConfig(
    const std::vector<std::string> & detection_class_names,
    const std::vector<float> & distance_bin_upper_limits,
    const std::vector<float> & detection_score_thresholds, const std::int64_t num_anchor,
    const std::int64_t num_temp_instances, const std::int64_t embed_dims,
    const float default_time_interval, const float min_time_interval, const float max_time_interval,
    const float track_birth_score)
  {
    if (detection_class_names.empty()) {
      throw std::runtime_error("detection3d.class_names must not be empty.");
    }
    if (distance_bin_upper_limits.empty()) {
      throw std::runtime_error("distance_bin_upper_limits must not be empty.");
    }
    if (!std::is_sorted(distance_bin_upper_limits.begin(), distance_bin_upper_limits.end())) {
      throw std::runtime_error("distance_bin_upper_limits must be sorted.");
    }
    if (distance_bin_upper_limits.front() <= 0.0F) {
      throw std::runtime_error("distance_bin_upper_limits values must be positive.");
    }
    if (
      detection_score_thresholds.size() !=
      distance_bin_upper_limits.size() * detection_class_names.size()) {
      throw std::runtime_error(
        "detection_score_thresholds size must match distance bins x detection classes.");
    }
    if (!std::all_of(
          detection_score_thresholds.begin(), detection_score_thresholds.end(),
          [](float value) { return value >= 0.0F && value <= 1.0F; })) {
      throw std::runtime_error("detection_score_thresholds values must be between 0 and 1.");
    }
    if (num_anchor < 1 || embed_dims < 1) {
      throw std::runtime_error("num_anchor and embed_dims must be positive.");
    }
    if (num_temp_instances < 1 || num_temp_instances >= num_anchor) {
      throw std::runtime_error("num_temp_instances must be in [1, num_anchor).");
    }
    if (
      min_time_interval <= 0.0F || default_time_interval < min_time_interval ||
      max_time_interval < default_time_interval) {
      throw std::runtime_error("The time intervals must satisfy 0 < min <= default <= max.");
    }
    if (track_birth_score < 0.0F || track_birth_score > 1.0F) {
      throw std::runtime_error("track_birth_score must be between 0 and 1.");
    }
    detection_class_names_ = detection_class_names;
    distance_bin_upper_limits_ = distance_bin_upper_limits;
    detection_score_thresholds_ = detection_score_thresholds;
    num_anchor_ = static_cast<std::size_t>(num_anchor);
    num_temp_instances_ = static_cast<std::size_t>(num_temp_instances);
    embed_dims_ = static_cast<std::size_t>(embed_dims);
    default_time_interval_ = default_time_interval;
    min_time_interval_ = min_time_interval;
    max_time_interval_ = max_time_interval;
    track_birth_score_ = track_birth_score;
  }

  std::vector<std::string> detection_class_names_;
  std::vector<float> distance_bin_upper_limits_;
  std::vector<float> detection_score_thresholds_;
  std::size_t num_anchor_{};
  std::size_t num_temp_instances_{};
  std::size_t embed_dims_{};
  float default_time_interval_{};
  float min_time_interval_{};
  float max_time_interval_{};
  float track_birth_score_{};
};

}  // namespace autoware::sparsedrive::detection3d

#endif  // AUTOWARE__SPARSEDRIVE__DETECTION3D__HEAD_CONFIG_HPP_
