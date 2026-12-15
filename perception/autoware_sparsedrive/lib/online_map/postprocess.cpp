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

#include "autoware/sparsedrive/online_map/postprocess.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <numeric>
#include <vector>

namespace autoware::sparsedrive::online_map
{

Postprocess::Postprocess(const HeadConfig & config) : config_(config)
{
}

std::vector<Polyline> Postprocess::decode(
  const float * classification, const float * prediction) const
{
  const auto num_classes = config_.class_names_.size();
  const auto num_pairs = config_.num_anchor_ * num_classes;
  std::vector<float> scores(num_pairs);
  for (std::size_t index = 0; index < num_pairs; ++index) {
    scores[index] = 1.0F / (1.0F + std::exp(-classification[index]));
  }
  std::vector<std::size_t> order(num_pairs);
  std::iota(order.begin(), order.end(), std::size_t{0});
  const auto num_kept = std::min(config_.num_output_, num_pairs);
  std::partial_sort(
    order.begin(), order.begin() + static_cast<std::ptrdiff_t>(num_kept), order.end(),
    [&scores](const std::size_t lhs, const std::size_t rhs) {
      return scores[lhs] > scores[rhs] || (scores[lhs] == scores[rhs] && lhs < rhs);
    });

  std::vector<Polyline> polylines(num_kept);
  for (std::size_t rank = 0; rank < num_kept; ++rank) {
    const auto index = order[rank];
    const float * points = prediction + (index / num_classes) * config_.anchor_dim();
    auto & polyline = polylines[rank];
    polyline.label = index % num_classes;
    polyline.score = scores[index];
    polyline.points.resize(config_.num_points_);
    for (std::size_t point = 0; point < config_.num_points_; ++point) {
      polyline.points[point] = {points[point * 2], points[point * 2 + 1]};
    }
  }
  return polylines;
}

}  // namespace autoware::sparsedrive::online_map
