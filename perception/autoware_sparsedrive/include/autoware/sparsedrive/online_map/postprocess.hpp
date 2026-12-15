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

#ifndef AUTOWARE__SPARSEDRIVE__ONLINE_MAP__POSTPROCESS_HPP_
#define AUTOWARE__SPARSEDRIVE__ONLINE_MAP__POSTPROCESS_HPP_

#include "autoware/sparsedrive/online_map/head_config.hpp"
#include "autoware/sparsedrive/visibility_control.hpp"

#include <array>
#include <cstddef>
#include <vector>

namespace autoware::sparsedrive::online_map
{

/// One decoded map element: its class, score and points, x and y in meters in the lidar frame.
struct Polyline
{
  std::size_t label{0};
  float score{0.0F};
  std::vector<std::array<float, 2>> points;
};

/// Decodes the polylines of the map head outputs on the host.
class SPARSEDRIVE_PUBLIC Postprocess
{
public:
  explicit Postprocess(const HeadConfig & config);

  /**
   * @brief Keep the num_output best scored (query, class) pairs, best first.
   *
   * The score of a pair is the sigmoid of its class logit. A pair at flat index i of the logits
   * reads query i / num_classes with label i % num_classes, and the polyline is the num_points x,
   * y points of that query. Pairs of equal score keep their index order.
   *
   * @param classification Class logits [num_anchor, num_classes].
   * @param prediction Polyline points [num_anchor, num_points x 2].
   */
  [[nodiscard]] std::vector<Polyline> decode(
    const float * classification, const float * prediction) const;

private:
  HeadConfig config_;
};

}  // namespace autoware::sparsedrive::online_map

#endif  // AUTOWARE__SPARSEDRIVE__ONLINE_MAP__POSTPROCESS_HPP_
