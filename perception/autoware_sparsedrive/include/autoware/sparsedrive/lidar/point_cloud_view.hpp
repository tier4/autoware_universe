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

#ifndef AUTOWARE__SPARSEDRIVE__LIDAR__POINT_CLOUD_VIEW_HPP_
#define AUTOWARE__SPARSEDRIVE__LIDAR__POINT_CLOUD_VIEW_HPP_

#include "autoware/sparsedrive/lidar/point_type.hpp"

#include <cstddef>
#include <cstdint>

namespace autoware::sparsedrive::lidar
{

/// A point cloud in device memory, borrowed for one model frame. The points are laid out by the
/// format, one after the other. The owner keeps the memory valid until the frame returns.
struct PointCloudView
{
  const std::uint8_t * device_data{nullptr};
  std::size_t num_points{0};
  CloudFormat format{CloudFormat::UNKNOWN};
};

}  // namespace autoware::sparsedrive::lidar

#endif  // AUTOWARE__SPARSEDRIVE__LIDAR__POINT_CLOUD_VIEW_HPP_
