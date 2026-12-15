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

#ifndef AUTOWARE__SPARSEDRIVE__SEGMENTATION3D__OUTPUT_CLOUD_HPP_
#define AUTOWARE__SPARSEDRIVE__SEGMENTATION3D__OUTPUT_CLOUD_HPP_

#include "autoware/sparsedrive/lidar/point_type.hpp"

#include <cstddef>
#include <cstdint>

namespace autoware::sparsedrive::segmentation3d
{

/// Class id of a point without a valid label.
inline constexpr std::uint8_t invalid_class_id = 255U;

/// A point of the segmented cloud: its position, class, class probability and normalized
/// entropy of the class distribution, NaN without a valid label.
struct SegmentedPoint
{
  float x;
  float y;
  float z;
  std::uint8_t class_id;
  float probability;
  float entropy;
};

/// A point of the visualization cloud, the color of its class packed into a float.
struct VisualizationPoint
{
  float x;
  float y;
  float z;
  float rgb;
};

/// Device buffers the segmentation clouds of a frame are written to, each of the capacity the
/// head reports, null for a cloud the frame does not produce. The owner keeps them valid until the
/// frame returns. The filtered cloud is laid out by the filtered format of the input format.
struct OutputCloudTargets
{
  SegmentedPoint * segmented{nullptr};
  VisualizationPoint * visualization{nullptr};
  std::uint8_t * filtered{nullptr};

  [[nodiscard]] bool any() const
  {
    return segmented != nullptr || visualization != nullptr || filtered != nullptr;
  }
};

/// Points written to every target of a frame.
struct OutputCloudSizes
{
  std::size_t segmented{0};
  std::size_t visualization{0};
  std::size_t filtered{0};
};

}  // namespace autoware::sparsedrive::segmentation3d

#endif  // AUTOWARE__SPARSEDRIVE__SEGMENTATION3D__OUTPUT_CLOUD_HPP_
