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

#ifndef AUTOWARE__SPARSEDRIVE__CAMERA__CAMERA_IMAGE_HPP_
#define AUTOWARE__SPARSEDRIVE__CAMERA__CAMERA_IMAGE_HPP_

#include <Eigen/Core>

#include <cstddef>
#include <cstdint>

namespace autoware::sparsedrive::camera
{

/// The image of one camera in device memory, borrowed for one model frame, with the intrinsics of
/// that camera. Row r starts at device_data + r * step_bytes. The owner keeps the memory valid
/// until the frame returns.
struct CameraImageView
{
  const std::uint8_t * device_data{nullptr};
  std::uint32_t width{0};
  std::uint32_t height{0};
  std::size_t step_bytes{0};
  Eigen::Matrix3d intrinsics{Eigen::Matrix3d::Identity()};
};

}  // namespace autoware::sparsedrive::camera

#endif  // AUTOWARE__SPARSEDRIVE__CAMERA__CAMERA_IMAGE_HPP_
