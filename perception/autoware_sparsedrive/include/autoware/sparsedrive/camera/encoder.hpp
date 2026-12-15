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

#ifndef AUTOWARE__SPARSEDRIVE__CAMERA__ENCODER_HPP_
#define AUTOWARE__SPARSEDRIVE__CAMERA__ENCODER_HPP_

#include "autoware/sparsedrive/camera/camera_image.hpp"
#include "autoware/sparsedrive/visibility_control.hpp"

#include <autoware/tensorrt_common/tensorrt_common.hpp>

#include <cuda_runtime_api.h>

#include <string>
#include <vector>

namespace autoware::sparsedrive::camera
{

/**
 * @brief The image backbone camera encoder.
 *
 * The encoder reads one image per camera and offers its features to the detection head as
 * inputs named camera_*. No camera model exists yet, so the encoder is a placeholder whose
 * constructor throws.
 */
class SPARSEDRIVE_PUBLIC Encoder
{
public:
  /// @throws std::runtime_error Always, the camera encoder is not implemented.
  Encoder(
    const tensorrt_common::TrtCommonConfig & trt_config,
    const std::vector<std::string> & plugin_paths, cudaStream_t stream);

  /// Run the encoder on the images of every camera, in camera order.
  bool encode(const std::vector<CameraImageView> & images);

  /// Offer the camera_* features as inputs of a head engine.
  void add_head_inputs(
    std::vector<tensorrt_common::NetworkIO> & network_io,
    std::vector<tensorrt_common::ProfileDims> & profile_dims) const;

  /// Bind the camera_* features to a head engine offered add_head_inputs.
  void bind_head_inputs(tensorrt_common::TrtCommon & engine) const;

  /// Set the camera_* feature shapes of the frame on a head engine offered add_head_inputs.
  bool set_head_input_shapes(tensorrt_common::TrtCommon & engine) const;
};

}  // namespace autoware::sparsedrive::camera

#endif  // AUTOWARE__SPARSEDRIVE__CAMERA__ENCODER_HPP_
