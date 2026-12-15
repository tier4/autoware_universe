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

#ifndef AUTOWARE__SPARSEDRIVE__SPARSEDRIVE_CONFIG_HPP_
#define AUTOWARE__SPARSEDRIVE__SPARSEDRIVE_CONFIG_HPP_

#include "autoware/sparsedrive/architecture.hpp"
#include "autoware/sparsedrive/detection3d/head_config.hpp"
#include "autoware/sparsedrive/lidar/encoder_config.hpp"
#include "autoware/sparsedrive/motion/head_config.hpp"
#include "autoware/sparsedrive/online_map/head_config.hpp"
#include "autoware/sparsedrive/segmentation3d/head_config.hpp"
#include "autoware/sparsedrive/visibility_control.hpp"

#include <autoware/tensorrt_common/utils.hpp>

#include <optional>
#include <string>
#include <vector>

namespace autoware::sparsedrive
{

/// The lidar encoder and its engine.
struct LidarSettings
{
  lidar::EncoderConfig encoder;
  tensorrt_common::TrtCommonConfig trt;
};

/// The engine of the camera encoder, a placeholder while no camera model exists.
struct CameraSettings
{
  tensorrt_common::TrtCommonConfig trt;
};

/// The detection head and its engine.
struct Detection3DSettings
{
  detection3d::HeadConfig head;
  tensorrt_common::TrtCommonConfig trt;
};

/// The online map head and its engine.
struct OnlineMapSettings
{
  online_map::HeadConfig head;
  tensorrt_common::TrtCommonConfig trt;
};

/// The motion head and its engine.
struct MotionSettings
{
  motion::HeadConfig head;
  tensorrt_common::TrtCommonConfig trt;
};

/// The segmentation head and its engine.
struct Segmentation3DSettings
{
  segmentation3d::HeadConfig head;
  tensorrt_common::TrtCommonConfig trt;
};

/// The encoders and heads of one model. A component is set exactly when it is enabled.
struct SparseDriveConfig
{
  std::vector<std::string> plugin_paths;
  std::optional<LidarSettings> lidar;
  std::optional<CameraSettings> camera;
  std::optional<Detection3DSettings> detection3d;
  std::optional<MotionSettings> motion;
  std::optional<Segmentation3DSettings> segmentation3d;
  std::optional<OnlineMapSettings> online_map;

  /// The selection the set components make up.
  [[nodiscard]] Selection selection() const
  {
    return Selection{lidar.has_value(),  camera.has_value(),         detection3d.has_value(),
                     motion.has_value(), segmentation3d.has_value(), online_map.has_value()};
  }
};

}  // namespace autoware::sparsedrive

#endif  // AUTOWARE__SPARSEDRIVE__SPARSEDRIVE_CONFIG_HPP_
