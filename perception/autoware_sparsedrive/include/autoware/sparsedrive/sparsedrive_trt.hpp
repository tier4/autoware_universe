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

#ifndef AUTOWARE__SPARSEDRIVE__SPARSEDRIVE_TRT_HPP_
#define AUTOWARE__SPARSEDRIVE__SPARSEDRIVE_TRT_HPP_

#include "autoware/sparsedrive/camera/camera_image.hpp"
#include "autoware/sparsedrive/camera/encoder.hpp"
#include "autoware/sparsedrive/detection3d/head.hpp"
#include "autoware/sparsedrive/lidar/encoder.hpp"
#include "autoware/sparsedrive/lidar/point_cloud_view.hpp"
#include "autoware/sparsedrive/logger.hpp"
#include "autoware/sparsedrive/motion/head.hpp"
#include "autoware/sparsedrive/online_map/head.hpp"
#include "autoware/sparsedrive/online_map/postprocess.hpp"
#include "autoware/sparsedrive/segmentation3d/head.hpp"
#include "autoware/sparsedrive/segmentation3d/output_cloud.hpp"
#include "autoware/sparsedrive/sparsedrive_config.hpp"
#include "autoware/sparsedrive/utils.hpp"
#include "autoware/sparsedrive/visibility_control.hpp"

#include <cuda_runtime_api.h>

#include <cstddef>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace autoware::sparsedrive
{

/// The sensor data of one model frame, borrowed until infer returns. The lidar cloud is set
/// exactly when the model reads lidar and the camera images hold one image per camera, in camera
/// order, exactly when it reads camera.
struct FrameInputs
{
  StampedEgoPose ego_pose;
  std::optional<lidar::PointCloudView> lidar_cloud;
  std::vector<camera::CameraImageView> camera_images;
};

/// The outputs a frame should produce.
struct FrameRequest
{
  bool objects{false};
  /// The map polylines. The detection and online map heads run together, as they share the
  /// temporal state, so either request runs both.
  bool online_map{false};
  /// The segmentation clouds to write, each sized by segmentation_output_capacity.
  segmentation3d::OutputCloudTargets clouds;
};

/// The outputs of one frame. The boxes are set when the detection head ran, the motion when the
/// motion head ran, the clouds hold the points written to every requested target.
struct FrameOutputs
{
  std::optional<std::vector<Box3D>> boxes;
  std::optional<motion::Result> motion;
  /// The num_output best scored polylines, set when the online map head ran.
  std::optional<std::vector<online_map::Polyline>> online_map;
  segmentation3d::OutputCloudSizes clouds;
  std::unordered_map<std::string, double> processing_times_ms;
};

/**
 * @brief The SparseDrive model: the enabled encoders, then the detection head with its temporal
 * memory, the online map head, the motion head and the segmentation head.
 *
 * The constructor parses every enabled graph and checks with validate_architecture that every
 * tensor a graph reads comes from an enabled component before it builds any engine.
 *
 * Detected boxes hold the track of their instance, -1 for an instance without a track. With a
 * motion head the motion holds the trajectories of the detected boxes, in box order.
 */
class SPARSEDRIVE_PUBLIC SparseDriveTRT
{
public:
  /// @param logger Sink of the frame warnings and errors, kept for the lifetime of the model.
  /// @throws std::runtime_error If the selection or the graphs do not make up the architecture.
  SparseDriveTRT(const SparseDriveConfig & config, std::shared_ptr<const Logger> logger);
  ~SparseDriveTRT();
  SparseDriveTRT(const SparseDriveTRT &) = delete;
  SparseDriveTRT & operator=(const SparseDriveTRT &) = delete;

  /// Run one frame. Returns false when a requested output could not be produced.
  bool infer(const FrameInputs & inputs, const FrameRequest & request, FrameOutputs & outputs);

  /// CUDA stream of the preprocessing and inference, the consumer stream of the input messages.
  [[nodiscard]] cudaStream_t stream() const { return stream_; }

  /// Points every segmentation cloud target must hold.
  /// @throws std::logic_error Without a segmentation head.
  [[nodiscard]] std::size_t segmentation_output_capacity() const;

  /// Point layout of the filtered segmentation cloud of an input layout.
  /// @throws std::logic_error Without a segmentation head.
  [[nodiscard]] lidar::CloudFormat filtered_cloud_format(lidar::CloudFormat input_format) const;

private:
  [[nodiscard]] const segmentation3d::Head & segmentation3d_head() const;

  // Declared first, the components keep a reference to it
  std::shared_ptr<const Logger> logger_;
  cudaStream_t stream_{nullptr};
  Selection selection_;
  std::unique_ptr<lidar::Encoder> lidar_encoder_ptr_{nullptr};
  std::unique_ptr<camera::Encoder> camera_encoder_ptr_{nullptr};
  std::unique_ptr<detection3d::Head> detection3d_head_ptr_{nullptr};
  std::unique_ptr<online_map::Head> online_map_head_ptr_{nullptr};
  std::unique_ptr<motion::Head> motion_head_ptr_{nullptr};
  std::unique_ptr<segmentation3d::Head> segmentation3d_head_ptr_{nullptr};
};

}  // namespace autoware::sparsedrive

#endif  // AUTOWARE__SPARSEDRIVE__SPARSEDRIVE_TRT_HPP_
