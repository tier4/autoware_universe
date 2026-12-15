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

#include "autoware/sparsedrive/sparsedrive_trt.hpp"

#include <autoware/cuda_utils/cuda_check_error.hpp>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace autoware::sparsedrive
{
namespace
{

/// The tensors a parsed graph declares, inputs and outputs, in declaration order.
std::vector<std::string> declared_tensor_names(const tensorrt_common::TrtCommon & engine)
{
  std::vector<std::string> names;
  const auto num_tensors = engine.getNbIOTensors();
  names.reserve(static_cast<std::size_t>(num_tensors));
  for (std::int32_t index = 0; index < num_tensors; ++index) {
    names.emplace_back(engine.getIOTensorName(index));
  }
  return names;
}

}  // namespace

SparseDriveTRT::SparseDriveTRT(
  const SparseDriveConfig & config, std::shared_ptr<const Logger> logger)
: logger_(std::move(logger)), selection_(config.selection())
{
  if (!logger_) {
    throw std::invalid_argument("The model needs a logger.");
  }
  validate_selection(selection_);

  // Every enabled graph is parsed first, so the architecture is checked before any engine is built
  const auto parse = [&config](const tensorrt_common::TrtCommonConfig & trt) {
    return std::make_unique<tensorrt_common::TrtCommon>(
      trt, std::make_shared<tensorrt_common::Profiler>(), config.plugin_paths);
  };
  std::unique_ptr<tensorrt_common::TrtCommon> lidar_engine;
  std::unique_ptr<tensorrt_common::TrtCommon> detection3d_engine;
  std::unique_ptr<tensorrt_common::TrtCommon> online_map_engine;
  std::unique_ptr<tensorrt_common::TrtCommon> motion_engine;
  std::unique_ptr<tensorrt_common::TrtCommon> segmentation3d_engine;
  GraphDeclarations declarations;
  const auto add_graph = [&declarations, &parse](
                           const Component component, const tensorrt_common::TrtCommonConfig & trt,
                           std::unique_ptr<tensorrt_common::TrtCommon> & engine) {
    engine = parse(trt);
    declarations.emplace(component, declared_tensor_names(*engine));
  };
  if (config.lidar) {
    add_graph(Component::LIDAR_ENCODER, config.lidar->trt, lidar_engine);
  }
  if (config.detection3d) {
    add_graph(Component::DETECTION3D_HEAD, config.detection3d->trt, detection3d_engine);
  }
  if (config.online_map) {
    add_graph(Component::ONLINE_MAP_HEAD, config.online_map->trt, online_map_engine);
  }
  if (config.motion) {
    add_graph(Component::MOTION_HEAD, config.motion->trt, motion_engine);
  }
  if (config.segmentation3d) {
    add_graph(Component::SEGMENTATION3D_HEAD, config.segmentation3d->trt, segmentation3d_engine);
  }
  validate_architecture(selection_, declarations);

  CHECK_CUDA_ERROR(cudaStreamCreate(&stream_));
  if (config.lidar) {
    lidar_encoder_ptr_ = std::make_unique<lidar::Encoder>(
      std::move(lidar_engine), config.lidar->encoder, stream_, *logger_);
  }
  if (config.camera) {
    camera_encoder_ptr_ =
      std::make_unique<camera::Encoder>(config.camera->trt, config.plugin_paths, stream_);
  }
  if (config.detection3d) {
    detection3d_head_ptr_ = std::make_unique<detection3d::Head>(
      std::move(detection3d_engine), config.detection3d->head, lidar_encoder_ptr_.get(),
      camera_encoder_ptr_.get(), stream_, *logger_);
  }
  if (config.online_map) {
    online_map_head_ptr_ = std::make_unique<online_map::Head>(
      std::move(online_map_engine), config.online_map->head, lidar_encoder_ptr_.get(),
      *detection3d_head_ptr_, stream_, *logger_);
  }
  if (config.motion) {
    motion_head_ptr_ = std::make_unique<motion::Head>(
      std::move(motion_engine), config.motion->head, *detection3d_head_ptr_,
      online_map_head_ptr_.get(), stream_, *logger_);
  }
  if (config.segmentation3d) {
    segmentation3d_head_ptr_ = std::make_unique<segmentation3d::Head>(
      std::move(segmentation3d_engine), config.segmentation3d->head, *lidar_encoder_ptr_, stream_,
      *logger_);
  }
}

SparseDriveTRT::~SparseDriveTRT()
{
  if (stream_) {
    CHECK_CUDA_ERROR(cudaStreamSynchronize(stream_));
    // The components release their buffers on the stream before it goes
    segmentation3d_head_ptr_.reset();
    motion_head_ptr_.reset();
    online_map_head_ptr_.reset();
    detection3d_head_ptr_.reset();
    camera_encoder_ptr_.reset();
    lidar_encoder_ptr_.reset();
    CHECK_CUDA_ERROR(cudaStreamDestroy(stream_));
  }
}

const segmentation3d::Head & SparseDriveTRT::segmentation3d_head() const
{
  if (!segmentation3d_head_ptr_) {
    throw std::logic_error("The model runs no segmentation head.");
  }
  return *segmentation3d_head_ptr_;
}

std::size_t SparseDriveTRT::segmentation_output_capacity() const
{
  return segmentation3d_head().output_capacity();
}

lidar::CloudFormat SparseDriveTRT::filtered_cloud_format(
  const lidar::CloudFormat input_format) const
{
  return segmentation3d_head().filtered_format(input_format);
}

bool SparseDriveTRT::infer(
  const FrameInputs & inputs, const FrameRequest & request, FrameOutputs & outputs)
{
  outputs = FrameOutputs{};
  if (selection_.use_lidar != inputs.lidar_cloud.has_value()) {
    throw std::invalid_argument(
      "A frame carries a lidar cloud exactly when the model reads lidar.");
  }
  if (selection_.use_camera && inputs.camera_images.empty()) {
    throw std::invalid_argument("A frame of a camera model carries the images of every camera.");
  }

  const bool run_segmentation3d = segmentation3d_head_ptr_ && request.clouds.any();
  // The online map head shares the temporal state of the detection head, so both run on every
  // frame either is asked for
  const bool run_detection3d =
    detection3d_head_ptr_ && (request.objects || (online_map_head_ptr_ && request.online_map));
  const bool run_online_map = online_map_head_ptr_ && run_detection3d;
  if (!run_segmentation3d && !run_detection3d) {
    return true;
  }

  // Preprocessing: the memory inputs of the detection head and the lidar voxels, serialization and
  // pooling metadata
  LapTimer timer;
  bool continues_stream = false;
  if (run_detection3d) {
    continues_stream = detection3d_head_ptr_->begin_frame(inputs.ego_pose);
  }
  if (lidar_encoder_ptr_) {
    const auto capture =
      run_segmentation3d ? segmentation3d_head_ptr_->source_capture() : lidar::SourceCapture{};
    if (!lidar_encoder_ptr_->preprocess(*inputs.lidar_cloud, capture)) {
      logger_->error("The lidar preprocessing failed.");
      return false;
    }
  }
  CHECK_CUDA_ERROR(cudaStreamSynchronize(stream_));
  outputs.processing_times_ms.emplace("debug/processing_time/preprocess_ms", timer.lap_ms());

  // Inference: the encoder engines and every head engine
  if (lidar_encoder_ptr_ && !lidar_encoder_ptr_->infer()) {
    logger_->error("The lidar encoder failed.");
    return false;
  }
  if (camera_encoder_ptr_ && !camera_encoder_ptr_->encode(inputs.camera_images)) {
    logger_->error("The camera encoder failed.");
    return false;
  }
  bool segmentation3d_ok = !run_segmentation3d;
  if (run_segmentation3d) {
    segmentation3d_ok = segmentation3d_head_ptr_->enqueue();
  }
  // The detection head, then the online map head, then the motion head reading both
  bool detection3d_ok = !run_detection3d;
  if (run_detection3d) {
    detection3d_ok = detection3d_head_ptr_->enqueue();
    if (detection3d_ok && run_online_map) {
      detection3d_ok = online_map_head_ptr_->enqueue();
    }
    if (detection3d_ok && motion_head_ptr_) {
      detection3d_ok = motion_head_ptr_->enqueue();
    }
    // A frame whose heads failed leaves every memory as it was
    if (detection3d_ok) {
      detection3d_head_ptr_->commit();
      if (run_online_map) {
        online_map_head_ptr_->commit();
      }
      if (motion_head_ptr_) {
        motion_head_ptr_->commit();
      }
    }
  }
  CHECK_CUDA_ERROR(cudaStreamSynchronize(stream_));
  outputs.processing_times_ms.emplace("debug/processing_time/inference_ms", timer.lap_ms());

  // Postprocessing: the segmentation clouds and the box, trajectory and polyline decoding

  if (segmentation3d_ok && run_segmentation3d) {
    segmentation3d_ok = segmentation3d_head_ptr_->post_process(request.clouds, outputs.clouds);
  }
  if (detection3d_ok && run_detection3d) {
    auto boxes = detection3d_head_ptr_->decode(continues_stream);
    if (motion_head_ptr_) {
      outputs.motion = motion_head_ptr_->decode(boxes);
    }
    outputs.boxes = std::move(boxes);
    if (run_online_map) {
      outputs.online_map = online_map_head_ptr_->decode();
    }
  }
  outputs.processing_times_ms.emplace("debug/processing_time/postprocess_ms", timer.lap_ms());

  if (!segmentation3d_ok) {
    logger_->error("The segmentation head failed.");
  }
  if (!detection3d_ok) {
    logger_->error("The detection, online map or motion head failed.");
  }
  return segmentation3d_ok && detection3d_ok;
}

}  // namespace autoware::sparsedrive
