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

#ifndef AUTOWARE__TENSORRT_E2E__PROVIDERS__CAMERA_BEV_INPUT_PROVIDER_HPP_
#define AUTOWARE__TENSORRT_E2E__PROVIDERS__CAMERA_BEV_INPUT_PROVIDER_HPP_

#include "autoware/tensorrt_e2e/bev_feature/temporal_bev_cache.hpp"
#include "autoware/tensorrt_e2e/inference_engine.hpp"
#include "autoware/tensorrt_e2e/input_provider.hpp"
#include "autoware/tensorrt_e2e/preprocess/camera_view_resample.hpp"

#include <autoware/cuda_utils/cuda_unique_ptr.hpp>
#include <opencv2/core/mat.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>

#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <array>
#include <atomic>
#include <condition_variable>
#include <thread>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace autoware::tensorrt_e2e
{

/**
 * @class CameraBevInputProvider
 * @brief The camera ResWorld planner's perception: one frame's camera views -> its BEV map, kept and
 *        SE(2)-warped into the `[1, K, C, H, W]` history exactly as the LiDAR line's (`TemporalBevCache`),
 *        and, for a V-JEPA head, the view tokens of the last three frames.
 *
 * Reference time. The camera models trained on views whose shutters fire a fixed offset after the LiDAR frame the
 * BEV refers to (the taxi's front camera 50.4 ms, the others up to 116 ms; OnePlanner `camera_cache.py`). The
 * reference time of a frame is therefore its anchor (front) image's stamp minus that offset, and each other camera
 * contributes the image nearest `T + its offset`. The views' capture poses relative to T (`ref_from_capture`) and
 * their offsets (`dt_ms`) go to the graph as in training. No point cloud is read.
 *
 * Pacing. A frame's set is complete when every camera delivered its image for it (or a newer anchor arrived, and the
 * late cameras are absent); the provider then paces the node, and the planner runs at the newest odometry
 * (`planning_time`), the latency since T on `sensor_latency`.
 *
 * Views (`camera_bev.views`): per view, the camera it is cut from, the field of view of a centred crop (0: the
 * whole image), and the filter its training views were made with (`triangle`: swscale's antialiased bilinear,
 * `area`: OpenCV INTER_AREA). The graph's input is RGB 0..255; it normalises itself.
 *
 * Claimable tensors:
 * - `bev_feature_history` (name configurable) `[1, K, 512, 180, 180]`, device-resident.
 * - `camera_view_tokens` `[1, N, 1024]` when `camera_bev.tokens_model_path` is set, device-resident.
 * - `camera_view_token_history` `[1, K, N, 512]` for a DINOv3-tokenizer head: the BEV graph's per-frame
 *   `camera_view_token_content`, kept and selected over the frames exactly as the BEV history (not warped: the tokens
 *   are image-space), newest first; the planner graph adds each frame's slot position. Device-resident.
 */
class CameraBevInputProvider : public InputProviderInterface
{
public:
  CameraBevInputProvider(rclcpp::Node & node, tf2_ros::Buffer & tf_buffer);
  ~CameraBevInputProvider() override;
  CameraBevInputProvider(const CameraBevInputProvider &) = delete;
  CameraBevInputProvider & operator=(const CameraBevInputProvider &) = delete;

  std::string name() const override { return "camera_bev"; }
  bool uses_tf() const override { return true; }
  std::vector<std::string> claim_inputs(const std::vector<TensorSpec> & engine_inputs) override;
  void bind_stream(cudaStream_t stream) override { stream_ = stream; }
  bool pace(std::function<void()> on_data) override;
  bool collect(
    const EgoFrame & ego, const rclcpp::Time & now, TensorMap & inputs,
    std::string & error) override;
  void add_diagnostics(autoware_utils_diagnostics::DiagnosticsInterface & diagnostics) override;
  std::optional<rclcpp::Time> latest_input_stamp() const override;
  std::optional<uint64_t> received_count() const override
  {
    return received_.load(std::memory_order_relaxed);
  }

private:
  struct Image
  {
    rclcpp::Time stamp;
    cv::Mat bgr;  //!< decoded, possibly at 1 / decode_reduce of the native size
  };
  struct FrameSet
  {
    rclcpp::Time reference;  //!< T: the anchor's stamp minus its offset
    std::vector<std::shared_ptr<const Image>> images;  //!< per camera; null: absent
  };

  void on_image(size_t camera, const rclcpp::Time & stamp, cv::Mat bgr);
  //! One thread per camera: decode its newest compressed image (older undecoded ones are skipped) and file it.
  void decode_loop(size_t camera);
  //! Under `mutex_`: the newest unprocessed anchor's set, if it is complete or superseded.
  std::optional<FrameSet> take_set_locked();
  bool process_set(const FrameSet & set, const EgoFrame & ego, std::string & error);
  bool build_tokens(std::string & error);

  rclcpp::Node & node_;
  tf2_ros::Buffer & tf_buffer_;

  // Deployment parameters
  std::string history_tensor_name_;
  std::string tokens_tensor_name_;
  std::string bev_model_path_;
  std::string tokens_model_path_;
  std::string precision_;
  std::string tokens_precision_;
  std::string transport_;
  std::string ego_frame_;
  int64_t decode_reduce_{1};
  int64_t num_cameras_{0};
  std::vector<int64_t> view_cameras_;
  std::vector<double> view_crop_hfov_deg_;
  std::vector<ViewFilter> view_filters_;
  std::vector<int64_t> token_views_;
  std::vector<double> nominal_dt_ms_;
  double match_tolerance_ms_{30.0};
  double max_delay_ms_{400.0};
  bool shutter_{true};
  //! Run the token graph on every n-th camera frame and reuse its tokens in between (1: every frame, as trained).
  //! A deployment knob for a GPU that cannot fit the V-JEPA encoder in every tick.
  int64_t tokens_every_n_frames_{1};
  //! The BEV graph's float32 layers on TF32 (see InferenceEngine::Config::allow_tf32).
  bool allow_tf32_{true};
  TemporalBevCache::Config cache_config_;
  size_t max_workspace_size_{4ULL << 30U};

  // Engines and engine-derived shapes
  std::unique_ptr<InferenceEngine> bev_engine_;
  std::unique_ptr<InferenceEngine> tokens_engine_;
  std::vector<int64_t> history_shape_;
  std::vector<int64_t> tokens_shape_;
  int64_t view_height_{0};
  int64_t view_width_{0};
  std::unique_ptr<TemporalBevCache> cache_;

  // Subscriptions and their latched data
  std::vector<rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr> compressed_subs_;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr> raw_subs_;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr> info_subs_;
  std::vector<sensor_msgs::msg::CameraInfo::ConstSharedPtr> infos_;
  std::vector<std::deque<std::shared_ptr<const Image>>> images_;
  std::optional<rclcpp::Time> last_taken_reference_;
  std::optional<FrameSet> pending_;
  std::function<void()> on_data_;
  std::atomic<uint64_t> received_{0};
  struct Mailbox
  {
    std::mutex mutex;
    std::condition_variable cv;
    sensor_msgs::msg::CompressedImage::ConstSharedPtr latest;
  };
  std::vector<std::unique_ptr<Mailbox>> mailboxes_;
  std::vector<std::thread> decoders_;
  std::atomic<bool> stopping_{false};
  //! A set completed on a decoder thread; the executor's timer passes it to the node.
  std::atomic<bool> ready_{false};
  rclcpp::TimerBase::SharedPtr ready_timer_;
  mutable std::mutex mutex_;

  // Static extrinsics (camera -> ego), looked up once per camera
  std::vector<std::optional<std::array<float, 16>>> extrinsics_;

  // GPU pipeline
  cudaStream_t stream_{nullptr};
  bool owns_stream_{false};
  std::vector<autoware::cuda_utils::CudaUniquePtrHost<uint8_t[]>> pinned_sources_;
  std::vector<autoware::cuda_utils::CudaUniquePtr<uint8_t[]>> device_sources_;
  std::vector<size_t> source_bytes_;
  autoware::cuda_utils::CudaUniquePtr<float[]> d_views_;  //!< [V, 3, H, W]
  //! Per processed frame: its reference stamp and the token views' images ([Vt, 3, H, W]), newest first.
  std::deque<std::pair<double, size_t>> token_frames_;  //!< (stamp seconds, ring slot)
  std::vector<autoware::cuda_utils::CudaUniquePtr<float[]>> token_ring_;
  size_t token_ring_next_{0};
  autoware::cuda_utils::CudaUniquePtr<float[]> d_token_input_;  //!< [1, 3, Vt, 3, H, W]
  //! DINOv3 view-token content per processed frame (same ring discipline as the token views' images).
  std::string content_history_tensor_name_{"camera_view_token_history"};
  std::vector<int64_t> content_history_shape_;
  size_t content_elems_{0};
  std::deque<std::pair<double, size_t>> content_frames_;
  std::vector<autoware::cuda_utils::CudaUniquePtr<float[]>> content_ring_;
  size_t content_ring_next_{0};
  autoware::cuda_utils::CudaUniquePtr<float[]> d_content_history_;  //!< [1, K, N, 512]

  // Per-frame state
  std::optional<rclcpp::Time> processed_reference_;
  std::optional<rclcpp::Time> collected_reference_;
  uint64_t localization_generation_{0};
  const float * history_ptr_{nullptr};
  std::array<double, 4> history_target_pose_{};
  const float * tokens_ptr_{nullptr};
  std::optional<double> tokens_reference_;
  uint64_t absent_views_{0};
  double last_preprocess_ms_{0.0};
  uint64_t frames_since_tokens_{0};
  std::vector<float> token_present_;  //!< the newest processed frame's token views: 1 present, 0 absent
  //! GPU time of the last BEV / token graph run (queried in add_diagnostics, never waited for).
  cudaEvent_t bev_start_{nullptr}, bev_end_{nullptr}, tokens_start_{nullptr}, tokens_end_{nullptr};
};

}  // namespace autoware::tensorrt_e2e

#endif  // AUTOWARE__TENSORRT_E2E__PROVIDERS__CAMERA_BEV_INPUT_PROVIDER_HPP_
