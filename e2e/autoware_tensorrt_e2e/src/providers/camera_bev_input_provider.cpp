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

#include "autoware/tensorrt_e2e/providers/camera_bev_input_provider.hpp"

#include "autoware/tensorrt_e2e/input_provider_registry.hpp"
#include "autoware/tensorrt_e2e/preprocess/camera_view_geometry.hpp"

#include <Eigen/Geometry>
#include <autoware/cuda_utils/cuda_check_error.hpp>
#include <autoware/diffusion_planner/utils/utils.hpp>
#include <opencv2/imgcodecs.hpp>
#include <tf2_eigen/tf2_eigen.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace autoware::tensorrt_e2e
{

namespace dp = autoware::diffusion_planner;

namespace
{
constexpr int64_t LOG_THROTTLE_INTERVAL_MS = 5000;
constexpr size_t IMAGES_KEPT = 8;  // per camera: ~0.8 s at 10 Hz, more than any offset
constexpr int64_t TOKEN_FRAMES = 3;

std::array<double, 4> se2_pose(const geometry_msgs::msg::Pose & pose)
{
  const Eigen::Matrix4d m = dp::utils::pose_to_matrix4d(pose);
  const auto [c, s] = dp::utils::rotation_matrix_to_cos_sin(m.block<3, 3>(0, 0));
  return {pose.position.x, pose.position.y, static_cast<double>(c), static_cast<double>(s)};
}

//! base_link -> map at `stamp`, interpolated in the odometry history (linear position, slerp rotation).
std::optional<Eigen::Isometry3d> pose_at(
  const std::deque<nav_msgs::msg::Odometry> & history, const rclcpp::Time & stamp)
{
  if (history.empty()) return std::nullopt;
  const int64_t t = stamp.nanoseconds();
  auto to_iso = [](const geometry_msgs::msg::Pose & p) {
    Eigen::Isometry3d m = Eigen::Isometry3d::Identity();
    m.translation() << p.position.x, p.position.y, p.position.z;
    m.linear() = Eigen::Quaterniond(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z)
                   .normalized()
                   .toRotationMatrix();
    return m;
  };
  const auto stamp_of = [](const nav_msgs::msg::Odometry & o) {
    return rclcpp::Time(o.header.stamp).nanoseconds();
  };
  if (t <= stamp_of(history.front())) {
    // At most 50 ms before the oldest sample (the history covers seconds): hold it.
    return stamp_of(history.front()) - t <= 50000000LL ? std::optional(to_iso(history.front().pose.pose))
                                                        : std::nullopt;
  }
  for (size_t i = 1; i < history.size(); ++i) {
    const int64_t t1 = stamp_of(history[i]);
    if (t1 < t) continue;
    const int64_t t0 = stamp_of(history[i - 1]);
    const double a = t1 > t0 ? static_cast<double>(t - t0) / static_cast<double>(t1 - t0) : 0.0;
    const auto & p0 = history[i - 1].pose.pose;
    const auto & p1 = history[i].pose.pose;
    const Eigen::Quaterniond q0(p0.orientation.w, p0.orientation.x, p0.orientation.y, p0.orientation.z);
    const Eigen::Quaterniond q1(p1.orientation.w, p1.orientation.x, p1.orientation.y, p1.orientation.z);
    Eigen::Isometry3d m = Eigen::Isometry3d::Identity();
    m.translation() << p0.position.x + a * (p1.position.x - p0.position.x),
      p0.position.y + a * (p1.position.y - p0.position.y), p0.position.z + a * (p1.position.z - p0.position.z);
    m.linear() = q0.normalized().slerp(a, q1.normalized()).toRotationMatrix();
    return m;
  }
  // Newer than the newest sample: extrapolation is not done; at most 50 ms past it, hold it.
  return t - stamp_of(history.back()) <= 50000000LL ? std::optional(to_iso(history.back().pose.pose))
                                                     : std::nullopt;
}

ViewFilter parse_filter(const std::string & name)
{
  if (name == "triangle") return ViewFilter::kTriangle;
  if (name == "area") return ViewFilter::kArea;
  throw std::runtime_error("camera_bev.view_filters: 'triangle' or 'area', got '" + name + "'");
}

}  // namespace

CameraBevInputProvider::CameraBevInputProvider(rclcpp::Node & node, tf2_ros::Buffer & tf_buffer)
: node_(node), tf_buffer_(tf_buffer)
{
  history_tensor_name_ =
    node_.declare_parameter<std::string>("camera_bev.history_tensor", "bev_feature_history");
  tokens_tensor_name_ =
    node_.declare_parameter<std::string>("camera_bev.tokens_tensor", "camera_view_tokens");
  bev_model_path_ = node_.declare_parameter<std::string>("camera_bev.model_path", "");
  tokens_model_path_ = node_.declare_parameter<std::string>("camera_bev.tokens_model_path", "");
  precision_ = node_.declare_parameter<std::string>("camera_bev.precision", "fp16");
  tokens_precision_ = node_.declare_parameter<std::string>("camera_bev.tokens_precision", "fp16");
  transport_ = node_.declare_parameter<std::string>("camera_bev.transport", "compressed");
  ego_frame_ = node_.declare_parameter<std::string>("camera_bev.ego_frame", "base_link");
  decode_reduce_ = node_.declare_parameter<int64_t>("camera_bev.decode_reduce", 1);
  num_cameras_ = node_.declare_parameter<int64_t>("camera_bev.num_cameras", 5);
  view_cameras_ = node_.declare_parameter<std::vector<int64_t>>(
    "camera_bev.view_cameras", std::vector<int64_t>{0, 1, 2, 3, 4, 0});
  view_crop_hfov_deg_ = node_.declare_parameter<std::vector<double>>(
    "camera_bev.view_crop_hfov_deg", std::vector<double>{0, 0, 0, 0, 0, 62.0});
  for (const auto & f : node_.declare_parameter<std::vector<std::string>>(
         "camera_bev.view_filters",
         std::vector<std::string>{"triangle", "triangle", "triangle", "triangle", "triangle", "area"})) {
    view_filters_.push_back(parse_filter(f));
  }
  token_views_ = node_.declare_parameter<std::vector<int64_t>>(
    "camera_bev.token_views", std::vector<int64_t>{5, 1, 2});
  // The taxi's shutter offsets after the LiDAR frame, per camera: medians of 34,604 training frames (spread ~1 ms).
  nominal_dt_ms_ = node_.declare_parameter<std::vector<double>>(
    "camera_bev.nominal_dt_ms", std::vector<double>{51.3, 116.2, 50.2, 110.1, 92.6});
  match_tolerance_ms_ = node_.declare_parameter<double>("camera_bev.match_tolerance_ms", 30.0);
  max_delay_ms_ = node_.declare_parameter<double>("camera_bev.max_delay_ms", 400.0);
  shutter_ = node_.declare_parameter<bool>("camera_bev.shutter", true);
  tokens_every_n_frames_ = node_.declare_parameter<int64_t>("camera_bev.tokens_every_n_frames", 1);
  allow_tf32_ = node_.declare_parameter<bool>("camera_bev.allow_tf32", true);
  if (tokens_every_n_frames_ < 1) throw std::runtime_error("camera_bev.tokens_every_n_frames must be >= 1");
  cache_config_.frames = node_.declare_parameter<int64_t>("camera_bev.frames", 3);
  cache_config_.interval_seconds = node_.declare_parameter<double>("camera_bev.interval_seconds", 0.5);
  cache_config_.interval_tolerance_seconds =
    node_.declare_parameter<double>("camera_bev.interval_tolerance_seconds", 0.06);
  cache_config_.substitute_max_seconds =
    node_.declare_parameter<double>("camera_bev.substitute_max_seconds", 0.2);
  cache_config_.bev_half_extent_m = node_.declare_parameter<double>("camera_bev.bev_half_extent_m", 122.4);
  cache_config_.duplicate_current_on_warmup = false;
  if (node_.has_parameter("trt_workspace_mib")) {
    max_workspace_size_ =
      static_cast<size_t>(node_.get_parameter("trt_workspace_mib").as_int()) * 1024ULL * 1024ULL;
  }
  const size_t views = view_cameras_.size();
  if (num_cameras_ < 1 || views == 0 || view_crop_hfov_deg_.size() != views || view_filters_.size() != views ||
      static_cast<int64_t>(nominal_dt_ms_.size()) != num_cameras_) {
    throw std::runtime_error(
      "camera_bev: view_cameras, view_crop_hfov_deg and view_filters need one entry per view, "
      "nominal_dt_ms one per camera");
  }
  for (const auto c : view_cameras_) {
    if (c < 0 || c >= num_cameras_) throw std::runtime_error("camera_bev.view_cameras: camera out of range");
  }
  for (const auto v : token_views_) {
    if (v < 0 || v >= static_cast<int64_t>(views)) throw std::runtime_error("camera_bev.token_views: out of range");
  }
  if (transport_ != "compressed" && transport_ != "raw") {
    throw std::runtime_error("camera_bev.transport must be 'compressed' or 'raw'");
  }
  if (decode_reduce_ != 1 && decode_reduce_ != 2 && decode_reduce_ != 4) {
    throw std::runtime_error("camera_bev.decode_reduce must be 1, 2 or 4");
  }
  if (bev_model_path_.empty()) throw std::runtime_error("camera_bev.model_path is not set");
  images_.resize(num_cameras_);
  infos_.resize(num_cameras_);
  for (int64_t c = 0; c < num_cameras_; ++c) mailboxes_.push_back(std::make_unique<Mailbox>());
  extrinsics_.resize(num_cameras_);
}

CameraBevInputProvider::~CameraBevInputProvider()
{
  stopping_.store(true);
  for (auto & box : mailboxes_) box->cv.notify_all();
  for (auto & t : decoders_) {
    if (t.joinable()) t.join();
  }
  for (auto * e : {bev_start_, bev_end_, tokens_start_, tokens_end_}) {
    if (e) cudaEventDestroy(e);
  }
  if (owns_stream_ && stream_) {
    cudaStreamSynchronize(stream_);
    cudaStreamDestroy(stream_);
  }
}

std::vector<std::string> CameraBevInputProvider::claim_inputs(const std::vector<TensorSpec> & engine_inputs)
{
  if (!stream_) {
    CHECK_CUDA_ERROR(cudaStreamCreate(&stream_));
    owns_stream_ = true;
  }
  for (auto * e : {&bev_start_, &bev_end_, &tokens_start_, &tokens_end_}) {
    CHECK_CUDA_ERROR(cudaEventCreate(e));
  }
  std::vector<std::string> claimed;
  const auto * history = find_spec(engine_inputs, history_tensor_name_);
  if (!history) {
    throw std::runtime_error("camera_bev: the planner has no input '" + history_tensor_name_ + "'");
  }
  history_shape_ = history->shape;
  if (history_shape_.size() != 5 || history_shape_[1] != cache_config_.frames) {
    throw std::runtime_error(
      "camera_bev: '" + history_tensor_name_ + "' is " + shape_to_string(history_shape_) +
      ", expected [1, camera_bev.frames, C, H, W]");
  }
  claimed.push_back(history_tensor_name_);

  InferenceEngine::Config config;
  config.model_path = bev_model_path_;
  config.precision = precision_;
  config.max_workspace_size = max_workspace_size_;
  config.allow_tf32 = allow_tf32_;
  bev_engine_ = std::make_unique<InferenceEngine>(config);
  const auto * images = find_spec(bev_engine_->input_specs(), "camera_images");
  if (!images || images->shape.size() != 5 ||
      images->shape[1] != static_cast<int64_t>(view_cameras_.size())) {
    throw std::runtime_error("camera_bev: the BEV graph's camera_images is not [1, views, 3, H, W]");
  }
  view_height_ = images->shape[3];
  view_width_ = images->shape[4];
  const auto * feature = find_spec(bev_engine_->output_specs(), "bev_feature");
  if (!feature || feature->shape.size() != 4 || feature->shape[1] != history_shape_[2] ||
      feature->shape[2] != history_shape_[3] || feature->shape[3] != history_shape_[4]) {
    throw std::runtime_error("camera_bev: the BEV graph's bev_feature does not match the planner's history");
  }
  cache_ = std::make_unique<TemporalBevCache>(
    cache_config_, history_shape_[2], history_shape_[3], history_shape_[4]);
  const size_t view_elems = static_cast<size_t>(3 * view_height_ * view_width_);
  d_views_ = autoware::cuda_utils::make_unique<float[]>(view_elems * view_cameras_.size());

  if (const auto * history = find_spec(engine_inputs, content_history_tensor_name_)) {
    const auto * content = find_spec(bev_engine_->output_specs(), "camera_view_token_content");
    if (!content || history->shape.size() != 4 || history->shape[1] != cache_config_.frames ||
        content->num_elements() != history->shape[2] * history->shape[3]) {
      throw std::runtime_error(
        "camera_bev: the planner reads '" + content_history_tensor_name_ +
        "' but the BEV graph's camera_view_token_content does not match it");
    }
    content_history_shape_ = history->shape;
    content_elems_ = static_cast<size_t>(content->num_elements());
    const size_t ring = static_cast<size_t>(std::ceil((cache_config_.frames - 1) * cache_config_.interval_seconds * 10.0)) + 4;
    for (size_t i = 0; i < ring; ++i) {
      content_ring_.push_back(autoware::cuda_utils::make_unique<float[]>(content_elems_));
    }
    d_content_history_ = autoware::cuda_utils::make_unique<float[]>(content_elems_ * cache_config_.frames);
    claimed.push_back(content_history_tensor_name_);
  }
  if (const auto * tokens = find_spec(engine_inputs, tokens_tensor_name_)) {
    if (tokens_model_path_.empty()) {
      throw std::runtime_error(
        "camera_bev: the planner reads '" + tokens_tensor_name_ + "', but camera_bev.tokens_model_path is not set");
    }
    InferenceEngine::Config tconfig;
    tconfig.model_path = tokens_model_path_;
    tconfig.precision = tokens_precision_;
    tconfig.max_workspace_size = max_workspace_size_;
    tokens_engine_ = std::make_unique<InferenceEngine>(tconfig);
    const auto * jin = find_spec(tokens_engine_->input_specs(), "jepa_images");
    if (!jin || jin->shape.size() != 6 || jin->shape[1] != TOKEN_FRAMES ||
        jin->shape[2] != static_cast<int64_t>(token_views_.size()) || jin->shape[4] != view_height_ ||
        jin->shape[5] != view_width_) {
      throw std::runtime_error("camera_bev: the token graph's jepa_images does not match camera_bev.token_views");
    }
    const auto * out = find_spec(tokens_engine_->output_specs(), "camera_view_tokens");
    if (!out || out->num_elements() != tokens->num_elements()) {
      throw std::runtime_error("camera_bev: the token graph's output does not match the planner's tokens input");
    }
    tokens_shape_ = tokens->shape;
    const size_t frame_elems = view_elems * token_views_.size();
    // Enough frames for the history window plus the cadence's slack.
    const size_t ring = static_cast<size_t>(std::ceil(
                          (TOKEN_FRAMES - 1) * cache_config_.interval_seconds * 10.0)) + 4;
    for (size_t i = 0; i < ring; ++i) {
      token_ring_.push_back(autoware::cuda_utils::make_unique<float[]>(frame_elems));
    }
    d_token_input_ = autoware::cuda_utils::make_unique<float[]>(frame_elems * TOKEN_FRAMES);
    claimed.push_back(tokens_tensor_name_);
  }

  // Subscriptions last: nothing arrives before the pipeline can take it.
  for (int64_t c = 0; c < num_cameras_; ++c) {
    const std::string prefix = "~/input/camera" + std::to_string(c);
    if (transport_ == "compressed") {
      compressed_subs_.push_back(node_.create_subscription<sensor_msgs::msg::CompressedImage>(
        prefix + "/image/compressed", rclcpp::SensorDataQoS().keep_last(2),
        [this, c](const sensor_msgs::msg::CompressedImage::ConstSharedPtr msg) {
          // Only hand it over: decoding five 5-megapixel JPEGs a frame on the executor would hold back the
          // odometry callbacks behind it, and the capture poses would then fall past the ego history.
          received_.fetch_add(1, std::memory_order_relaxed);
          auto & box = mailboxes_[c];
          {
            std::lock_guard<std::mutex> lock(box->mutex);
            box->latest = msg;
          }
          box->cv.notify_one();
        }));
    } else {
      raw_subs_.push_back(node_.create_subscription<sensor_msgs::msg::Image>(
        prefix + "/image", rclcpp::SensorDataQoS().keep_last(2),
        [this, c](const sensor_msgs::msg::Image::ConstSharedPtr msg) {
          received_.fetch_add(1, std::memory_order_relaxed);
          if (msg->encoding != "bgr8") {
            RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), LOG_THROTTLE_INTERVAL_MS,
                                 "camera%ld: encoding %s, need bgr8", c, msg->encoding.c_str());
            return;
          }
          cv::Mat view(static_cast<int>(msg->height), static_cast<int>(msg->width), CV_8UC3,
                       const_cast<uint8_t *>(msg->data.data()), msg->step);
          on_image(static_cast<size_t>(c), rclcpp::Time(msg->header.stamp), view.clone());
        }));
    }
    info_subs_.push_back(node_.create_subscription<sensor_msgs::msg::CameraInfo>(
      prefix + "/camera_info", rclcpp::SensorDataQoS().keep_last(1),
      [this, c](const sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        infos_[c] = msg;
      }));
  }
  if (transport_ == "compressed") {
    for (int64_t c = 0; c < num_cameras_; ++c) {
      decoders_.emplace_back([this, c] { decode_loop(static_cast<size_t>(c)); });
    }
  }
  // A complete set is handed to the node on its executor (the tick reads state only the executor writes).
  ready_timer_ = node_.create_wall_timer(std::chrono::milliseconds(5), [this] {
    if (ready_.exchange(false, std::memory_order_acq_rel) && on_data_) on_data_();
  });
  pinned_sources_.resize(num_cameras_);
  device_sources_.resize(num_cameras_);
  source_bytes_.assign(num_cameras_, 0);
  RCLCPP_INFO(
    node_.get_logger(), "camera_bev: %zu views at %ldx%ld from %ld cameras (%s), tokens: %s",
    view_cameras_.size(), view_width_, view_height_, num_cameras_, transport_.c_str(),
    tokens_engine_ ? "yes" : "no");
  return claimed;
}

bool CameraBevInputProvider::pace(std::function<void()> on_data)
{
  on_data_ = std::move(on_data);
  return true;
}

void CameraBevInputProvider::on_image(const size_t camera, const rclcpp::Time & stamp, cv::Mat bgr)
{
  bool ready = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    auto & queue = images_[camera];
    if (!queue.empty() && stamp <= queue.back()->stamp) return;  // duplicate or out of order
    queue.push_back(std::make_shared<const Image>(Image{stamp, std::move(bgr)}));
    while (queue.size() > IMAGES_KEPT) queue.pop_front();
    if (auto set = take_set_locked()) {
      pending_ = std::move(set);
      ready = true;
    }
  }
  if (ready) ready_.store(true, std::memory_order_release);
}

void CameraBevInputProvider::decode_loop(const size_t camera)
{
  auto & box = *mailboxes_[camera];
  const int flags = decode_reduce_ == 1   ? cv::IMREAD_COLOR
                    : decode_reduce_ == 2 ? cv::IMREAD_REDUCED_COLOR_2
                                          : cv::IMREAD_REDUCED_COLOR_4;
  while (true) {
    sensor_msgs::msg::CompressedImage::ConstSharedPtr msg;
    {
      std::unique_lock<std::mutex> lock(box.mutex);
      box.cv.wait(lock, [&] { return stopping_.load() || box.latest != nullptr; });
      if (stopping_.load()) return;
      msg = std::move(box.latest);
      box.latest.reset();
    }
    cv::Mat bgr = cv::imdecode(
      cv::Mat(1, static_cast<int>(msg->data.size()), CV_8UC1, const_cast<uint8_t *>(msg->data.data())), flags);
    if (bgr.empty()) {
      RCLCPP_WARN_THROTTLE(
        node_.get_logger(), *node_.get_clock(), LOG_THROTTLE_INTERVAL_MS, "camera%zu: undecodable image", camera);
      continue;
    }
    on_image(camera, rclcpp::Time(msg->header.stamp), std::move(bgr));
  }
}

std::optional<CameraBevInputProvider::FrameSet> CameraBevInputProvider::take_set_locked()
{
  const auto & anchors = images_[0];
  // Oldest unprocessed anchor first: a set completes in anchor order.
  for (size_t a = 0; a < anchors.size(); ++a) {
    const auto & anchor = anchors[a];
    const rclcpp::Time reference =
      anchor->stamp - rclcpp::Duration::from_nanoseconds(static_cast<int64_t>(nominal_dt_ms_[0] * 1e6));
    if (last_taken_reference_ && reference <= *last_taken_reference_) continue;
    const bool superseded = a + 1 < anchors.size();
    FrameSet set{reference, std::vector<std::shared_ptr<const Image>>(num_cameras_)};
    bool complete = true;
    for (int64_t c = 0; c < num_cameras_; ++c) {
      const double want_ns = reference.nanoseconds() + nominal_dt_ms_[c] * 1e6;
      double best = match_tolerance_ms_ * 1e6;
      for (const auto & image : images_[c]) {
        const double d = std::abs(static_cast<double>(image->stamp.nanoseconds()) - want_ns);
        if (d <= best) {
          best = d;
          set.images[c] = image;
        }
      }
      complete = complete && set.images[c] != nullptr;
    }
    if (complete || superseded) {
      last_taken_reference_ = reference;
      return set;
    }
    return std::nullopt;  // wait for this anchor's late cameras
  }
  return std::nullopt;
}

std::optional<rclcpp::Time> CameraBevInputProvider::latest_input_stamp() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (pending_) return pending_->reference;
  return collected_reference_;
}

bool CameraBevInputProvider::process_set(const FrameSet & set, const EgoFrame & ego, std::string & error)
{
  const auto start = std::chrono::steady_clock::now();
  const size_t views = view_cameras_.size();
  std::vector<sensor_msgs::msg::CameraInfo::ConstSharedPtr> infos;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    infos = infos_;
  }
  const auto t_ref = pose_at(ego.reference_history, set.reference);
  if (!t_ref) {
    error = "camera_bev: no odometry at the frame's reference time";
    return false;
  }
  const Eigen::Isometry3d ref_inv = t_ref->inverse();
  std::vector<float> intrinsics(views * 9, 0.0f), camera2ego(views * 16, 0.0f), ref_from_capture(views * 16, 0.0f),
    dt_ms(views, 0.0f), present(views, 0.0f);
  const size_t view_elems = static_cast<size_t>(3 * view_height_ * view_width_);
  absent_views_ = 0;
  for (int64_t c = 0; c < num_cameras_; ++c) {
    const auto & image = set.images[c];
    if (!image) continue;
    const auto & bgr = image->bgr;
    const size_t bytes = bgr.total() * bgr.elemSize();
    if (source_bytes_[c] < bytes) {
      pinned_sources_[c] = autoware::cuda_utils::make_unique_host<uint8_t[]>(bytes, cudaHostAllocDefault);
      device_sources_[c] = autoware::cuda_utils::make_unique<uint8_t[]>(bytes);
      source_bytes_[c] = bytes;
    }
    if (bgr.isContinuous()) {
      std::memcpy(pinned_sources_[c].get(), bgr.data, bytes);
    } else {
      for (int r = 0; r < bgr.rows; ++r) {
        std::memcpy(pinned_sources_[c].get() + r * bgr.cols * 3, bgr.ptr(r), bgr.cols * 3);
      }
    }
    CHECK_CUDA_ERROR(cudaMemcpyAsync(
      device_sources_[c].get(), pinned_sources_[c].get(), bytes, cudaMemcpyHostToDevice, stream_));
  }
  for (size_t v = 0; v < views; ++v) {
    const int64_t c = view_cameras_[v];
    const auto & image = set.images[c];
    const auto & info = infos[c];
    float * out = d_views_.get() + v * view_elems;
    if (!image || !info) {
      // An absent view: zeros, present 0 (the graph drops its lift, as in training).
      CHECK_CUDA_ERROR(cudaMemsetAsync(out, 0, view_elems * sizeof(float), stream_));
      ++absent_views_;
      continue;
    }
    if (!extrinsics_[c]) {
      try {
        const auto tf = tf_buffer_.lookupTransform(ego_frame_, info->header.frame_id, tf2::TimePointZero);
        const Eigen::Matrix4f m = tf2::transformToEigen(tf.transform).matrix().cast<float>();
        std::array<float, 16> flat{};
        for (int r = 0; r < 4; ++r)
          for (int col = 0; col < 4; ++col) flat[r * 4 + col] = m(r, col);
        extrinsics_[c] = flat;
      } catch (const tf2::TransformException & e) {
        error = std::string("camera_bev: no transform ") + ego_frame_ + " <- " + info->header.frame_id + ": " + e.what();
        return false;
      }
    }
    const int64_t native_w = static_cast<int64_t>(info->width), native_h = static_cast<int64_t>(info->height);
    // The training views are cut from rectified images whose intrinsics are camera_info's P (the T4 converter
    // undistorts K, D -> P and records P with zero distortion): the view geometry is P's. A camera already
    // rectified (zero distortion) has P = K.
    const bool distorted = std::any_of(info->d.begin(), info->d.end(), [](double d) { return d != 0.0; });
    if (distorted && info->distortion_model != "plumb_bob") {
      error = "camera_bev: camera" + std::to_string(c) + " has distortion model " + info->distortion_model +
              "; only plumb_bob is rectified";
      return false;
    }
    std::array<double, 9> k{};
    if (distorted) {
      for (int r = 0; r < 3; ++r)
        for (int col = 0; col < 3; ++col) k[r * 3 + col] = info->p[r * 4 + col];
    } else {
      std::copy(info->k.begin(), info->k.end(), k.begin());
    }
    const std::array<int64_t, 4> box =
      view_crop_hfov_deg_[v] > 0.0
        ? camera_view::crop_box(k, native_w, native_h, view_crop_hfov_deg_[v], view_width_, view_height_)
        : std::array<int64_t, 4>{0, 0, native_w, native_h};
    const auto kv = camera_view::view_intrinsic(k, box, view_width_, view_height_);
    for (int i = 0; i < 9; ++i) intrinsics[v * 9 + i] = static_cast<float>(kv[i]);
    std::copy(extrinsics_[c]->begin(), extrinsics_[c]->end(), camera2ego.begin() + v * 16);
    // The decoded image may be reduced: the box in its pixels.
    const double rx = static_cast<double>(image->bgr.cols) / static_cast<double>(native_w);
    const double ry = static_cast<double>(image->bgr.rows) / static_cast<double>(native_h);
    ViewResample resample;
    resample.src = device_sources_[c].get();
    resample.src_width = image->bgr.cols;
    resample.src_height = image->bgr.rows;
    resample.src_pitch = image->bgr.cols * 3;
    resample.filter = view_filters_[v];
    if (distorted) {
      // The box and filter in rectified native pixels; every tap read from the raw image through K, D.
      resample.rectify = true;
      resample.native_width = static_cast<int32_t>(native_w);
      resample.native_height = static_cast<int32_t>(native_h);
      resample.x0 = static_cast<float>(box[0]);
      resample.y0 = static_cast<float>(box[1]);
      resample.x1 = static_cast<float>(box[2]);
      resample.y1 = static_cast<float>(box[3]);
      resample.p_fx = static_cast<float>(info->p[0]);
      resample.p_cx = static_cast<float>(info->p[2]);
      resample.p_fy = static_cast<float>(info->p[5]);
      resample.p_cy = static_cast<float>(info->p[6]);
      resample.k_fx = static_cast<float>(info->k[0]);
      resample.k_cx = static_cast<float>(info->k[2]);
      resample.k_fy = static_cast<float>(info->k[4]);
      resample.k_cy = static_cast<float>(info->k[5]);
      const auto coeff = [&](size_t i) { return i < info->d.size() ? static_cast<float>(info->d[i]) : 0.0f; };
      resample.k1 = coeff(0);
      resample.k2 = coeff(1);
      resample.p1 = coeff(2);
      resample.p2 = coeff(3);
      resample.k3 = coeff(4);
      resample.raw_scale_x = static_cast<float>(rx);
      resample.raw_scale_y = static_cast<float>(ry);
    } else {
      // The decoded image may be reduced: the box in its pixels.
      resample.x0 = static_cast<float>(box[0] * rx);
      resample.y0 = static_cast<float>(box[1] * ry);
      resample.x1 = static_cast<float>(box[2] * rx);
      resample.y1 = static_cast<float>(box[3] * ry);
    }
    CHECK_CUDA_ERROR(
      launch_camera_view_resample(resample, out, static_cast<int32_t>(view_width_), static_cast<int32_t>(view_height_), stream_));
    Eigen::Matrix4d rfc = Eigen::Matrix4d::Identity();
    if (shutter_) {
      const auto t_cap = pose_at(ego.reference_history, image->stamp);
      if (!t_cap) {
        const auto stamp_s = [](const nav_msgs::msg::Odometry & o) { return rclcpp::Time(o.header.stamp).seconds(); };
        error = "camera_bev: no odometry at camera" + std::to_string(c) + "'s capture time " +
                std::to_string(image->stamp.seconds()) + " (history " +
                (ego.reference_history.empty()
                   ? std::string("empty")
                   : std::to_string(stamp_s(ego.reference_history.front())) + " .. " +
                       std::to_string(stamp_s(ego.reference_history.back()))) +
                ", " + std::to_string(ego.reference_history.size()) + " samples)";
        return false;
      }
      rfc = (ref_inv * *t_cap).matrix();
      dt_ms[v] = static_cast<float>((image->stamp - set.reference).seconds() * 1e3);
    }
    for (int r = 0; r < 4; ++r)
      for (int col = 0; col < 4; ++col) ref_from_capture[v * 16 + r * 4 + col] = static_cast<float>(rfc(r, col));
    present[v] = 1.0f;
  }
  const int64_t nv = static_cast<int64_t>(views);
  token_present_.assign(token_views_.size(), 0.0f);
  for (size_t i = 0; i < token_views_.size(); ++i) token_present_[i] = present[token_views_[i]];
  TensorMap inputs;
  inputs["camera_images"] = Tensor::from_device({1, nv, 3, view_height_, view_width_}, d_views_.get());
  inputs["camera_intrinsics"] = Tensor::from_host({1, nv, 3, 3}, std::move(intrinsics));
  inputs["camera2ego"] = Tensor::from_host({1, nv, 4, 4}, std::move(camera2ego));
  inputs["camera_ref_from_capture"] = Tensor::from_host({1, nv, 4, 4}, std::move(ref_from_capture));
  inputs["camera_dt_ms"] = Tensor::from_host({1, nv}, std::move(dt_ms));
  inputs["camera_present"] = Tensor::from_host({1, nv}, std::move(present));
  CHECK_CUDA_ERROR(cudaEventRecord(bev_start_, stream_));
  if (const std::string e = bev_engine_->enqueue_device(inputs, stream_); !e.empty()) {
    error = "camera_bev: BEV graph: " + e;
    return false;
  }
  CHECK_CUDA_ERROR(cudaEventRecord(bev_end_, stream_));
  const auto insert = cache_->insert(
    bev_engine_->device_output("bev_feature"), se2_pose(ego.sensor_pose), set.reference, stream_);
  if (insert == TemporalBevCache::InsertResult::kGapReset || insert == TemporalBevCache::InsertResult::kPoseReset) {
    RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), LOG_THROTTLE_INTERVAL_MS,
                         "Time/localization discontinuity: camera BEV cache reset");
    token_frames_.clear();
    content_frames_.clear();
  }
  if (!content_ring_.empty()) {
    const size_t slot = content_ring_next_++ % content_ring_.size();
    CHECK_CUDA_ERROR(cudaMemcpyAsync(
      content_ring_[slot].get(), bev_engine_->device_output("camera_view_token_content"),
      content_elems_ * sizeof(float), cudaMemcpyDeviceToDevice, stream_));
    content_frames_.erase(
      std::remove_if(content_frames_.begin(), content_frames_.end(), [slot](const auto & f) { return f.second == slot; }),
      content_frames_.end());
    content_frames_.emplace_front(set.reference.seconds(), slot);
  }
  if (tokens_engine_) {
    const size_t frame_elems = view_elems * token_views_.size();
    const size_t slot = token_ring_next_++ % token_ring_.size();
    for (size_t i = 0; i < token_views_.size(); ++i) {
      CHECK_CUDA_ERROR(cudaMemcpyAsync(
        token_ring_[slot].get() + i * view_elems, d_views_.get() + token_views_[i] * view_elems,
        view_elems * sizeof(float), cudaMemcpyDeviceToDevice, stream_));
    }
    (void)frame_elems;
    // The slot about to be overwritten leaves the index first.
    token_frames_.erase(
      std::remove_if(token_frames_.begin(), token_frames_.end(), [slot](const auto & f) { return f.second == slot; }),
      token_frames_.end());
    token_frames_.emplace_front(set.reference.seconds(), slot);
  }
  last_preprocess_ms_ =
    std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
  return true;
}

bool CameraBevInputProvider::build_tokens(std::string & error)
{
  std::vector<double> stamps;
  for (const auto & f : token_frames_) stamps.push_back(f.first);
  const auto picks = TemporalBevCache::select_history_slots(
    stamps, TOKEN_FRAMES, cache_config_.interval_seconds, cache_config_.interval_tolerance_seconds,
    cache_config_.substitute_max_seconds);
  const size_t view_elems = static_cast<size_t>(3 * view_height_ * view_width_);
  const size_t frame_elems = view_elems * token_views_.size();
  for (int64_t k = 0; k < TOKEN_FRAMES; ++k) {
    if (picks[k] < 0) {
      error = "camera_bev: view-token history incomplete";
      return false;
    }
    CHECK_CUDA_ERROR(cudaMemcpyAsync(
      d_token_input_.get() + k * frame_elems, token_ring_[token_frames_[picks[k]].second].get(),
      frame_elems * sizeof(float), cudaMemcpyDeviceToDevice, stream_));
  }
  const int64_t nt = static_cast<int64_t>(token_views_.size());
  TensorMap inputs;
  inputs["jepa_images"] = Tensor::from_device({1, TOKEN_FRAMES, nt, 3, view_height_, view_width_}, d_token_input_.get());
  // Whether the newest frame's token views exist (training: present[:, 0]).
  inputs["jepa_present"] = Tensor::from_host({1, nt}, token_present_);
  CHECK_CUDA_ERROR(cudaEventRecord(tokens_start_, stream_));
  if (const std::string e = tokens_engine_->enqueue_device(inputs, stream_); !e.empty()) {
    error = "camera_bev: token graph: " + e;
    return false;
  }
  CHECK_CUDA_ERROR(cudaEventRecord(tokens_end_, stream_));
  tokens_ptr_ = tokens_engine_->device_output("camera_view_tokens");
  return true;
}

bool CameraBevInputProvider::collect(
  const EgoFrame & ego, const rclcpp::Time & now, TensorMap & inputs, std::string & error)
{
  std::optional<FrameSet> set;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    set = pending_;
  }
  if (!set) {
    error = "camera_bev: no complete camera set yet";
    return false;
  }
  const double delay_ms = (now - set->reference).seconds() * 1e3;
  if (delay_ms > max_delay_ms_) {
    error = "camera_bev: camera set stale (" + std::to_string(delay_ms) + " ms)";
    return false;
  }
  if (localization_generation_ != ego.localization_generation) {
    cache_->reset();
    token_frames_.clear();
    content_frames_.clear();
    history_ptr_ = nullptr;
    tokens_reference_.reset();
    localization_generation_ = ego.localization_generation;
  }
  if (!processed_reference_ || *processed_reference_ != set->reference) {
    if (!process_set(*set, ego, error)) return false;
    processed_reference_ = set->reference;
    history_ptr_ = nullptr;
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    collected_reference_ = set->reference;
    if (pending_ && pending_->reference == set->reference) pending_.reset();
  }
  if (!cache_->ready()) {
    error = "camera_bev: BEV history incomplete (" + std::to_string(cache_->cached_frames()) + " maps)";
    return false;
  }
  const auto target_pose = se2_pose(ego.odometry.pose.pose);
  if (!history_ptr_ || target_pose != history_target_pose_) {
    history_ptr_ = cache_->build_history(stream_, target_pose);
    history_target_pose_ = target_pose;
  }
  inputs[history_tensor_name_] = Tensor::from_device(history_shape_, history_ptr_);
  if (!content_ring_.empty()) {
    std::vector<double> stamps;
    for (const auto & f : content_frames_) stamps.push_back(f.first);
    const auto picks = TemporalBevCache::select_history_slots(
      stamps, cache_config_.frames, cache_config_.interval_seconds, cache_config_.interval_tolerance_seconds,
      cache_config_.substitute_max_seconds);
    for (int64_t k = 0; k < cache_config_.frames; ++k) {
      if (picks[k] < 0) {
        error = "camera_bev: view-token content history incomplete";
        return false;
      }
      CHECK_CUDA_ERROR(cudaMemcpyAsync(
        d_content_history_.get() + k * content_elems_, content_ring_[content_frames_[picks[k]].second].get(),
        content_elems_ * sizeof(float), cudaMemcpyDeviceToDevice, stream_));
    }
    inputs[content_history_tensor_name_] = Tensor::from_device(content_history_shape_, d_content_history_.get());
  }
  if (tokens_engine_) {
    if (!tokens_reference_ || *tokens_reference_ != set->reference.seconds()) {
      // A new camera frame: the token graph runs on every n-th one (1: each, as trained).
      if (!tokens_ptr_ || ++frames_since_tokens_ >= static_cast<uint64_t>(tokens_every_n_frames_)) {
        if (!build_tokens(error)) return false;
        frames_since_tokens_ = 0;
      }
      tokens_reference_ = set->reference.seconds();
    }
    inputs[tokens_tensor_name_] = Tensor::from_device(tokens_shape_, tokens_ptr_);
  }
  return true;
}

void CameraBevInputProvider::add_diagnostics(autoware_utils_diagnostics::DiagnosticsInterface & diagnostics)
{
  diagnostics.add_key_value("camera_bev.absent_views", static_cast<int64_t>(absent_views_));
  diagnostics.add_key_value("camera_bev.preprocess_host_ms", last_preprocess_ms_);
  if (cache_) diagnostics.add_key_value("camera_bev.cache_device_bytes", static_cast<int64_t>(cache_->device_bytes()));
  const auto elapsed = [](cudaEvent_t a, cudaEvent_t b) {
    float ms = -1.0f;
    if (a && b && cudaEventQuery(b) == cudaSuccess) cudaEventElapsedTime(&ms, a, b);
    return static_cast<double>(ms);
  };
  diagnostics.add_key_value("camera_bev.bev_graph_gpu_ms", elapsed(bev_start_, bev_end_));
  if (tokens_engine_) diagnostics.add_key_value("camera_bev.token_graph_gpu_ms", elapsed(tokens_start_, tokens_end_));
}

TENSORRT_E2E_REGISTER_INPUT_PROVIDER(
  "camera_bev", [](rclcpp::Node & node, tf2_ros::Buffer & tf_buffer) {
    return std::make_unique<CameraBevInputProvider>(node, tf_buffer);
  });

}  // namespace autoware::tensorrt_e2e
