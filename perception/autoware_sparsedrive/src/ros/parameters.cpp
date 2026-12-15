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

#include "autoware/sparsedrive/ros/parameters.hpp"

#include "autoware/sparsedrive/ros/ml_package.hpp"
#include "autoware/sparsedrive/ros/object_conversions.hpp"
#include "autoware/sparsedrive/ros/point_cloud_conversions.hpp"

#include <filesystem>
#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace autoware::sparsedrive
{
namespace
{

/// Declares the parameters of the node with a read-only descriptor.
class ParameterReader
{
public:
  explicit ParameterReader(rclcpp::Node & node)
  : node_(node), descriptor_(rcl_interfaces::msg::ParameterDescriptor{}.set__read_only(true))
  {
  }

  template <typename T>
  T get(const std::string & name)
  {
    return node_.declare_parameter<T>(name, descriptor_);
  }

  /// Load the parameter file of an enabled role, see load_ml_package.
  void load_ml_package(const MlPackageRole & role)
  {
    sparsedrive::load_ml_package(node_, model_path_, role);
  }

  /// A parameter the parameter file of a role declared by load_ml_package.
  template <typename T>
  T get_ml_package(const std::string & name, const MlPackageRole & role)
  {
    const auto file = ml_package_file(model_path_, role).string();
    if (!node_.has_parameter(name)) {
      throw std::runtime_error(name + " is not set in " + file + ".");
    }
    try {
      return node_.get_parameter(name).get_value<T>();
    } catch (const rclcpp::exceptions::InvalidParameterTypeException & error) {
      throw std::runtime_error(name + " in " + file + " has the wrong type: " + error.what());
    }
  }

  std::vector<float> get_floats(const std::string & name)
  {
    const auto values = get<std::vector<double>>(name);
    return std::vector<float>(values.begin(), values.end());
  }

  std::vector<float> get_ml_package_floats(const std::string & name, const MlPackageRole & role)
  {
    const auto values = get_ml_package<std::vector<double>>(name, role);
    return std::vector<float>(values.begin(), values.end());
  }

  /// The engine of a role, its graph and engine paths resolved against model_path. The graph or
  /// the engine must exist in the ML package.
  tensorrt_common::TrtCommonConfig get_engine(const MlPackageRole & role)
  {
    const std::string prefix = role.section;
    const auto resolve = [this](const std::string & path) {
      const std::filesystem::path file(path);
      return file.is_absolute() ? file.string()
                                : (std::filesystem::path(model_path_) / file).string();
    };
    const auto onnx_path = resolve(get<std::string>(prefix + ".onnx_path"));
    const auto engine_path = resolve(get<std::string>(prefix + ".engine_path"));
    const auto workspace_size = get<std::int64_t>(prefix + ".workspace_size");
    if (workspace_size <= 0) {
      throw std::runtime_error(prefix + ".workspace_size must be positive.");
    }
    if (!std::filesystem::exists(onnx_path) && !std::filesystem::exists(engine_path)) {
      throw std::runtime_error(
        "The ML package does not contain the " + prefix + " graph: neither " + onnx_path + " nor " +
        engine_path + " exists.");
    }
    return tensorrt_common::TrtCommonConfig(
      onnx_path, get<std::string>(prefix + ".trt_precision"), engine_path,
      static_cast<std::size_t>(workspace_size));
  }

  /// Read model_path, the ML package directory every role and graph path resolves against.
  void read_model_path() { model_path_ = get<std::string>("model_path"); }

  const rcl_interfaces::msg::ParameterDescriptor & descriptor() const { return descriptor_; }

private:
  rclcpp::Node & node_;
  rcl_interfaces::msg::ParameterDescriptor descriptor_;
  std::string model_path_;
};

std::vector<std::string> get_plugin_paths(ParameterReader & reader)
{
  const auto plugin_paths = reader.get<std::vector<std::string>>("plugin_paths");
  if (plugin_paths.empty()) {
    throw std::runtime_error("plugin_paths must contain at least one plugin library.");
  }
  for (const auto & path : plugin_paths) {
    if (path.empty()) {
      throw std::runtime_error("plugin_paths must not contain empty entries.");
    }
  }
  return plugin_paths;
}

std::vector<float> get_detection_score_thresholds(
  ParameterReader & reader, const std::vector<std::string> & class_names,
  const std::vector<float> & distance_bin_upper_limits)
{
  // Bin major: the threshold of a class at a distance bin
  std::vector<float> thresholds(class_names.size() * distance_bin_upper_limits.size(), 0.0F);
  for (std::size_t class_index = 0; class_index < class_names.size(); ++class_index) {
    const auto class_thresholds = reader.get_floats(
      "detection3d.detection_score_thresholds.min_confidence_scores." + class_names[class_index]);
    if (class_thresholds.size() != distance_bin_upper_limits.size()) {
      throw std::runtime_error(
        "The number of confidence thresholds must match distance_bin_upper_limits for " +
        class_names[class_index] + ".");
    }
    for (std::size_t bin = 0; bin < class_thresholds.size(); ++bin) {
      thresholds[bin * class_names.size() + class_index] = class_thresholds[bin];
    }
  }
  return thresholds;
}

}  // namespace

NodeParameters declare_node_parameters(rclcpp::Node & node)
{
  ParameterReader reader(node);
  NodeParameters parameters;

  Selection selection;
  selection.use_lidar = reader.get<bool>("lidar.use");
  selection.use_camera = reader.get<bool>("camera.use");
  selection.use_detection3d = reader.get<bool>("detection3d.use");
  selection.use_motion = reader.get<bool>("motion.use");
  selection.use_segmentation3d = reader.get<bool>("segmentation3d.use");
  selection.use_online_map = reader.get<bool>("online_map.use");
  validate_selection(selection);
  if (selection.use_camera) {
    throw std::runtime_error(
      "camera.use is not supported: no camera model exists yet and the camera encoder is a "
      "placeholder.");
  }

  reader.read_model_path();
  parameters.model.plugin_paths = get_plugin_paths(reader);

  if (selection.use_detection3d) {
    reader.load_ml_package(det3d_head_role);
  }

  if (selection.use_lidar) {
    const auto & role = lidar_encoder_role;
    reader.load_ml_package(role);
    lidar::EncoderConfig encoder(
      reader.get<std::int64_t>("lidar.cloud_capacity"),
      reader.get<std::vector<std::int64_t>>("lidar.encoder.voxels_num"),
      reader.get<std::vector<std::int64_t>>("lidar.encoder.pooled_voxels_num_max"),
      reader.get_ml_package_floats("lidar.encoder.point_cloud_range", role),
      reader.get_ml_package_floats("lidar.encoder.voxel_size", role),
      reader.get_ml_package<std::int64_t>("lidar.encoder.max_points_per_voxel", role),
      reader.get_ml_package<std::vector<std::string>>("lidar.encoder.point_features", role),
      reader.get_ml_package<std::vector<std::string>>("lidar.encoder.serialization_orders", role),
      reader.get_ml_package<std::vector<std::int64_t>>("lidar.encoder.pooling_strides", role),
      reader.get_ml_package<std::vector<std::int64_t>>("lidar.encoder.enc_channels", role),
      reader.get_ml_package<std::vector<std::int64_t>>("lidar.encoder.patch_sizes", role));
    parameters.model.lidar.emplace(LidarSettings{std::move(encoder), reader.get_engine(role)});
  }

  if (selection.use_detection3d) {
    const auto & role = det3d_head_role;
    // The temporal memory of the head relates the frames by their pose in the world frame
    parameters.world_frame_id = reader.get<std::string>("world_frame_id");
    if (parameters.world_frame_id->empty()) {
      throw std::runtime_error("world_frame_id must not be empty.");
    }
    const auto class_names =
      reader.get_ml_package<std::vector<std::string>>("detection3d.class_names", role);
    Detection3DPublishing publishing;
    publishing.labels = object_labels(
      class_names, declare_class_mapping(node, "detection3d", class_names, reader.descriptor()));
    const auto distance_bin_upper_limits =
      reader.get_floats("detection3d.detection_score_thresholds.distance_bin_upper_limits");
    const auto thresholds =
      get_detection_score_thresholds(reader, class_names, distance_bin_upper_limits);
    detection3d::HeadConfig head(
      class_names, distance_bin_upper_limits, thresholds,
      reader.get_ml_package<std::int64_t>("detection3d.num_anchor", role),
      reader.get_ml_package<std::int64_t>("detection3d.num_temp_instances", role),
      reader.get_ml_package<std::int64_t>("detection3d.embed_dims", role),
      static_cast<float>(reader.get_ml_package<double>("detection3d.default_time_interval", role)),
      static_cast<float>(reader.get_ml_package<double>("detection3d.min_time_interval", role)),
      static_cast<float>(reader.get_ml_package<double>("detection3d.max_time_interval", role)),
      static_cast<float>(reader.get_ml_package<double>("detection3d.track_birth_score", role)));
    publishing.use_velocity = reader.get<bool>("detection3d.post_process_params.use_velocity");
    parameters.detection3d = std::move(publishing);
    parameters.model.detection3d.emplace(
      Detection3DSettings{std::move(head), reader.get_engine(role)});
  }

  if (selection.use_online_map) {
    const auto & role = online_map_head_role;
    reader.load_ml_package(role);
    const auto class_names =
      reader.get_ml_package<std::vector<std::string>>("online_map.class_names", role);
    online_map::HeadConfig head(
      class_names, reader.get_ml_package<std::int64_t>("online_map.num_anchor", role),
      reader.get_ml_package<std::int64_t>("online_map.num_output", role),
      reader.get_ml_package<std::int64_t>("online_map.num_temp_instances", role),
      reader.get_ml_package<std::int64_t>("online_map.num_points", role),
      reader.get_ml_package<std::int64_t>("online_map.embed_dims", role),
      static_cast<float>(reader.get_ml_package<double>("online_map.default_time_interval", role)),
      static_cast<float>(reader.get_ml_package<double>("online_map.min_time_interval", role)),
      static_cast<float>(reader.get_ml_package<double>("online_map.max_time_interval", role)));
    const auto score_threshold = reader.get<double>("online_map.score_threshold");
    if (score_threshold < 0.0 || score_threshold > 1.0) {
      throw std::runtime_error("online_map.score_threshold must be between 0 and 1.");
    }
    parameters.online_map = OnlineMapPublishing{class_names, static_cast<float>(score_threshold)};
    parameters.model.online_map.emplace(
      OnlineMapSettings{std::move(head), reader.get_engine(role)});
  }

  if (selection.use_motion) {
    const auto & role = motion_head_role;
    reader.load_ml_package(role);
    motion::HeadConfig head(
      reader.get_ml_package<double>("motion.step_seconds", role),
      reader.get_ml_package<std::int64_t>("motion.agent_modes", role),
      reader.get_ml_package<std::int64_t>("motion.agent_steps", role),
      reader.get_ml_package<std::int64_t>("motion.queue_length", role),
      reader.get_ml_package<std::int64_t>("motion.queue_stride", role));
    parameters.motion_step_seconds = head.step_seconds();
    parameters.model.motion.emplace(MotionSettings{std::move(head), reader.get_engine(role)});
  }

  if (selection.use_segmentation3d) {
    const auto & role = seg3d_head_role;
    reader.load_ml_package(role);
    const auto class_names =
      reader.get_ml_package<std::vector<std::string>>("segmentation3d.class_names", role);
    const auto filter_classes =
      reader.get<std::vector<std::string>>("segmentation3d.filter.classes");
    const auto & encoder = parameters.model.lidar->encoder;
    segmentation3d::HeadConfig head(
      class_names,
      classification_ids(
        class_names,
        declare_class_mapping(node, "segmentation3d", class_names, reader.descriptor())),
      reader.get_ml_package<std::vector<std::int64_t>>("segmentation3d.palette", role),
      filter_classes, reader.get<std::string>("segmentation3d.filter.output_format"),
      reader.get<bool>("segmentation3d.filter.apply_to_segmentation"),
      reader.get<std::string>("segmentation3d.source_reconstruction"),
      reader.get_ml_package<std::vector<std::int64_t>>("segmentation3d.dec_depths", role),
      encoder.pooling_strides_.size(), encoder.cloud_capacity_, encoder.max_num_voxels_);
    parameters.use_segmentation3d_filter = !filter_classes.empty();
    parameters.model.segmentation3d.emplace(
      Segmentation3DSettings{std::move(head), reader.get_engine(role)});
  }

  return parameters;
}

std::unordered_map<std::string, std::string> declare_class_mapping(
  rclcpp::Node & node, const std::string & section, const std::vector<std::string> & class_names,
  const rcl_interfaces::msg::ParameterDescriptor & descriptor)
{
  std::unordered_map<std::string, std::string> class_mapping;
  class_mapping.reserve(class_names.size());

  // The mapping keys live in sparsedrive.param.yaml while class_names comes from the ml_package
  // parameter file, so report which one is out of sync when an entry is missing.
  std::optional<std::string> missing_classes;
  for (const auto & class_name : class_names) {
    const std::string param_name = section + ".class_mapping." + class_name;
    const auto mapped_class =
      node.declare_parameter<std::string>(param_name, std::string{}, descriptor);
    if (!mapped_class.empty()) {
      class_mapping.emplace(class_name, mapped_class);
      continue;
    }

    if (missing_classes) {
      *missing_classes += ", " + class_name;
    } else {
      missing_classes = class_name;
    }
  }

  if (missing_classes) {
    throw std::runtime_error(
      section + ".class_mapping is missing entries for " + section + ".class_names: [" +
      *missing_classes + "].");
  }
  return class_mapping;
}

}  // namespace autoware::sparsedrive
