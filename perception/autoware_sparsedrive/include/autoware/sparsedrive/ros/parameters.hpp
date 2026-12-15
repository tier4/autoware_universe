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

#ifndef AUTOWARE__SPARSEDRIVE__ROS__PARAMETERS_HPP_
#define AUTOWARE__SPARSEDRIVE__ROS__PARAMETERS_HPP_

#include "autoware/sparsedrive/sparsedrive_config.hpp"
#include "autoware/sparsedrive/visibility_control.hpp"

#include <rclcpp/rclcpp.hpp>

#include <cstdint>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace autoware::sparsedrive
{

/// The publishing of the detection head outputs.
struct Detection3DPublishing
{
  /// ObjectClassification label of every class, indexed by box label.
  std::vector<std::uint8_t> labels;
  bool use_velocity{false};
};

/// The publishing of the online map head polylines.
struct OnlineMapPublishing
{
  /// Class name of every polyline label.
  std::vector<std::string> class_names;
  /// The smallest score of a published polyline.
  float score_threshold{0.0F};
};

/// Everything the node reads from its parameters.
struct NodeParameters
{
  SparseDriveConfig model;
  /// The world frame the temporal memory of the detection head relates the frames in, set exactly
  /// with the detection head: only then the frames need their pose.
  std::optional<std::string> world_frame_id;
  std::optional<Detection3DPublishing> detection3d;
  std::optional<double> motion_step_seconds;
  std::optional<OnlineMapPublishing> online_map;
  bool use_segmentation3d_filter{false};
};

/**
 * @brief Declare the parameters of the node, load the ML package parameter files of the enabled
 * roles from model_path and build the model config.
 *
 * Only the parameters of the enabled modalities and heads are declared and only the parameter
 * files of the enabled roles are opened (see load_ml_package), so an ML package without the files
 * of a disabled role is valid. Paths of graphs and engines relative to model_path are resolved
 * against it.
 *
 * @throws std::runtime_error If the selection is invalid, camera.use is true, the parameter file
 * or graph of an enabled role is missing or invalid or the detection head reads other modalities
 * than the enabled ones.
 */
SPARSEDRIVE_PUBLIC NodeParameters declare_node_parameters(rclcpp::Node & node);

/**
 * @brief Declare and resolve the class_mapping of a head.
 *
 * @details One `<section>.class_mapping.<class_name>` parameter is declared per entry of
 * class_names, so mapping entries for classes the loaded model does not output are never read.
 *
 * @param node Node used to declare the parameters.
 * @param section Parameter section of the head, detection3d or segmentation3d.
 * @param class_names Class names of the head from its ML package.
 * @param descriptor Descriptor applied to each declared parameter.
 * @return Class name to PointCloudClassification name, one entry per class name.
 * @throws std::runtime_error if a class name has no entry in the mapping.
 */
std::unordered_map<std::string, std::string> declare_class_mapping(
  rclcpp::Node & node, const std::string & section, const std::vector<std::string> & class_names,
  const rcl_interfaces::msg::ParameterDescriptor & descriptor);

}  // namespace autoware::sparsedrive

#endif  // AUTOWARE__SPARSEDRIVE__ROS__PARAMETERS_HPP_
