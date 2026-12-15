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

#include "autoware/sparsedrive/architecture.hpp"

#include <algorithm>
#include <array>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace autoware::sparsedrive
{
namespace
{

bool starts_with(const std::string & name, const std::string & prefix)
{
  return name.rfind(prefix, 0) == 0;
}

bool is_one_of(const std::string & name, const std::vector<std::string> & names)
{
  return std::find(names.begin(), names.end(), name) != names.end();
}

std::string join(const std::vector<std::string> & names)
{
  std::string joined;
  for (const auto & name : names) {
    joined += (joined.empty() ? "" : ", ") + name;
  }
  return joined;
}

/// The tensors of one producer a consumer reads, in the order the consumer declares them.
using ProducerTensors = std::vector<std::pair<Component, std::vector<std::string>>>;

void add_tensor(ProducerTensors & tensors, const Component producer, const std::string & name)
{
  const auto it = std::find_if(tensors.begin(), tensors.end(), [producer](const auto & entry) {
    return entry.first == producer;
  });
  if (it == tensors.end()) {
    tensors.emplace_back(producer, std::vector<std::string>{name});
  } else {
    it->second.push_back(name);
  }
}

/// A component the node code of another builds on, with the reason.
struct StructuralDependency
{
  Component consumer;
  Component producer;
  const char * reason;
};

constexpr std::array<StructuralDependency, 3> structural_dependencies{{
  {Component::SEGMENTATION3D_HEAD, Component::LIDAR_ENCODER, "it labels the lidar points"},
  {Component::MOTION_HEAD, Component::DETECTION3D_HEAD,
   "it reads the queries and the temporal state of the detection head"},
  {Component::ONLINE_MAP_HEAD, Component::DETECTION3D_HEAD,
   "it shares the temporal state of the detection head"},
}};

constexpr std::array<Component, 4> heads{
  Component::DETECTION3D_HEAD, Component::ONLINE_MAP_HEAD, Component::MOTION_HEAD,
  Component::SEGMENTATION3D_HEAD};

constexpr std::array<Component, 2> encoders{Component::LIDAR_ENCODER, Component::CAMERA_ENCODER};

}  // namespace

const char * component_name(const Component component)
{
  switch (component) {
    case Component::LIDAR_ENCODER:
      return "lidar encoder";
    case Component::CAMERA_ENCODER:
      return "camera encoder";
    case Component::DETECTION3D_HEAD:
      return "detection3d head";
    case Component::ONLINE_MAP_HEAD:
      return "online map head";
    case Component::MOTION_HEAD:
      return "motion head";
    case Component::SEGMENTATION3D_HEAD:
      return "segmentation3d head";
  }
  throw std::logic_error("Unknown component.");
}

const char * use_flag(const Component component)
{
  switch (component) {
    case Component::LIDAR_ENCODER:
      return "lidar.use";
    case Component::CAMERA_ENCODER:
      return "camera.use";
    case Component::DETECTION3D_HEAD:
      return "detection3d.use";
    case Component::ONLINE_MAP_HEAD:
      return "online_map.use";
    case Component::MOTION_HEAD:
      return "motion.use";
    case Component::SEGMENTATION3D_HEAD:
      return "segmentation3d.use";
  }
  throw std::logic_error("Unknown component.");
}

bool is_enabled(const Selection & selection, const Component component)
{
  switch (component) {
    case Component::LIDAR_ENCODER:
      return selection.use_lidar;
    case Component::CAMERA_ENCODER:
      return selection.use_camera;
    case Component::DETECTION3D_HEAD:
      return selection.use_detection3d;
    case Component::ONLINE_MAP_HEAD:
      return selection.use_online_map;
    case Component::MOTION_HEAD:
      return selection.use_motion;
    case Component::SEGMENTATION3D_HEAD:
      return selection.use_segmentation3d;
  }
  throw std::logic_error("Unknown component.");
}

std::optional<Component> tensor_producer(const std::string & tensor_name)
{
  static const std::vector<std::string> lidar_prefixes{
    "point_feat_", "point_grid_coord_", "pooling_cluster_", "serialized_pooling_"};
  static const std::vector<std::string> lidar_inputs{
    "voxels", "num_points_per_voxel", "grid_coord", "patch_order", "serialized_inverse"};
  static const std::vector<std::string> detection3d_tensors{
    "classification",
    "prediction",
    "quality",
    "instance_feature",
    "temp_instance_feature",
    "temp_anchor",
    "temp_confidence",
    "temp_valid",
    "time_interval",
    "prev2current",
    "temp_instance_feature_out",
    "temp_anchor_out",
    "temp_confidence_out",
    "temp_query_index_out"};
  static const std::vector<std::string> motion_tensors{
    "carried_index", "agent_mode_logits", "agent_trajectories"};
  static const std::vector<std::string> segmentation3d_tensors{"pred_labels", "pred_probs"};

  const auto has_prefix = [&tensor_name](const std::vector<std::string> & prefixes) {
    return std::any_of(prefixes.begin(), prefixes.end(), [&tensor_name](const auto & prefix) {
      return starts_with(tensor_name, prefix);
    });
  };
  if (has_prefix(lidar_prefixes) || is_one_of(tensor_name, lidar_inputs)) {
    return Component::LIDAR_ENCODER;
  }
  if (starts_with(tensor_name, "camera_")) {
    return Component::CAMERA_ENCODER;
  }
  if (is_one_of(tensor_name, detection3d_tensors)) {
    return Component::DETECTION3D_HEAD;
  }
  if (starts_with(tensor_name, "map_")) {
    return Component::ONLINE_MAP_HEAD;
  }
  if (starts_with(tensor_name, "queue_") || is_one_of(tensor_name, motion_tensors)) {
    return Component::MOTION_HEAD;
  }
  if (is_one_of(tensor_name, segmentation3d_tensors)) {
    return Component::SEGMENTATION3D_HEAD;
  }
  return std::nullopt;
}

void validate_selection(const Selection & selection)
{
  if (!selection.use_lidar && !selection.use_camera) {
    throw std::runtime_error("At least one of lidar.use or camera.use must be true.");
  }
  if (
    !selection.use_detection3d && !selection.use_segmentation3d && !selection.use_motion &&
    !selection.use_online_map) {
    throw std::runtime_error(
      "At least one of detection3d.use, online_map.use, motion.use or segmentation3d.use must be "
      "true.");
  }
  for (const auto & dependency : structural_dependencies) {
    if (is_enabled(selection, dependency.consumer) && !is_enabled(selection, dependency.producer)) {
      throw std::runtime_error(
        std::string(component_name(dependency.consumer)) + " needs the " +
        component_name(dependency.producer) + ", " + dependency.reason + ", but " +
        use_flag(dependency.producer) + " is false.");
    }
  }
}

void validate_architecture(const Selection & selection, const GraphDeclarations & declarations)
{
  std::vector<std::string> errors;
  for (const auto & [consumer, tensors] : declarations) {
    std::vector<std::string> unknown;
    ProducerTensors disabled;
    ProducerTensors not_output;
    for (const auto & name : tensors) {
      const auto producer = tensor_producer(name);
      if (!producer) {
        unknown.push_back(name);
        continue;
      }
      if (*producer == consumer) {
        continue;
      }
      if (!is_enabled(selection, *producer)) {
        add_tensor(disabled, *producer, name);
        continue;
      }
      const auto producer_graph = declarations.find(*producer);
      const bool is_head = std::find(heads.begin(), heads.end(), *producer) != heads.end();
      if (
        is_head && producer_graph != declarations.end() &&
        !is_one_of(name, producer_graph->second)) {
        add_tensor(not_output, *producer, name);
      }
    }
    const std::string reader = std::string(component_name(consumer)) + " reads ";
    if (!unknown.empty()) {
      errors.push_back(reader + join(unknown) + ", which no component of the node produces.");
    }
    for (const auto & [producer, names] : disabled) {
      errors.push_back(
        reader + join(names) + " from the " + component_name(producer) + ", but " +
        use_flag(producer) + " is false.");
    }
    for (const auto & [producer, names] : not_output) {
      errors.push_back(
        reader + join(names) + " from the " + component_name(producer) + ", but the " +
        component_name(producer) + " graph does not output them.");
    }
  }

  // The detection head fuses the modalities inside its graph, so an encoder it ignores would run
  // for nothing
  const auto detection3d = declarations.find(Component::DETECTION3D_HEAD);
  if (detection3d != declarations.end()) {
    for (const auto encoder : encoders) {
      if (!is_enabled(selection, encoder)) {
        continue;
      }
      const auto & names = detection3d->second;
      const bool reads = std::any_of(names.begin(), names.end(), [encoder](const auto & name) {
        return tensor_producer(name) == encoder;
      });
      if (!reads) {
        errors.push_back(
          std::string(use_flag(encoder)) + " is true but the detection3d head graph reads no " +
          "tensor of the " + component_name(encoder) + ".");
      }
    }
  }

  if (!errors.empty()) {
    std::string message = "The enabled components do not make up the model architecture:";
    for (const auto & error : errors) {
      message += " " + error;
    }
    throw std::runtime_error(message);
  }
}

}  // namespace autoware::sparsedrive
