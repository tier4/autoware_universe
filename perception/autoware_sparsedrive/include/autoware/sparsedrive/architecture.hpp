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

#ifndef AUTOWARE__SPARSEDRIVE__ARCHITECTURE_HPP_
#define AUTOWARE__SPARSEDRIVE__ARCHITECTURE_HPP_

#include "autoware/sparsedrive/visibility_control.hpp"

#include <map>
#include <optional>
#include <string>
#include <vector>

namespace autoware::sparsedrive
{

/// The modalities and heads a node runs.
struct Selection
{
  bool use_lidar{false};
  bool use_camera{false};
  bool use_detection3d{false};
  bool use_motion{false};
  bool use_segmentation3d{false};
  bool use_online_map{false};
};

/// The components of the model, each enabled by its own use flag.
enum class Component {
  LIDAR_ENCODER,
  CAMERA_ENCODER,
  DETECTION3D_HEAD,
  ONLINE_MAP_HEAD,
  MOTION_HEAD,
  SEGMENTATION3D_HEAD,
};

/// Name of a component in the startup errors, e.g. "online map head".
SPARSEDRIVE_PUBLIC const char * component_name(Component component);

/// The parameter that enables a component, e.g. "online_map.use".
SPARSEDRIVE_PUBLIC const char * use_flag(Component component);

/// Whether the selection enables a component.
SPARSEDRIVE_PUBLIC bool is_enabled(const Selection & selection, Component component);

/**
 * @brief The component that produces a graph tensor, by the tensor naming contract of the node.
 *
 * The lidar encoder produces the stage tensors (point_feat_<i>, point_grid_coord_<i>,
 * pooling_cluster_<i>, serialized_pooling_<i>_*) and its own inputs, the camera encoder camera_*,
 * the detection head its outputs and its temporal state (temp_*, temp_valid, time_interval,
 * prev2current), the online map head map_*, the motion head its queue and trajectory tensors and
 * the segmentation head pred_labels and pred_probs.
 *
 * @return The producer, nothing for a tensor no component of the node produces.
 */
SPARSEDRIVE_PUBLIC std::optional<Component> tensor_producer(const std::string & tensor_name);

/// The tensors every loaded graph declares, inputs and outputs, in declaration order.
using GraphDeclarations = std::map<Component, std::vector<std::string>>;

/**
 * @brief Reject a selection the node cannot run, before any graph is read.
 *
 * @throws std::runtime_error If no modality or no head is enabled, or a component runs without
 * the component its node code builds on: the segmentation head labels the lidar points, the motion
 * head and the online map head share the temporal state of the detection head.
 */
SPARSEDRIVE_PUBLIC void validate_selection(const Selection & selection);

/**
 * @brief Reject graphs reading a tensor no enabled component produces.
 *
 * Every tensor a graph declares that another component produces must come from an enabled
 * component, and from a head whose graph outputs it. The detection head graph must read every
 * enabled encoder. The dependencies follow from the declared tensors only, so a model without a map
 * head and a motion head reading no map run as before.
 *
 * @param declarations The declared tensors of the graph of every enabled graph component.
 * @throws std::runtime_error Naming every consuming head, its missing tensors and their producer.
 */
SPARSEDRIVE_PUBLIC void validate_architecture(
  const Selection & selection, const GraphDeclarations & declarations);

}  // namespace autoware::sparsedrive

#endif  // AUTOWARE__SPARSEDRIVE__ARCHITECTURE_HPP_
