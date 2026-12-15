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

#ifndef AUTOWARE__SPARSEDRIVE__ROS__ML_PACKAGE_HPP_
#define AUTOWARE__SPARSEDRIVE__ROS__ML_PACKAGE_HPP_

#include "autoware/sparsedrive/visibility_control.hpp"

#include <rclcpp/rclcpp.hpp>

#include <filesystem>
#include <string>
#include <vector>

namespace autoware::sparsedrive
{

/// A role of an ML package: one graph and its parameter file `ml_package_<name>.param.yaml`, whose
/// parameters all lie under the section.
struct MlPackageRole
{
  const char * name;
  const char * section;
};

constexpr MlPackageRole lidar_encoder_role{"lidar_encoder", "lidar.encoder"};
constexpr MlPackageRole det3d_head_role{"det3d_head", "detection3d"};
constexpr MlPackageRole motion_head_role{"motion_head", "motion"};
constexpr MlPackageRole online_map_head_role{"online_map_head", "online_map"};
constexpr MlPackageRole seg3d_head_role{"seg3d_head", "segmentation3d"};

/// The parameter file of a role in the ML package directory.
SPARSEDRIVE_PUBLIC std::filesystem::path ml_package_file(
  const std::string & model_path, const MlPackageRole & role);

/// @brief Load the parameter file of a role and declare its values as read-only node parameters.
///
/// The file holds the parameters of the node under the wildcard node name `/**` or the fully
/// qualified node name. Every parameter must lie under the section of the role and must not be set
/// by the node config.
///
/// @return The names of the declared parameters.
/// @throws std::runtime_error If the file is missing or malformed, holds another node, a parameter
/// outside the section or one the node config also sets or declares.
SPARSEDRIVE_PUBLIC std::vector<std::string> load_ml_package(
  rclcpp::Node & node, const std::string & model_path, const MlPackageRole & role);

}  // namespace autoware::sparsedrive

#endif  // AUTOWARE__SPARSEDRIVE__ROS__ML_PACKAGE_HPP_
