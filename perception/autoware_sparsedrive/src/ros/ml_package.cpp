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

#include "autoware/sparsedrive/ros/ml_package.hpp"

#include <rclcpp/parameter_map.hpp>

#include <exception>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <vector>

namespace autoware::sparsedrive
{

std::filesystem::path ml_package_file(const std::string & model_path, const MlPackageRole & role)
{
  return std::filesystem::path(model_path) /
         ("ml_package_" + std::string(role.name) + ".param.yaml");
}

std::vector<std::string> load_ml_package(
  rclcpp::Node & node, const std::string & model_path, const MlPackageRole & role)
{
  const auto file = ml_package_file(model_path, role).string();
  const auto context = " (" + file + ", the " + role.name + " ML package parameter file)";
  if (!std::filesystem::is_regular_file(file)) {
    throw std::runtime_error("The ML package parameter file is missing" + context + ".");
  }

  rclcpp::ParameterMap parameter_map;
  try {
    parameter_map = rclcpp::parameter_map_from_yaml_file(file);
  } catch (const std::exception & error) {
    throw std::runtime_error(
      "The ML package parameter file is malformed" + context + ": " + error.what());
  }

  const std::string node_name = node.get_fully_qualified_name();
  std::vector<rclcpp::Parameter> parameters;
  for (const auto & [name, node_parameters] : parameter_map) {
    if (name != "/**" && name != node_name) {
      throw std::runtime_error(
        "The ML package parameter file holds parameters of the node " + name +
        ", expected /** or " + node_name + context + ".");
    }
    parameters.insert(parameters.end(), node_parameters.begin(), node_parameters.end());
  }
  if (parameters.empty()) {
    throw std::runtime_error("The ML package parameter file holds no parameters" + context + ".");
  }

  const auto & overrides = node.get_node_parameters_interface()->get_parameter_overrides();
  const std::string prefix = std::string(role.section) + ".";
  const auto descriptor = rcl_interfaces::msg::ParameterDescriptor{}.set__read_only(true);
  std::vector<std::string> declared;
  declared.reserve(parameters.size());
  for (const auto & parameter : parameters) {
    const auto & name = parameter.get_name();
    if (name.rfind(prefix, 0) != 0) {
      throw std::runtime_error(
        name + " lies outside the " + role.section + " section" + context + ".");
    }
    if (overrides.count(name) > 0 || node.has_parameter(name)) {
      throw std::runtime_error(
        name + " is set by both the node config and the ML package" + context + ".");
    }
    node.declare_parameter(name, parameter.get_parameter_value(), descriptor);
    declared.push_back(name);
  }
  return declared;
}

}  // namespace autoware::sparsedrive
