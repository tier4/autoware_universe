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

#include "autoware/sparsedrive/ros/rclcpp_logger.hpp"

#include <rclcpp/logging.hpp>

#include <string>

namespace autoware::sparsedrive
{

void RclcppLogger::info(const std::string & message) const
{
  RCLCPP_INFO(logger_, "%s", message.c_str());
}

void RclcppLogger::warn(const std::string & message) const
{
  RCLCPP_WARN(logger_, "%s", message.c_str());
}

void RclcppLogger::error(const std::string & message) const
{
  RCLCPP_ERROR(logger_, "%s", message.c_str());
}

}  // namespace autoware::sparsedrive
