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

#ifndef AUTOWARE__SPARSEDRIVE__ROS__RCLCPP_LOGGER_HPP_
#define AUTOWARE__SPARSEDRIVE__ROS__RCLCPP_LOGGER_HPP_

#include "autoware/sparsedrive/logger.hpp"

#include <rclcpp/logger.hpp>

#include <string>
#include <utility>

namespace autoware::sparsedrive
{

/// The model logger writing to an rclcpp logger.
class RclcppLogger final : public Logger
{
public:
  explicit RclcppLogger(rclcpp::Logger logger) : logger_(std::move(logger)) {}

  void info(const std::string & message) const override;
  void warn(const std::string & message) const override;
  void error(const std::string & message) const override;

private:
  rclcpp::Logger logger_;
};

}  // namespace autoware::sparsedrive

#endif  // AUTOWARE__SPARSEDRIVE__ROS__RCLCPP_LOGGER_HPP_
