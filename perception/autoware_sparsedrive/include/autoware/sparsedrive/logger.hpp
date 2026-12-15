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

#ifndef AUTOWARE__SPARSEDRIVE__LOGGER_HPP_
#define AUTOWARE__SPARSEDRIVE__LOGGER_HPP_

#include <string>

namespace autoware::sparsedrive
{

/// The sink the model reports its frame warnings and errors to. The model never logs on its own,
/// the application decides where the messages go.
class Logger
{
public:
  Logger() = default;
  virtual ~Logger() = default;
  Logger(const Logger &) = delete;
  Logger & operator=(const Logger &) = delete;
  Logger(Logger &&) = delete;
  Logger & operator=(Logger &&) = delete;

  virtual void info(const std::string & message) const = 0;
  virtual void warn(const std::string & message) const = 0;
  virtual void error(const std::string & message) const = 0;
};

}  // namespace autoware::sparsedrive

#endif  // AUTOWARE__SPARSEDRIVE__LOGGER_HPP_
