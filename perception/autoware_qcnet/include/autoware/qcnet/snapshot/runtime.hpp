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

#ifndef AUTOWARE__QCNET__SNAPSHOT__RUNTIME_HPP_
#define AUTOWARE__QCNET__SNAPSHOT__RUNTIME_HPP_

#include "autoware/qcnet/types.hpp"

#include <tl_expected/expected.hpp>

#include <string>

namespace autoware::qcnet::snapshot
{
/// Runs the full-window graph (`qcnet.onnx`) in one call; implemented by `QCNetTRT` and
/// by test doubles.
class Runtime
{
public:
  virtual ~Runtime() = default;

  /// The outputs, or an error message when inference fails.
  virtual tl::expected<QCNetOutput, std::string> infer(const QCNetInput & input) = 0;
};
}  // namespace autoware::qcnet::snapshot

#endif  // AUTOWARE__QCNET__SNAPSHOT__RUNTIME_HPP_
