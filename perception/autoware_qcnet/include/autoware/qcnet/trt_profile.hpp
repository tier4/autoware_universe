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

#ifndef AUTOWARE__QCNET__TRT_PROFILE_HPP_
#define AUTOWARE__QCNET__TRT_PROFILE_HPP_

#include <cstdint>

namespace autoware::qcnet
{
/// Optimization profile of one dynamic axis: 1 <= min <= opt <= max.
struct AxisProfile
{
  int32_t min{1};
  int32_t opt{1};
  int32_t max{1};
};

/// Optimization profile of the four dynamic axes.
struct TrtProfile
{
  AxisProfile agents;    // N
  AxisProfile targets;   // T
  AxisProfile polygons;  // M
  AxisProfile points;    // P
};
}  // namespace autoware::qcnet

#endif  // AUTOWARE__QCNET__TRT_PROFILE_HPP_
