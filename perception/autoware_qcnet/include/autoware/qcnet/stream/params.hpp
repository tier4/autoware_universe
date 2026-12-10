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

#ifndef AUTOWARE__QCNET__STREAM__PARAMS_HPP_
#define AUTOWARE__QCNET__STREAM__PARAMS_HPP_

namespace autoware::qcnet::stream
{
/// Map region of the streaming pipeline (see `Pipeline`).
struct Params
{
  double map_radius{200.0};          // [m] polygons within this distance of the ego are encoded
  double map_update_distance{50.0};  // [m] the map is re-encoded after the ego moves this far
};
}  // namespace autoware::qcnet::stream

#endif  // AUTOWARE__QCNET__STREAM__PARAMS_HPP_
