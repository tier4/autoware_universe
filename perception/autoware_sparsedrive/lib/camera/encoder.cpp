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

#include "autoware/sparsedrive/camera/encoder.hpp"

#include <stdexcept>
#include <string>
#include <vector>

namespace autoware::sparsedrive::camera
{

namespace
{
[[noreturn]] void throw_not_implemented()
{
  throw std::runtime_error("camera encoder is not implemented");
}
}  // namespace

Encoder::Encoder(
  const tensorrt_common::TrtCommonConfig &, const std::vector<std::string> &, cudaStream_t)
{
  throw_not_implemented();
}

bool Encoder::encode(const std::vector<CameraImageView> &)
{
  throw_not_implemented();
}

void Encoder::add_head_inputs(
  std::vector<tensorrt_common::NetworkIO> &, std::vector<tensorrt_common::ProfileDims> &) const
{
  throw_not_implemented();
}

void Encoder::bind_head_inputs(tensorrt_common::TrtCommon &) const
{
  throw_not_implemented();
}

bool Encoder::set_head_input_shapes(tensorrt_common::TrtCommon &) const
{
  throw_not_implemented();
}

}  // namespace autoware::sparsedrive::camera
