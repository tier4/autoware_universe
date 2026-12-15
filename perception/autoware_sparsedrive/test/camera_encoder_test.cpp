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

#include <gtest/gtest.h>

#include <stdexcept>
#include <string>

namespace autoware::sparsedrive::camera
{
namespace test
{

TEST(CameraEncoderTest, ConstructionThrowsUntilTheEncoderIsImplemented)
{
  try {
    Encoder encoder(
      tensorrt_common::TrtCommonConfig("camera_encoder.onnx"), {"plugin.so"}, nullptr);
    FAIL() << "The camera encoder must not construct.";
  } catch (const std::runtime_error & error) {
    EXPECT_EQ(std::string(error.what()), "camera encoder is not implemented");
  }
}

}  // namespace test
}  // namespace autoware::sparsedrive::camera
