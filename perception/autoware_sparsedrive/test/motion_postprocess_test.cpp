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

#include "autoware/sparsedrive/motion/head_config.hpp"
#include "autoware/sparsedrive/motion/postprocess.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <vector>

namespace autoware::sparsedrive::motion
{
namespace test
{

constexpr std::size_t num_anchor{3};
constexpr std::size_t agent_modes{2};
constexpr std::size_t agent_steps{2};

HeadConfig make_config()
{
  return HeadConfig(0.5, agent_modes, agent_steps, 4, 5);
}

TEST(MotionConfigTest, RejectsANonPositiveStepOrLayout)
{
  EXPECT_THROW(HeadConfig(0.0, 6, 12, 4, 5), std::invalid_argument);
  EXPECT_THROW(HeadConfig(0.5, 0, 12, 4, 5), std::invalid_argument);
  EXPECT_THROW(HeadConfig(0.5, 6, 0, 4, 5), std::invalid_argument);
  EXPECT_THROW(HeadConfig(0.5, 6, 12, 0, 5), std::invalid_argument);
  EXPECT_THROW(HeadConfig(0.5, 6, 12, 4, 0), std::invalid_argument);
}

TEST(MotionPostprocessTest, PlacesTheModesOfABoxAtItsCenterByConfidence)
{
  // Query 2 has mode 1 more likely than mode 0, every other query is never read
  std::vector<float> logits(num_anchor * agent_modes, 0.0F);
  logits[2 * agent_modes + 0] = -1.0F;
  logits[2 * agent_modes + 1] = 2.0F;
  std::vector<float> trajectories(num_anchor * agent_modes * agent_steps * 2, 0.0F);
  float * query_2 = trajectories.data() + 2 * agent_modes * agent_steps * 2;
  // mode 0 goes along x, mode 1 along y, offsets from the current position
  query_2[0] = 1.0F;
  query_2[2] = 2.0F;
  query_2[agent_steps * 2 + 1] = 0.5F;
  query_2[agent_steps * 2 + 3] = 1.0F;

  Box3D box;
  box.x = 10.0F;
  box.y = -3.0F;
  box.query_index = 2;

  const auto agents =
    Postprocess(make_config()).agent_modes(logits.data(), trajectories.data(), {box});

  ASSERT_EQ(agents.size(), 1U);
  ASSERT_EQ(agents[0].size(), agent_modes);
  EXPECT_NEAR(agents[0][0].confidence, 1.0F / (1.0F + std::exp(-2.0F)), 1e-6F);
  EXPECT_NEAR(agents[0][1].confidence, 1.0F / (1.0F + std::exp(1.0F)), 1e-6F);
  EXPECT_EQ(agents[0][0].positions, (std::vector<BevPoint>{{10.0F, -2.5F}, {10.0F, -2.0F}}));
  EXPECT_EQ(agents[0][1].positions, (std::vector<BevPoint>{{11.0F, -3.0F}, {12.0F, -3.0F}}));
}

TEST(MotionPostprocessTest, RejectsABoxWithoutItsQuery)
{
  const std::vector<float> logits(num_anchor * agent_modes, 0.0F);
  const std::vector<float> trajectories(num_anchor * agent_modes * agent_steps * 2, 0.0F);
  EXPECT_THROW(
    static_cast<void>(
      Postprocess(make_config()).agent_modes(logits.data(), trajectories.data(), {Box3D{}})),
    std::invalid_argument);
}

}  // namespace test
}  // namespace autoware::sparsedrive::motion
