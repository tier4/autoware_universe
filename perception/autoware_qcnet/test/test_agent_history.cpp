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

#include "autoware/qcnet/agent_history.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

namespace autoware::qcnet
{
namespace
{
constexpr double kMaxGap = 0.5;
constexpr double kTolerance = 0.05;

ModelSpec spec()
{
  return ModelSpec{};
}

/// Observations every 0.1 s from 0 to `last` (inclusive), moving along x at 1 m/s, yaw 0.3.
AgentHistory make_uniform(const double last, const std::vector<double> & skipped = {})
{
  AgentHistory history("a", AgentType::VEHICLE, 6.0);
  const auto num = static_cast<int>(std::lround(last / 0.1)) + 1;
  for (int i = 0; i < num; ++i) {
    const double t = 0.1 * i;
    bool skip = false;
    for (const auto s : skipped) {
      skip |= std::abs(s - t) < 1e-6;
    }
    if (!skip) {
      history.push({t, t * 1.0, 0.0, 1.5, 0.3});
    }
  }
  return history;
}
}  // namespace

TEST(AgentHistory, UniformObservationsAreAllValidExceptFirst)
{
  const auto sampled = make_uniform(5.9).sample(spec(), 5.9, kMaxGap, kTolerance);
  ASSERT_EQ(sampled.samples.size(), 50U);
  ASSERT_EQ(sampled.valid.size(), 50U);
  EXPECT_EQ(sampled.valid[0], 0);
  for (size_t k = 0; k < 50; ++k) {
    EXPECT_TRUE(sampled.samples[k].observed) << k;
    if (k > 0) {
      EXPECT_EQ(sampled.valid[k], 1) << k;
    }
    const double t = 5.9 - (49 - k) * 0.1;
    EXPECT_NEAR(sampled.samples[k].x, t, 1e-4) << k;
    EXPECT_NEAR(sampled.samples[k].yaw, 0.3, 1e-5) << k;
    EXPECT_NEAR(sampled.samples[k].vx, 1.0, 1e-3) << k;  // first step copies the next one
    EXPECT_NEAR(sampled.samples[k].vy, 0.0, 1e-3) << k;
  }
  EXPECT_TRUE(sampled.is_current());
  EXPECT_DOUBLE_EQ(sampled.z, 1.5);
}

TEST(AgentHistory, SingleMissingFrameIsInterpolated)
{
  // Step 29 (t = 3.9) is missing: bridged by the 0.2 s gap.
  const auto sampled = make_uniform(5.9, {3.9}).sample(spec(), 5.9, kMaxGap, kTolerance);
  EXPECT_TRUE(sampled.samples[29].observed);
  EXPECT_EQ(sampled.valid[29], 1);
  EXPECT_EQ(sampled.valid[30], 1);
  EXPECT_NEAR(sampled.samples[29].x, 3.9, 1e-4);
  EXPECT_NEAR(sampled.samples[29].vx, 1.0, 1e-3);
}

TEST(AgentHistory, GapLongerThanMaxGapIsNotBridged)
{
  // Observations in (2.9, 4.0) are missing: a 1.1 s gap.
  std::vector<double> skipped;
  for (int i = 30; i < 40; ++i) {
    skipped.push_back(0.1 * i);
  }
  const auto sampled = make_uniform(5.9, skipped).sample(spec(), 5.9, kMaxGap, kTolerance);
  // t = 2.9 is step 19, t = 4.0 is step 30.
  EXPECT_TRUE(sampled.samples[19].observed);  // copied: exactly on an observation
  EXPECT_EQ(sampled.valid[19], 1);
  for (size_t k = 20; k < 30; ++k) {
    EXPECT_FALSE(sampled.samples[k].observed) << k;
    EXPECT_EQ(sampled.valid[k], 0) << k;
    EXPECT_FLOAT_EQ(sampled.samples[k].vx, 0.0F) << k;
  }
  EXPECT_TRUE(sampled.samples[30].observed);
  EXPECT_EQ(sampled.valid[30], 0);  // previous step unobserved
  EXPECT_EQ(sampled.valid[31], 1);
  EXPECT_NEAR(sampled.samples[30].vx, 1.0, 1e-3);  // run start copies the next step
  EXPECT_TRUE(sampled.is_current());
}

TEST(AgentHistory, YawInterpolationTakesShortestArc)
{
  AgentHistory history("a", AgentType::PEDESTRIAN, 6.0);
  history.push({0.0, 0.0, 0.0, 0.0, 2.9});
  history.push({0.2, 0.0, 0.0, 0.0, -3.0});
  // Grid ends at 0.2; step 48 is t = 0.1, halfway.
  const auto sampled = history.sample(spec(), 0.2, kMaxGap, kTolerance);
  const double expected = 2.9 + 0.5 * (2.0 * M_PI - 5.9);
  EXPECT_NEAR(sampled.samples[48].yaw, expected, 1e-5);
  EXPECT_NEAR(sampled.samples[49].yaw, -3.0, 1e-5);
  EXPECT_NEAR(lerp_yaw(3.0, -3.0, 0.5), -M_PI, 1e-9);  // wraps to the lower bound of [-pi, pi)
}

TEST(AgentHistory, NewAgentIsObservedButNotValid)
{
  AgentHistory history("a", AgentType::CYCLIST, 6.0);
  history.push({10.0, 1.0, 2.0, 0.0, 0.0, 3.0, -1.0});
  const auto sampled = history.sample(spec(), 10.0, kMaxGap, kTolerance);
  EXPECT_TRUE(sampled.samples[49].observed);
  EXPECT_FALSE(sampled.samples[48].observed);
  EXPECT_FALSE(sampled.is_current());
  // No finite difference yet: the tracker's velocity estimate.
  EXPECT_DOUBLE_EQ(sampled.samples[49].vx, 3.0);
  EXPECT_DOUBLE_EQ(sampled.samples[49].vy, -1.0);
}

TEST(AgentHistory, FiniteDifferencesTakePrecedenceOverTheTrackerVelocity)
{
  AgentHistory history("a", AgentType::VEHICLE, 6.0);
  for (int i = 0; i < 3; ++i) {
    const double t = 0.1 * i;
    history.push({t, t * 1.0, 0.0, 0.0, 0.0, 7.0, 7.0});  // moving at 1 m/s, tracker says 7
  }
  const auto sampled = history.sample(spec(), 0.2, kMaxGap, kTolerance);
  for (size_t k = 47; k < 50; ++k) {
    EXPECT_NEAR(sampled.samples[k].vx, 1.0, 1e-6) << k;
    EXPECT_NEAR(sampled.samples[k].vy, 0.0, 1e-6) << k;
  }
  EXPECT_DOUBLE_EQ(sampled.samples[46].vx, 0.0);  // unobserved
}

TEST(AgentHistory, StaleAgentIsNotCurrent)
{
  const auto sampled = make_uniform(5.5).sample(spec(), 5.9, kMaxGap, kTolerance);
  EXPECT_FALSE(sampled.samples[49].observed);
  EXPECT_FALSE(sampled.is_current());
  EXPECT_TRUE(sampled.samples[45].observed);  // t = 5.5
  EXPECT_EQ(sampled.valid[45], 1);
}

TEST(AgentHistory, PushIgnoresNonMonotonicStampsAndPrunes)
{
  AgentHistory history("a", AgentType::VEHICLE, 1.0);
  history.push({1.0, 0.0, 0.0, 0.0, 0.0});
  history.push({0.5, 9.0, 9.0, 0.0, 0.0});  // older: ignored
  EXPECT_DOUBLE_EQ(history.latest_stamp(), 1.0);
  history.push({2.5, 0.0, 0.0, 0.0, 0.0});  // prunes the observation at 1.0
  const auto sampled = history.sample(spec(), 2.5, kMaxGap, kTolerance);
  EXPECT_FALSE(sampled.samples[34].observed);  // t = 1.0
}
}  // namespace autoware::qcnet
