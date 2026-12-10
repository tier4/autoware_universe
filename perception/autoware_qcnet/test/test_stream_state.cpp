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

#include "autoware/qcnet/stream/state.hpp"

#include <gtest/gtest.h>

#include <string>
#include <vector>

namespace autoware::qcnet
{
namespace
{
stream::StepAgent agent(const std::string & id, const double x)
{
  return stream::StepAgent{id, AgentType::VEHICLE, true, 0.0, x, 0.0, 0.0};
}
}  // namespace

TEST(StreamState, AssignsSlotsAndKeepsTheEncodedHistory)
{
  stream::State state(4, 5);
  EXPECT_EQ(state.step_index(), -1);
  EXPECT_EQ(state.step({agent("a", 0.0)}, 0.1), std::vector<int32_t>({0}));
  EXPECT_EQ(state.step({agent("b", 5.0), agent("a", 1.0)}, 0.1), std::vector<int32_t>({1, 0}));
  EXPECT_EQ(state.step_index(), 1);
  EXPECT_EQ(state.current_slots(), std::vector<int32_t>({1, 0}));

  const auto a = state.history(0);
  EXPECT_EQ(a.id, "a");
  ASSERT_EQ(a.samples.size(), 5U);
  EXPECT_FALSE(a.samples[2].observed);
  EXPECT_TRUE(a.samples[3].observed);
  EXPECT_TRUE(a.samples[4].observed);
  EXPECT_DOUBLE_EQ(a.samples[4].x, 1.0);
  EXPECT_DOUBLE_EQ(a.samples[4].vx, 10.0);  // (1 - 0) / 0.1
  EXPECT_DOUBLE_EQ(a.samples[3].vx, 0.0);   // first step of the run: the tracker's (zero) estimate
  EXPECT_EQ(a.valid, std::vector<uint8_t>({0, 0, 0, 0, 1}));
  EXPECT_TRUE(a.is_current());

  const auto b = state.history(1);
  EXPECT_EQ(b.valid, std::vector<uint8_t>({0, 0, 0, 0, 0}));
  EXPECT_TRUE(b.current().observed);

  // A step without "b": its newest sample is unobserved, the older one stays.
  state.step({agent("a", 2.0)}, 0.1);
  const auto b2 = state.history(1);
  EXPECT_TRUE(b2.samples[3].observed);
  EXPECT_FALSE(b2.samples[4].observed);
  EXPECT_EQ(state.window_slots(), std::vector<int32_t>({0, 1}));
}

TEST(StreamState, FreesSlotsOutsideTheWindowWithoutLeakingHistory)
{
  stream::State state(2, 3);
  state.step({agent("a", 0.0), agent("b", 1.0)}, 0.1);
  state.step({agent("b", 1.1)}, 0.1);
  state.step({agent("b", 1.2)}, 0.1);
  // "a" was last written 3 steps ago: no longer in the window, its slot is free again.
  EXPECT_EQ(state.step({agent("b", 1.3), agent("c", 9.0)}, 0.1), std::vector<int32_t>({1, 0}));
  const auto c = state.history(0);
  EXPECT_EQ(c.id, "c");
  EXPECT_FALSE(c.samples[0].observed);
  EXPECT_FALSE(c.samples[1].observed);
  EXPECT_TRUE(c.samples[2].observed);
}

TEST(StreamState, FirstStepOfARunTakesTheTrackerVelocity)
{
  stream::State state(2, 4);
  auto a = agent("a", 0.0);
  a.vx = 3.0;
  a.vy = -1.0;
  state.step({a}, 0.1);
  EXPECT_DOUBLE_EQ(state.history(0).current().vx, 3.0);
  EXPECT_DOUBLE_EQ(state.history(0).current().vy, -1.0);

  // Once the previous step is observed, the finite difference wins.
  a.x = 0.5;
  state.step({a}, 0.1);
  const auto h = state.history(0);
  EXPECT_DOUBLE_EQ(h.current().vx, 5.0);
  EXPECT_DOUBLE_EQ(h.current().vy, 0.0);
  EXPECT_DOUBLE_EQ(h.samples[2].vx, 3.0);  // the encoded sample is final
}

TEST(StreamState, ForgetAndFullSlots)
{
  stream::State state(1, 3);
  EXPECT_EQ(state.step({agent("a", 0.0), agent("b", 1.0)}, 0.1), std::vector<int32_t>({0, -1}));
  EXPECT_EQ(state.current_slots(), std::vector<int32_t>({0}));
  state.forget("a");
  EXPECT_TRUE(state.window_slots().empty());
  EXPECT_EQ(state.step({agent("a", 0.1)}, 0.1), std::vector<int32_t>({0}));
  const auto a = state.history(0);
  EXPECT_FALSE(a.samples[1].observed);  // restarted
  EXPECT_EQ(a.valid.back(), 0);

  state.reset();
  EXPECT_EQ(state.step_index(), -1);
  EXPECT_TRUE(state.window_slots().empty());
}
}  // namespace autoware::qcnet
