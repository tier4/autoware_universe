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

#include "autoware/ml_planner/utils/virtual_motion_experiment.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

namespace autoware::ml_planner::utils::motion_experiment
{
namespace
{
constexpr double kWheelbase = 4.76;
constexpr double kMaxSteer = 0.6;
constexpr double kMinSpeed = 0.2;
}  // namespace

TEST(VirtualMotionExperimentTest, ZeroBlendKeepsTheMeasuredSteering)
{
  EXPECT_DOUBLE_EQ(blend(0.1, -0.3, 0.0), 0.1);
  EXPECT_DOUBLE_EQ(blend(0.1, -0.3, 1.0), -0.3);
  EXPECT_DOUBLE_EQ(blend(0.0, 0.2, 0.5), 0.1);
}

TEST(VirtualMotionExperimentTest, BlendMustBeWithinZeroAndOne)
{
  EXPECT_TRUE(valid_blend(0.0));
  EXPECT_TRUE(valid_blend(1.0));
  EXPECT_FALSE(valid_blend(-0.01));
  EXPECT_FALSE(valid_blend(1.01));
  EXPECT_FALSE(valid_blend(std::numeric_limits<double>::quiet_NaN()));
}

TEST(VirtualMotionExperimentTest, SteeringFollowsTheKinematicBicycleModel)
{
  // 0.02 rad of yaw over 0.2 s at 5 m/s: yaw rate 0.1 rad/s.
  const auto e = estimate(0.0, 0.02, 0.2, 5.0, kWheelbase, kMaxSteer, kMinSpeed);
  ASSERT_TRUE(e.steering_valid);
  EXPECT_NEAR(e.rate, 0.1, 1e-12);
  EXPECT_NEAR(e.steering, std::atan(kWheelbase * 0.1 / 5.0), 1e-12);
}

TEST(VirtualMotionExperimentTest, YawDifferenceIsWrappedAcrossPi)
{
  const auto e = estimate(M_PI - 0.01, -M_PI + 0.01, 0.2, 5.0, kWheelbase, kMaxSteer, kMinSpeed);
  ASSERT_TRUE(e.steering_valid);
  EXPECT_NEAR(e.rate, 0.1, 1e-9);
}

TEST(VirtualMotionExperimentTest, SteeringIsClampedToTheSteeringLimit)
{
  // 0.18 rad over 0.2 s (0.9 rad/s) at 1 m/s asks for far more than the limit.
  const auto e = estimate(0.0, 0.18, 0.2, 1.0, kWheelbase, kMaxSteer, kMinSpeed);
  ASSERT_TRUE(e.steering_valid);
  EXPECT_DOUBLE_EQ(e.steering, kMaxSteer);
}

TEST(VirtualMotionExperimentTest, NoEstimateBelowTheMovingSpeed)
{
  const auto e = estimate(0.0, 0.02, 0.2, 0.1, kWheelbase, kMaxSteer, kMinSpeed);
  EXPECT_FALSE(e.steering_valid);
  EXPECT_TRUE(e.rate_valid);
}

TEST(VirtualMotionExperimentTest, NoEstimateForAYawJump)
{
  // 0.3 rad over 0.2 s is 1.5 rad/s, above the 0.95 rad/s plausibility limit.
  const auto e = estimate(0.0, 0.3, 0.2, 5.0, kWheelbase, kMaxSteer, kMinSpeed);
  EXPECT_FALSE(e.steering_valid);
  EXPECT_FALSE(e.rate_valid);
}

TEST(VirtualMotionExperimentTest, NoEstimateForInvalidInputs)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(estimate(nan, 0.0, 0.2, 5.0, kWheelbase, kMaxSteer, kMinSpeed).steering_valid);
  EXPECT_FALSE(estimate(0.0, 0.0, 0.0, 5.0, kWheelbase, kMaxSteer, kMinSpeed).steering_valid);
  EXPECT_FALSE(estimate(0.0, 0.0, 0.2, 5.0, 0.0, kMaxSteer, kMinSpeed).steering_valid);
  EXPECT_FALSE(estimate(0.0, 0.0, 0.2, 5.0, kWheelbase, 0.0, kMinSpeed).steering_valid);
}
}  // namespace autoware::ml_planner::utils::motion_experiment
