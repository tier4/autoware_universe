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
#include "autoware/qcnet/heading_resolver.hpp"

#include <autoware_utils_geometry/geometry.hpp>
#include <autoware_utils_math/normalization.hpp>

#include <gtest/gtest.h>

#include <cmath>

namespace autoware::qcnet
{
namespace
{
using autoware_perception_msgs::msg::TrackedObjectKinematics;

TrackedObjectKinematics kinematics(
  const uint8_t availability, const double yaw, const double vx, const double vy = 0.0)
{
  TrackedObjectKinematics k;
  k.orientation_availability = availability;
  k.pose_with_covariance.pose.orientation =
    autoware_utils_geometry::create_quaternion_from_yaw(yaw);
  k.twist_with_covariance.twist.linear.x = vx;
  k.twist_with_covariance.twist.linear.y = vy;
  return k;
}

void expect_yaw(const double actual, const double expected)
{
  EXPECT_NEAR(autoware_utils_math::normalize_radian(actual - expected), 0.0, 1e-9)
    << actual << " vs " << expected;
}

constexpr auto kSignUnknown = TrackedObjectKinematics::SIGN_UNKNOWN;
constexpr auto kUnavailable = TrackedObjectKinematics::UNAVAILABLE;
constexpr auto kAvailable = TrackedObjectKinematics::AVAILABLE;
}  // namespace

TEST(HeadingResolver, SignUnknownIgnoresSlowVelocitySignNoise)
{
  HeadingResolver resolver(HeadingParams{0.5, 0.3});
  // A nearly stopped object whose velocity sign alternates: the heading must not flip.
  for (int i = 0; i < 10; ++i) {
    const double vx = (i % 2 == 0) ? 0.2 : -0.2;
    const auto r = resolver.update(kinematics(kSignUnknown, 1.0, vx), 0.1 * i);
    expect_yaw(r.yaw, 1.0);
    EXPECT_FALSE(r.reversed);
  }
}

TEST(HeadingResolver, SignUnknownFlipsAfterSustainedReverse)
{
  HeadingResolver resolver(HeadingParams{0.5, 0.3});
  expect_yaw(resolver.update(kinematics(kSignUnknown, 1.0, 2.0), 0.0).yaw, 1.0);
  // Backwards along the current heading: held until 0.3 s have passed.
  expect_yaw(resolver.update(kinematics(kSignUnknown, 1.0, -1.0), 0.1).yaw, 1.0);
  expect_yaw(resolver.update(kinematics(kSignUnknown, 1.0, -1.0), 0.2).yaw, 1.0);
  expect_yaw(resolver.update(kinematics(kSignUnknown, 1.0, -1.0), 0.3).yaw, 1.0);
  const auto flipped = resolver.update(kinematics(kSignUnknown, 1.0, -1.0), 0.4);
  expect_yaw(flipped.yaw, 1.0 + M_PI);
  EXPECT_TRUE(flipped.reversed);
  // Now moving forwards along the flipped heading: it stays.
  const auto next = resolver.update(kinematics(kSignUnknown, 1.0, -1.0), 0.5);
  expect_yaw(next.yaw, 1.0 + M_PI);
  EXPECT_FALSE(next.reversed);
}

TEST(HeadingResolver, SignUnknownInterruptedReverseDoesNotFlip)
{
  HeadingResolver resolver(HeadingParams{0.5, 0.3});
  resolver.update(kinematics(kSignUnknown, 0.0, 1.0), 0.0);
  resolver.update(kinematics(kSignUnknown, 0.0, -1.0), 0.1);
  resolver.update(kinematics(kSignUnknown, 0.0, -1.0), 0.2);
  resolver.update(kinematics(kSignUnknown, 0.0, 0.0), 0.3);  // interrupts the reverse run
  expect_yaw(resolver.update(kinematics(kSignUnknown, 0.0, -1.0), 0.4).yaw, 0.0);
  expect_yaw(resolver.update(kinematics(kSignUnknown, 0.0, -1.0), 0.5).yaw, 0.0);
}

TEST(HeadingResolver, SignUnknownFollowsTrackerAxisFlipContinuously)
{
  HeadingResolver resolver(HeadingParams{0.5, 0.3});
  expect_yaw(resolver.update(kinematics(kSignUnknown, 0.5, 1.0), 0.0).yaw, 0.5);
  // The tracker reports the same axis the other way round (with the velocity sign flipped too).
  const auto r = resolver.update(kinematics(kSignUnknown, 0.5 + M_PI, -1.0), 0.1);
  expect_yaw(r.yaw, 0.5);
  EXPECT_FALSE(r.reversed);
}

TEST(HeadingResolver, SignUnknownFirstObservationMovingBackwards)
{
  HeadingResolver resolver(HeadingParams{0.5, 0.3});
  expect_yaw(resolver.update(kinematics(kSignUnknown, 1.0, -1.0), 0.0).yaw, 1.0 + M_PI);
  HeadingResolver slow(HeadingParams{0.5, 0.3});
  expect_yaw(slow.update(kinematics(kSignUnknown, 1.0, -0.2), 0.0).yaw, 1.0);
}

TEST(HeadingResolver, UnavailableKeepsHeadingWhileSlow)
{
  HeadingResolver resolver(HeadingParams{0.5, 0.3});
  expect_yaw(resolver.update(kinematics(kUnavailable, 1.0, 0.1, 0.0), 0.0).yaw, 1.0);
  expect_yaw(resolver.update(kinematics(kUnavailable, 1.0, 0.0, 2.0), 0.1).yaw, 1.0 + M_PI / 2);
  // Slow with a noisy direction: the last confident heading is kept.
  expect_yaw(resolver.update(kinematics(kUnavailable, 1.0, -0.3, 0.1), 0.2).yaw, 1.0 + M_PI / 2);
  EXPECT_FALSE(resolver.update(kinematics(kUnavailable, 1.0, 0.0, 0.0), 0.3).reversed);
}

TEST(HeadingResolver, AvailableReportsTrackerReversal)
{
  HeadingResolver resolver(HeadingParams{0.5, 0.3});
  expect_yaw(resolver.update(kinematics(kAvailable, 0.2, 0.0), 0.0).yaw, 0.2);
  const auto turned = resolver.update(kinematics(kAvailable, 0.6, 0.0), 0.1);
  expect_yaw(turned.yaw, 0.6);
  EXPECT_FALSE(turned.reversed);
  const auto reversed = resolver.update(kinematics(kAvailable, 0.6 + M_PI, 0.0), 0.2);
  expect_yaw(reversed.yaw, 0.6 + M_PI);
  EXPECT_TRUE(reversed.reversed);
}

TEST(AgentHistory, ReverseHeadings)
{
  AgentHistory history("a", AgentType::VEHICLE, 10.0);
  for (int i = 0; i < 50; ++i) {
    history.push(AgentObservation{0.1 * i, 0.0, 0.0, 0.0, 0.3});
  }
  history.reverse_headings();
  const auto sampled = history.sample(ModelSpec{}, 4.9, 0.5, 0.05);
  expect_yaw(sampled.current().yaw, 0.3 + M_PI);
  expect_yaw(sampled.samples[10].yaw, 0.3 + M_PI);
}
}  // namespace autoware::qcnet
