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

#include "autoware/qcnet/conversion.hpp"
#include "autoware/qcnet/postprocess.hpp"

#include <autoware_utils_geometry/geometry.hpp>
#include <autoware_utils_math/normalization.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <string>
#include <vector>

namespace autoware::qcnet
{
namespace
{
using autoware_perception_msgs::msg::TrackedObject;
using autoware_perception_msgs::msg::TrackedObjects;

TrackedObject tracked(
  const uint8_t uuid, const double x, const double y, const double yaw, const double vx)
{
  TrackedObject object;
  object.object_id.uuid.fill(0);
  object.object_id.uuid[0] = uuid;
  object.existence_probability = 0.9F;
  auto & pose = object.kinematics.pose_with_covariance.pose;
  pose.position.x = x;
  pose.position.y = y;
  pose.position.z = 0.5;
  pose.orientation = autoware_utils_geometry::create_quaternion_from_yaw(yaw);
  object.kinematics.twist_with_covariance.twist.linear.x = vx;
  return object;
}

/// One target with two meaningful modes: mode 0 goes straight ahead, mode 1 to the left.
QCNetOutput output()
{
  QCNetOutput out;
  out.num_targets = 1;
  out.trajectories.assign(6 * 60 * 2, 0.0F);
  for (int f = 0; f < 60; ++f) {
    out.trajectories[(0 * 60 + f) * 2] = static_cast<float>(f + 1);
    out.trajectories[(1 * 60 + f) * 2 + 1] = static_cast<float>(f + 1);
  }
  out.scores = {1.0F, 2.0F, 0.0F, 0.0F, 0.0F, 0.0F};
  return out;
}

PreprocessResult pre_result(const TrackedObject & target)
{
  PreprocessResult pre;
  pre.agents.push_back(AgentMeta{"ego", false, 0.0, 0.0, 0.0, 0.0});
  pre.agents.push_back(AgentMeta{to_agent_id(target), true, 10.0, 20.0, M_PI / 2, 0.5});
  pre.input.num_agents = 2;
  pre.input.num_targets = 1;
  pre.input.target_index = {1};
  return pre;
}
}  // namespace

TEST(Postprocess, SoftmaxSumsToOne)
{
  const std::vector<float> logits = {1.0F, 2.0F, 0.0F, 0.0F, 0.0F, 0.0F};
  const auto p = softmax(logits.data(), logits.size());
  double sum = 0.0;
  for (const auto v : p) {
    sum += v;
  }
  EXPECT_NEAR(sum, 1.0, 1e-12);
  EXPECT_NEAR(p[1], std::exp(2.0) / (std::exp(1.0) + std::exp(2.0) + 4.0), 1e-12);
}

TEST(Postprocess, TargetPathsInMapFrameSortedByProbability)
{
  const Postprocessor post(ModelSpec{}, PostprocessParams{0.0});
  const auto a = tracked(1, 10.0, 20.0, M_PI / 2, 0.0);
  const auto b = tracked(2, 0.0, 0.0, 0.0, 2.0);
  TrackedObjects objects;
  objects.header.frame_id = "map";
  objects.objects = {a, b};
  const auto out = output();
  const auto result = post.process(out, pre_result(a), objects);

  EXPECT_EQ(result.header.frame_id, "map");
  ASSERT_EQ(result.objects.size(), 2U);
  const auto & pa = result.objects[0];
  EXPECT_EQ(pa.object_id, a.object_id);
  EXPECT_FLOAT_EQ(pa.existence_probability, 0.9F);
  EXPECT_DOUBLE_EQ(pa.kinematics.initial_pose_with_covariance.pose.position.x, 10.0);
  ASSERT_EQ(pa.kinematics.predicted_paths.size(), 6U);
  double sum = 0.0;
  for (size_t k = 0; k < 6; ++k) {
    const auto & path = pa.kinematics.predicted_paths[k];
    ASSERT_EQ(path.path.size(), 61U);
    EXPECT_NEAR(rclcpp::Duration(path.time_step).seconds(), 0.1, 1e-9);
    sum += path.confidence;
    if (k > 0) {
      EXPECT_LE(path.confidence, pa.kinematics.predicted_paths[k - 1].confidence);
    }
    EXPECT_DOUBLE_EQ(path.path[0].position.x, 10.0);
    EXPECT_DOUBLE_EQ(path.path[0].position.z, 0.5);
  }
  EXPECT_NEAR(sum, 1.0, 1e-6);
  // Highest: mode 1 (local +y), which with yaw pi/2 points to -x in the map frame.
  const auto & best = pa.kinematics.predicted_paths[0];
  EXPECT_NEAR(best.path[1].position.x, 9.0, 1e-5);
  EXPECT_NEAR(best.path[1].position.y, 20.0, 1e-5);
  EXPECT_NEAR(best.path[60].position.x, -50.0, 1e-4);
  // Second: mode 0 (local +x) along the heading, facing +y.
  const auto & second = pa.kinematics.predicted_paths[1];
  EXPECT_NEAR(second.path[1].position.x, 10.0, 1e-5);
  EXPECT_NEAR(second.path[1].position.y, 21.0, 1e-5);
  EXPECT_NEAR(autoware_utils_geometry::get_rpy(second.path[1].orientation).z, M_PI / 2, 1e-6);
  // Zero modes stay in place and keep the current orientation.
  const auto & still = pa.kinematics.predicted_paths[2];
  EXPECT_NEAR(still.path[60].position.y, 20.0, 1e-5);
  EXPECT_NEAR(autoware_utils_geometry::get_rpy(still.path[60].orientation).z, M_PI / 2, 1e-6);

  // b was not decoded by the network: published without predicted paths.
  const auto & pb = result.objects[1];
  EXPECT_EQ(pb.object_id, b.object_id);
  EXPECT_TRUE(pb.kinematics.predicted_paths.empty());
}

TEST(Postprocess, ScoreThresholdAndSkippedInference)
{
  const auto a = tracked(1, 10.0, 20.0, M_PI / 2, 1.0);
  TrackedObjects objects;
  objects.objects = {a};
  const auto out = output();

  const Postprocessor strict(ModelSpec{}, PostprocessParams{0.5});
  const auto result = strict.process(out, pre_result(a), objects);
  ASSERT_EQ(result.objects[0].kinematics.predicted_paths.size(), 1U);  // only mode 1 (0.52)
  EXPECT_NEAR(result.objects[0].kinematics.predicted_paths[0].path[1].position.x, 9.0, 1e-5);
}

TEST(Postprocess, FirstPoseFacesThePredictionHeading)
{
  // The tracker reports yaw 0 but the prediction was made facing pi/2 (e.g. a resolved
  // SIGN_UNKNOWN heading): the path starts facing pi/2, not the tracker's orientation.
  const auto a = tracked(1, 10.0, 20.0, 0.0, 0.0);
  TrackedObjects objects;
  objects.objects = {a};
  const Postprocessor post(ModelSpec{}, PostprocessParams{0.0});
  const auto result = post.process(output(), pre_result(a), objects);
  const auto & path = result.objects[0].kinematics.predicted_paths[1];
  EXPECT_NEAR(autoware_utils_geometry::get_rpy(path.path[0].orientation).z, M_PI / 2, 1e-6);
  EXPECT_DOUBLE_EQ(path.path[0].position.x, 10.0);
  // The published initial pose stays the tracker's.
  EXPECT_NEAR(
    autoware_utils_geometry::get_rpy(
      result.objects[0].kinematics.initial_pose_with_covariance.pose.orientation)
      .z,
    0.0, 1e-9);
}

TEST(Postprocess, StationaryModeKeepsTheHeading)
{
  // A parked object: mode 0 jitters by a few centimetres around its position, mode 1 drives off.
  QCNetOutput out = output();
  for (int f = 0; f < 60; ++f) {
    out.trajectories[(0 * 60 + f) * 2] = (f % 2 == 0) ? 0.03F : -0.02F;
    out.trajectories[(0 * 60 + f) * 2 + 1] = (f % 3 == 0) ? 0.04F : -0.01F;
  }
  const auto a = tracked(1, 10.0, 20.0, M_PI / 2, 0.0);
  TrackedObjects objects;
  objects.objects = {a};
  const auto heading = [](const auto & pose) {
    return autoware_utils_geometry::get_rpy(pose.orientation).z;
  };

  // Disabled (0): the jittering mode's poses face the jitter.
  const auto loose = Postprocessor(ModelSpec{}, PostprocessParams{0.0, 0.0})
                       .process(out, pre_result(a), objects)
                       .objects[0]
                       .kinematics.predicted_paths[1];
  bool turned = false;
  for (const auto & pose : loose.path) {
    turned |= std::abs(autoware_utils_math::normalize_radian(heading(pose) - M_PI / 2)) > 0.5;
  }
  EXPECT_TRUE(turned);

  // Enabled: every pose of the jittering mode keeps the object's heading...
  const auto result = Postprocessor(ModelSpec{}, PostprocessParams{0.0, 1.0})
                        .process(out, pre_result(a), objects)
                        .objects[0]
                        .kinematics.predicted_paths;
  const auto & still = result[1];
  ASSERT_EQ(still.path.size(), 61U);
  for (const auto & pose : still.path) {
    EXPECT_NEAR(heading(pose), M_PI / 2, 1e-6);
  }
  // ...while the mode that moves still faces its waypoints (local +y is map -x here).
  const auto & moving = result[0];
  EXPECT_NEAR(std::abs(heading(moving.path[30])), M_PI, 1e-6);
}

TEST(Conversion, YawAndAgentType)
{
  using autoware_perception_msgs::msg::ObjectClassification;
  using autoware_perception_msgs::msg::TrackedObjectKinematics;
  auto object = tracked(1, 0.0, 0.0, 1.0, -1.0);
  object.kinematics.orientation_availability = TrackedObjectKinematics::AVAILABLE;
  EXPECT_NEAR(to_yaw(object.kinematics), 1.0, 1e-9);
  object.kinematics.orientation_availability = TrackedObjectKinematics::SIGN_UNKNOWN;
  EXPECT_NEAR(to_yaw(object.kinematics), 1.0 + M_PI, 1e-9);
  object.kinematics.orientation_availability = TrackedObjectKinematics::UNAVAILABLE;
  object.kinematics.twist_with_covariance.twist.linear.x = 0.0;
  object.kinematics.twist_with_covariance.twist.linear.y = 2.0;
  EXPECT_NEAR(to_yaw(object.kinematics), 1.0 + M_PI / 2, 1e-9);

  ObjectClassification c;
  c.label = ObjectClassification::TRUCK;
  c.probability = 1.0F;
  object.classification = {c};
  EXPECT_EQ(to_agent_type(object), AgentType::VEHICLE);
  object.classification[0].label = ObjectClassification::BUS;
  EXPECT_EQ(to_agent_type(object), AgentType::BUS);
  object.classification[0].label = ObjectClassification::UNKNOWN;
  EXPECT_EQ(to_agent_type(object), AgentType::UNKNOWN);
  EXPECT_FALSE(is_predictable(object));
  EXPECT_FALSE(is_predictable_label(ObjectClassification::HAZARD));
  EXPECT_FALSE(is_predictable_label(ObjectClassification::OVER_DRIVABLE));
  EXPECT_FALSE(is_predictable_label(ObjectClassification::UNDER_DRIVABLE));
  EXPECT_TRUE(is_predictable_label(ObjectClassification::CAR));
  EXPECT_TRUE(is_predictable_label(ObjectClassification::PEDESTRIAN));
  EXPECT_EQ(to_agent_id(object).size(), 32U);

  const auto obs = to_observation(object, 3.5);
  EXPECT_DOUBLE_EQ(obs.stamp, 3.5);
  EXPECT_DOUBLE_EQ(obs.z, 0.5);
  // The twist (0, 2) is rotated by the tracker's pose yaw (1.0), not the resolved heading.
  EXPECT_NEAR(obs.vx, -2.0 * std::sin(1.0), 1e-9);
  EXPECT_NEAR(obs.vy, 2.0 * std::cos(1.0), 1e-9);
}
}  // namespace autoware::qcnet
