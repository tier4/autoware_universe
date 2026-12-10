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
#include "autoware/qcnet/snapshot/pipeline.hpp"
#include "pipeline_test_utils.hpp"

#include <autoware_utils_geometry/geometry.hpp>

#include <gtest/gtest.h>
#include <lanelet2_core/LaneletMap.h>
#include <lanelet2_core/primitives/Lanelet.h>

#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace autoware::qcnet
{
namespace
{
using autoware_perception_msgs::msg::TrackedObject;
using autoware_perception_msgs::msg::TrackedObjects;
using nav_msgs::msg::Odometry;
using test::frame;
using test::object;
using test::odometry;
using test::straight_map;

/// Returns straight trajectories of 1 m per step along the target's heading, mode 0 preferred.
class FakeRuntime : public snapshot::Runtime
{
public:
  tl::expected<QCNetOutput, std::string> infer(const QCNetInput & input) override
  {
    last = input;
    ++calls;
    QCNetOutput out;
    out.num_targets = input.num_targets;
    out.trajectories.assign(static_cast<size_t>(input.num_targets) * 6 * 60 * 2, 0.0F);
    out.scores.assign(static_cast<size_t>(input.num_targets) * 6, 0.0F);
    for (int32_t t = 0; t < input.num_targets; ++t) {
      for (int f = 0; f < 60; ++f) {
        out.trajectories[((t * 6 + 0) * 60 + f) * 2] = static_cast<float>(f + 1);
      }
      out.scores[t * 6] = 3.0F;
    }
    return out;
  }
  QCNetInput last;
  int calls{0};
};

}  // namespace

TEST(SnapshotPipeline, PredictsEveryObjectAndReportsMissingInputs)
{
  auto fake = std::make_unique<FakeRuntime>();
  auto * runtime = fake.get();
  PipelineParams params;
  params.map_radius = 100.0;
  snapshot::Pipeline pipeline(ModelSpec{}, params, std::move(fake));

  // No map yet: an error, nothing to publish (the histories are still updated).
  const auto no_map = pipeline.run(frame(100.0, {object(1, 10.0, 0.0, 0.0)}), odometry(100.0, 0.0));
  ASSERT_FALSE(no_map.has_value());
  EXPECT_EQ(no_map.error(), "no map");
  EXPECT_EQ(runtime->calls, 0);

  pipeline.set_map(straight_map());
  EXPECT_TRUE(pipeline.has_map());

  // Histories were already updated by the frame without a map, so the object has a valid history.
  auto out = pipeline.run(frame(100.1, {object(1, 10.1, 0.0, 0.0)}), odometry(100.1, 0.1)).value();
  EXPECT_EQ(out.stats.num_agents, 2);
  EXPECT_EQ(out.stats.num_targets, 1);
  EXPECT_EQ(out.stats.num_polygons, 4);  // the 100 m lanelet is split into 30 m pieces
  EXPECT_EQ(runtime->calls, 1);
  ASSERT_EQ(out.objects.objects.size(), 1U);
  EXPECT_EQ(out.objects.objects[0].kinematics.predicted_paths.size(), 6U);

  // A second object appears: seen for the first time, it is still a target (invalid history).
  out =
    pipeline
      .run(
        frame(100.2, {object(1, 10.2, 0.0, 0.0), object(2, -5.0, 1.0, 1.0)}), odometry(100.2, 0.2))
      .value();
  EXPECT_EQ(out.stats.num_agents, 3);
  EXPECT_EQ(out.stats.num_targets, 2);
  EXPECT_EQ(runtime->calls, 2);
  ASSERT_EQ(runtime->last.target_index.size(), 2U);
  EXPECT_EQ(runtime->last.target_index[0], 1);
  EXPECT_EQ(runtime->last.target_index[1], 2);
  EXPECT_EQ(runtime->last.agent_valid[2 * 50 + 49], 0);  // no history yet
  // Inputs are ego-centered: the ego's current position is the origin.
  EXPECT_FLOAT_EQ(runtime->last.agent_position[(0 * 50 + 49) * 2], 0.0F);
  EXPECT_FLOAT_EQ(runtime->last.agent_position[(1 * 50 + 49) * 2], 10.0F);
  EXPECT_EQ(runtime->last.agent_valid[1 * 50 + 49], 1);
  EXPECT_EQ(runtime->last.agent_valid[1 * 50 + 47], 0);
  EXPECT_EQ(runtime->last.agent_type[1], 0);
  ASSERT_EQ(out.objects.objects.size(), 2U);
  const auto & predicted = out.objects.objects[0];
  ASSERT_EQ(predicted.kinematics.predicted_paths.size(), 6U);
  EXPECT_NEAR(predicted.kinematics.predicted_paths[0].path[1].position.x, 11.2, 1e-5);
  EXPECT_NEAR(predicted.kinematics.predicted_paths[0].path[60].position.x, 70.2, 1e-4);
  EXPECT_GT(predicted.kinematics.predicted_paths[0].confidence, 0.7F);  // softmax of [3, 0, ...]
  EXPECT_EQ(out.objects.objects[1].kinematics.predicted_paths.size(), 6U);  // new object: predicted
  EXPECT_EQ(pipeline.last_input().num_agents, 3);

  // Far from the map: an error.
  const auto far = pipeline.run(frame(100.3, {object(1, 10.3, 0.0, 0.0)}), odometry(100.3, 500.0));
  ASSERT_FALSE(far.has_value());
  EXPECT_EQ(far.error(), "no map polygon within map_radius of the ego");
  EXPECT_EQ(runtime->calls, 2);

  // Stale odometry: an error.
  const auto stale = pipeline.run(frame(101.0, {object(1, 11.0, 0.0, 0.0)}), odometry(100.3, 0.3));
  ASSERT_FALSE(stale.has_value());
  EXPECT_EQ(stale.error(), "ego odometry is not available at the objects' stamp");
}

TEST(SnapshotPipeline, ReportsInferenceErrors)
{
  class FailingRuntime : public snapshot::Runtime
  {
  public:
    tl::expected<QCNetOutput, std::string> infer(const QCNetInput &) override
    {
      return tl::make_unexpected(std::string("boom"));
    }
  };
  snapshot::Pipeline pipeline(ModelSpec{}, PipelineParams{}, std::make_unique<FailingRuntime>());
  pipeline.set_map(straight_map());
  // Even a first-seen object is a target, so the failing network is reached at once.
  const auto out = pipeline.run(frame(10.0, {object(1, 0.0, 0.0, 0.0)}), odometry(10.0, 0.0));
  ASSERT_FALSE(out.has_value());
  EXPECT_EQ(out.error(), "boom");
}

TEST(SnapshotPipeline, ForgetsAgentsAfterTimeout)
{
  auto fake = std::make_unique<FakeRuntime>();
  auto * runtime = fake.get();
  PipelineParams params;
  params.history_timeout = 0.3;
  snapshot::Pipeline pipeline(ModelSpec{}, params, std::move(fake));
  pipeline.set_map(straight_map());
  EXPECT_TRUE(
    pipeline.run(frame(10.0, {object(1, 0.0, 0.0, 0.0)}), odometry(10.0, 0.0)).has_value());
  EXPECT_TRUE(
    pipeline.run(frame(10.1, {object(1, 0.1, 0.0, 0.0)}), odometry(10.1, 0.0)).has_value());
  EXPECT_EQ(runtime->last.agent_valid[1 * 50 + 49], 1);
  // An empty frame has nothing to predict: no inference, nothing to publish.
  const auto empty = pipeline.run(frame(10.2, {}), odometry(10.2, 0.0)).value();
  EXPECT_TRUE(empty.objects.objects.empty());
  EXPECT_EQ(runtime->calls, 2);
  // The object vanished for 0.2 s (within the timeout): its history is interpolated across the gap.
  EXPECT_TRUE(
    pipeline.run(frame(10.3, {object(1, 0.3, 0.0, 0.0)}), odometry(10.3, 0.0)).has_value());
  EXPECT_EQ(runtime->last.agent_valid[1 * 50 + 49], 1);
  // Gone for longer than the timeout: forgotten, so it comes back without a history.
  EXPECT_TRUE(pipeline.run(frame(10.8, {}), odometry(10.8, 0.0)).has_value());
  EXPECT_TRUE(
    pipeline.run(frame(10.9, {object(1, 0.9, 0.0, 0.0)}), odometry(10.9, 0.0)).has_value());
  EXPECT_EQ(runtime->last.agent_valid[1 * 50 + 49], 0);
  EXPECT_EQ(runtime->last.num_targets, 1);
}
TEST(SnapshotPipeline, UnpredictableObjectsAreContextOnly)
{
  using autoware_perception_msgs::msg::ObjectClassification;
  auto fake = std::make_unique<FakeRuntime>();
  auto * runtime = fake.get();
  snapshot::Pipeline pipeline(ModelSpec{}, PipelineParams{}, std::move(fake));
  pipeline.set_map(straight_map());
  // Only a hazard: nothing to decode, published without paths, the network is not run.
  auto out =
    pipeline
      .run(
        frame(10.0, {object(1, 5.0, 0.0, 0.0, ObjectClassification::HAZARD)}), odometry(10.0, 0.0))
      .value();
  EXPECT_EQ(runtime->calls, 0);
  EXPECT_EQ(out.stats.num_agents, 2);
  EXPECT_EQ(out.stats.num_targets, 0);
  ASSERT_EQ(out.objects.objects.size(), 1U);
  EXPECT_TRUE(out.objects.objects[0].kinematics.predicted_paths.empty());
  // With a car next to it: the hazard is context (agent row) but not a target.
  out = pipeline
          .run(
            frame(
              10.1, {object(1, 5.1, 0.0, 0.0, ObjectClassification::HAZARD),
                     object(2, -5.0, 0.0, 0.0, ObjectClassification::UNKNOWN),
                     object(3, 10.0, 0.0, 0.0, ObjectClassification::PEDESTRIAN)}),
            odometry(10.1, 0.0))
          .value();
  EXPECT_EQ(runtime->calls, 1);
  EXPECT_EQ(out.stats.num_agents, 4);
  EXPECT_EQ(out.stats.num_targets, 1);
  ASSERT_EQ(runtime->last.target_index.size(), 1U);
  EXPECT_EQ(runtime->last.target_index[0], 3);
  ASSERT_EQ(out.objects.objects.size(), 3U);
  EXPECT_TRUE(out.objects.objects[0].kinematics.predicted_paths.empty());
  EXPECT_TRUE(out.objects.objects[1].kinematics.predicted_paths.empty());
  EXPECT_EQ(out.objects.objects[2].kinematics.predicted_paths.size(), 6U);
}
}  // namespace autoware::qcnet
