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
#include "autoware/qcnet/stream/pipeline.hpp"
#include "pipeline_test_utils.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace autoware::qcnet
{
namespace
{
using test::frame;
using test::object;
using test::odometry;
using test::straight_map;

/// Straight trajectories of 1 m per step along the target's heading, mode 0 preferred.
QCNetOutput straight_output(const int32_t num_targets)
{
  QCNetOutput out;
  out.num_targets = num_targets;
  out.trajectories.assign(static_cast<size_t>(num_targets) * 6 * 60 * 2, 0.0F);
  out.scores.assign(static_cast<size_t>(num_targets) * 6, 0.0F);
  for (int32_t t = 0; t < num_targets; ++t) {
    for (int f = 0; f < 60; ++f) {
      out.trajectories[((t * 6 + 0) * 60 + f) * 2] = static_cast<float>(f + 1);
    }
    out.scores[t * 6] = 3.0F;
  }
  return out;
}

class FakeStreamRuntime : public stream::Runtime
{
public:
  explicit FakeStreamRuntime(const int32_t num_slots = 16) : slots_(num_slots) {}
  int32_t num_slots() const override { return slots_; }
  tl::expected<void, std::string> encode_map(const QCNetInput & input) override
  {
    map = input;
    ++map_calls;
    return {};
  }
  tl::expected<void, std::string> step(
    const QCNetInput & input, const std::vector<int32_t> & slots) override
  {
    step_input = input;
    step_slots = slots;
    ++step_calls;
    return {};
  }
  tl::expected<QCNetOutput, std::string> decode(
    const QCNetInput & input, const std::vector<int32_t> & slots) override
  {
    decode_input = input;
    decode_slots = slots;
    ++decode_calls;
    return straight_output(input.num_targets);
  }
  void reset() override { ++reset_calls; }

  QCNetInput map, step_input, decode_input;
  std::vector<int32_t> step_slots, decode_slots;
  int map_calls{0}, step_calls{0}, decode_calls{0}, reset_calls{0};

private:
  int32_t slots_;
};

class FakeRuntime : public snapshot::Runtime
{
public:
  tl::expected<QCNetOutput, std::string> infer(const QCNetInput & input) override
  {
    last = input;
    return straight_output(input.num_targets);
  }
  QCNetInput last;
};

PipelineParams stream_params()
{
  PipelineParams params;
  params.stream.map_radius = 100.0;
  params.stream.map_update_distance = 10.0;
  return params;
}

float position_x(const QCNetInput & in, const int32_t row, const int32_t t)
{
  return in.agent_position[(static_cast<size_t>(row) * 50 + static_cast<size_t>(t)) * 2];
}
}  // namespace

TEST(StreamPipeline, StepsOncePerMessageAndPredictsValidTargets)
{
  auto fake = std::make_unique<FakeStreamRuntime>();
  auto * rt = fake.get();
  stream::Pipeline pipeline(ModelSpec{}, stream_params(), std::move(fake));

  const auto no_map = pipeline.run(frame(10.0, {object(1, 10.0, 0.0, 0.0)}), odometry(10.0, 0.0));
  ASSERT_FALSE(no_map.has_value());
  EXPECT_EQ(no_map.error(), "no map");
  EXPECT_EQ(rt->step_calls, 0);

  pipeline.set_map(straight_map());
  // First step of the stream: the object is observed but not valid yet (all-invalid history);
  // it is still a target, predicted from its current pose.
  auto out = pipeline.run(frame(10.1, {object(1, 10.1, 0.0, 0.0)}), odometry(10.1, 0.0)).value();
  EXPECT_EQ(rt->map_calls, 1);
  EXPECT_EQ(rt->step_calls, 1);
  EXPECT_EQ(rt->decode_calls, 1);
  EXPECT_EQ(out.stats.num_agents, 2);
  EXPECT_EQ(out.stats.num_targets, 1);
  EXPECT_EQ(out.stats.num_polygons, 4);
  ASSERT_EQ(rt->decode_input.target_index, std::vector<int32_t>({1}));
  EXPECT_EQ(rt->decode_input.agent_valid[1 * 50 + 49], 0);
  // No previous step: the current velocity is the tracker's (1 m/s along the object's yaw 0).
  EXPECT_FLOAT_EQ(rt->step_input.agent_velocity[(1 * 50 + 49) * 2], 1.0F);
  ASSERT_EQ(out.objects.objects.size(), 1U);
  ASSERT_EQ(out.objects.objects[0].kinematics.predicted_paths.size(), 6U);
  EXPECT_NEAR(out.objects.objects[0].kinematics.predicted_paths[0].path[1].position.x, 11.1, 1e-5);

  out = pipeline.run(frame(10.2, {object(1, 10.2, 0.0, 0.0)}), odometry(10.2, 0.0)).value();
  EXPECT_EQ(rt->step_calls, 2);
  EXPECT_EQ(rt->decode_calls, 2);
  EXPECT_EQ(out.stats.num_targets, 1);
  // Rows: the ego, then the object; the slots stay with their tracks.
  ASSERT_EQ(rt->step_slots, std::vector<int32_t>({0, 1}));
  EXPECT_EQ(rt->decode_slots, rt->step_slots);
  ASSERT_EQ(rt->decode_input.target_index, std::vector<int32_t>({1}));
  // Positions are relative to the map encoding's center (the ego when it was encoded).
  EXPECT_FLOAT_EQ(position_x(rt->step_input, 1, 49), 10.2F);
  EXPECT_FLOAT_EQ(position_x(rt->step_input, 1, 48), 10.1F);
  EXPECT_NEAR(rt->step_input.agent_velocity[(1 * 50 + 49) * 2], 1.0F, 1e-4);
  EXPECT_EQ(rt->step_input.agent_valid[1 * 50 + 49], 1);
  EXPECT_EQ(rt->step_input.agent_valid[1 * 50 + 48], 0);
  ASSERT_EQ(out.objects.objects[0].kinematics.predicted_paths.size(), 6U);
  EXPECT_NEAR(out.objects.objects[0].kinematics.predicted_paths[0].path[1].position.x, 11.2, 1e-5);

  // A message within half a step of the previous one adds no step.
  out = pipeline.run(frame(10.21, {object(1, 10.21, 0.0, 0.0)}), odometry(10.21, 0.0)).value();
  EXPECT_EQ(rt->step_calls, 2);
  EXPECT_EQ(rt->decode_calls, 3);
}

TEST(StreamPipeline, CatchesUpMissedSteps)
{
  auto fake = std::make_unique<FakeStreamRuntime>();
  auto * rt = fake.get();
  stream::Pipeline pipeline(ModelSpec{}, stream_params(), std::move(fake));
  pipeline.set_map(straight_map());
  ASSERT_TRUE(pipeline.run(frame(10.0, {object(1, 0.0, 0.0, 0.0)}), odometry(10.0, 0.0)));
  ASSERT_TRUE(pipeline.run(frame(10.1, {object(1, 0.1, 0.0, 0.0)}), odometry(10.1, 0.0)));
  // 10.2 and 10.3 are missing: three steps, the skipped ones interpolated.
  ASSERT_TRUE(pipeline.run(frame(10.4, {object(1, 0.4, 0.0, 0.0)}), odometry(10.4, 0.0)));
  EXPECT_EQ(rt->step_calls, 5);
  EXPECT_EQ(pipeline.state().step_index(), 4);
  for (int32_t t = 45; t < 50; ++t) {
    EXPECT_NEAR(position_x(rt->step_input, 1, t), 0.1F * static_cast<float>(t - 45), 1e-5) << t;
  }
  EXPECT_EQ(rt->step_input.agent_valid[1 * 50 + 45], 0);
  EXPECT_EQ(rt->step_input.agent_valid[1 * 50 + 49], 1);
}

TEST(StreamPipeline, ReencodesTheMapAfterMovingAndRestartsAfterGaps)
{
  auto fake = std::make_unique<FakeStreamRuntime>();
  auto * rt = fake.get();
  stream::Pipeline pipeline(ModelSpec{}, stream_params(), std::move(fake));
  pipeline.set_map(straight_map(-200.0, 200.0));
  for (int k = 0; k <= 15; ++k) {
    const double t = 10.0 + 0.1 * k;
    const double x = 1.0 * k;  // the ego moves 1 m per step
    ASSERT_TRUE(pipeline.run(frame(t, {object(1, x + 5.0, 0.0, 0.0)}), odometry(t, x)));
  }
  EXPECT_EQ(rt->map_calls, 2);  // at x = 0, then at x = 11 (more than 10 m away)
  EXPECT_NEAR(position_x(rt->step_input, 0, 49), 4.0F, 1e-4);  // ego at 15, center at 11
  EXPECT_NEAR(position_x(rt->step_input, 1, 49), 9.0F, 1e-4);
  EXPECT_EQ(rt->reset_calls, 1);  // the first message starts the stream

  // A new map is encoded at the next step.
  pipeline.set_map(straight_map(-200.0, 200.0));
  ASSERT_TRUE(pipeline.run(frame(11.6, {object(1, 21.0, 0.0, 0.0)}), odometry(11.6, 16.0)));
  EXPECT_EQ(rt->map_calls, 3);

  // A gap longer than the window restarts the stream.
  ASSERT_TRUE(pipeline.run(frame(20.0, {object(1, 21.0, 0.0, 0.0)}), odometry(20.0, 16.0)));
  EXPECT_EQ(rt->reset_calls, 2);
  EXPECT_EQ(pipeline.state().step_index(), 0);
  // So does time going backwards.
  ASSERT_TRUE(pipeline.run(frame(15.0, {object(1, 21.0, 0.0, 0.0)}), odometry(15.0, 16.0)));
  EXPECT_EQ(rt->reset_calls, 3);
}

TEST(StreamPipeline, DropsAgentsWithoutFreeSlots)
{
  auto fake = std::make_unique<FakeStreamRuntime>(2);
  auto * rt = fake.get();
  stream::Pipeline pipeline(ModelSpec{}, stream_params(), std::move(fake));
  pipeline.set_map(straight_map());
  const auto out =
    pipeline
      .run(frame(10.0, {object(1, 1.0, 0.0, 0.0), object(2, 2.0, 0.0, 0.0)}), odometry(10.0, 0.0))
      .value();
  EXPECT_EQ(out.stats.num_agents, 2);
  EXPECT_EQ(out.stats.num_dropped_agents, 1U);
  EXPECT_EQ(rt->step_input.num_agents, 2);
}

TEST(StreamPipeline, WindowsMatchTheFullPipelineOnASynchronousStream)
{
  auto fake_full = std::make_unique<FakeRuntime>();
  auto * full_rt = fake_full.get();
  auto fake_stream = std::make_unique<FakeStreamRuntime>();
  auto * stream_rt = fake_stream.get();
  snapshot::Pipeline full(ModelSpec{}, stream_params(), std::move(fake_full));
  stream::Pipeline stream(ModelSpec{}, stream_params(), std::move(fake_stream));
  full.set_map(straight_map(-200.0, 200.0));
  stream.set_map(straight_map(-200.0, 200.0));

  for (int k = 0; k < 70; ++k) {
    const double t = 100.0 + 0.1 * k;
    std::vector<autoware_perception_msgs::msg::TrackedObject> objects;
    objects.push_back(object(1, 0.5 * k, 1.0, 0.0));
    objects.push_back(object(2, 30.0 - 0.3 * k, -1.0, M_PI));
    if (k >= 30) {
      objects.push_back(object(3, 10.0, 0.2 * (k - 30), M_PI / 2));  // appears later
    }
    const auto msg = frame(t, objects);
    const auto odom = odometry(t, 0.2 * k);
    ASSERT_TRUE(full.run(msg, odom));
    ASSERT_TRUE(stream.run(msg, odom));
  }

  // Same agents and windows (up to the frame origin) at every valid step.
  const auto & a = full.last_input();
  const auto & b = stream_rt->decode_input;
  ASSERT_EQ(a.num_agents, b.num_agents);
  ASSERT_EQ(a.num_targets, b.num_targets);
  // `a` is centered on the current ego, `b` on the ego when the map was last encoded.
  const double ego_x = 0.2 * 69;
  const double center_x = ego_x - static_cast<double>(position_x(b, 0, 49));
  for (int32_t n = 0; n < a.num_agents; ++n) {
    for (int32_t t = 0; t < 50; ++t) {
      const auto i = static_cast<size_t>(n * 50 + t);
      ASSERT_EQ(a.agent_valid[i], b.agent_valid[i]) << n << " " << t;
      if (!a.agent_valid[i]) {
        continue;
      }
      EXPECT_NEAR(a.agent_position[i * 2] + ego_x, b.agent_position[i * 2] + center_x, 1e-4);
      EXPECT_NEAR(a.agent_position[i * 2 + 1], b.agent_position[i * 2 + 1], 1e-4);
      EXPECT_NEAR(a.agent_heading[i], b.agent_heading[i], 1e-5);
      EXPECT_NEAR(a.agent_velocity[i * 2], b.agent_velocity[i * 2], 1e-3);
      EXPECT_NEAR(a.agent_velocity[i * 2 + 1], b.agent_velocity[i * 2 + 1], 1e-3);
    }
  }
  EXPECT_EQ(full_rt->last.target_index, b.target_index);
}
}  // namespace autoware::qcnet
