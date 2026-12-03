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

#include "autoware/tensorrt_e2e/curvature_bias.hpp"
#include "autoware/tensorrt_e2e/derived_contract.hpp"
#include "autoware/tensorrt_e2e/engine_identity.hpp"
#include "autoware/tensorrt_e2e/planning_time.hpp"
#include "autoware/tensorrt_e2e/pose_discontinuity.hpp"
#include "autoware/tensorrt_e2e/rolling_latency.hpp"
#include "autoware/tensorrt_e2e/signal_history.hpp"
#include "autoware/tensorrt_e2e/start_accel.hpp"
#include "autoware/tensorrt_e2e/training_ego_shape.hpp"
#include <iostream>
#include <limits>
#include <sys/wait.h>
#include <unistd.h>
#include <vector>
using namespace autoware::tensorrt_e2e;
void check(bool ok) {
  if (!ok)
    throw std::runtime_error("Regression failed");
}
int main(int argc, char **argv) {
  if (argc != 2)
    throw std::runtime_error("Pass an empty scratch directory");
  const std::filesystem::path root(argv[1]);
  // The ego shape the model learned, chosen by the vehicle it runs on.
  check(std::string(training_ego_shape_for(2.75).vehicle) == "jpntaxi");
  check(std::string(training_ego_shape_for(4.76012).vehicle) == "j6");
  check(training_ego_shape_for(4.76012).length == 7.2369);
  for (const double unknown : {3.8, 1.0, std::numeric_limits<double>::quiet_NaN()}) {
    bool refused = false;
    try {
      training_ego_shape_for(unknown);
    } catch (const std::runtime_error &) {
      refused = true;
    }
    check(refused);
  }
  // The derived conventions this node feeds; a package stating any other is refused.
  check(feeds_derived_contract("derived-v10") && feeds_derived_contract("derived-v12"));
  check(feeds_derived_contract("derived-v13"));
  for (const char * other : {"derived-v9", "derived-v11", "derived-v14", "", "derived-v13 "})
    check(!feeds_derived_contract(other));
  check(derived_contracts_text() == "'derived-v10', 'derived-v12', 'derived-v13'");
  // The former table only for the data that carried it; derived-v13 is fed vehicle_info.
  check(ego_shape_from_training_table("derived-v10"));
  check(ego_shape_from_training_table("derived-v12"));
  check(!ego_shape_from_training_table("derived-v13"));
  const auto file = root / "graph.onnx";
  std::ofstream(file) << "original graph";
  const auto digest = file_sha256(file);
  const auto engine = root / "graph.engine";
  std::ofstream(engine) << "engine one";
  check(!engine_identity_matches(file.string(), engine.string()));
  record_engine_identity(file.string(), engine.string());
  check(engine_identity_matches(file.string(), engine.string()));
  check(!engine_identity_matches(file.string(), engine.string(), "fp16"));
  std::ofstream(engine) << "engine two";
  check(!engine_identity_matches(file.string(), engine.string()));
  record_engine_identity(file.string(), engine.string());
  // A load whose identity matches writes nothing: no temporary, no rename.
  const auto identity = std::filesystem::path(engine.string() + ".identity");
  const auto old_time = std::filesystem::file_time_type::clock::now() - std::chrono::hours(1);
  std::filesystem::last_write_time(identity, old_time);
  std::filesystem::permissions(root, std::filesystem::perms::owner_read |
                                         std::filesystem::perms::owner_exec);
  record_engine_identity(file.string(), engine.string());  // a read-only directory
  std::filesystem::permissions(root, std::filesystem::perms::owner_all);
  check(std::filesystem::last_write_time(identity) == old_time);
  // Processes building the same engine at once: each replaces the engine whole and records
  // it; none fails, nothing is left behind, and the pair the last one leaves matches.
  std::vector<pid_t> children;
  for (int child = 0; child < 8; ++child) {
    const pid_t pid = fork();
    if (pid == 0) {
      try {
        for (int round = 0; round < 50; ++round) {
          write_file_atomically(engine, "engine " + std::to_string(child));
          record_engine_identity(file.string(), engine.string());
        }
      } catch (const std::exception &e) {
        std::cerr << e.what() << "\n";
        _exit(1);
      }
      _exit(0);
    }
    check(pid > 0);
    children.push_back(pid);
  }
  for (const pid_t pid : children) {
    int status = 0;
    check(waitpid(pid, &status, 0) == pid && WIFEXITED(status) &&
          WEXITSTATUS(status) == 0);
  }
  check(engine_identity_matches(file.string(), engine.string()));
  for (const auto &entry : std::filesystem::directory_iterator(root))
    check(entry.path().string().find(".tmp") == std::string::npos);
  std::ofstream(file) << "wrong graph";
  check(file_sha256(file) != digest);
  check(!engine_identity_matches(file.string(), engine.string()));
  PoseContinuityLimits limits;
  check(!pose_discontinuous({100000, 0, 1, 0}, {100003, 0, 1, 0}, 0.1, limits));
  check(pose_discontinuous({100000, 0, 1, 0}, {100020, 0, 1, 0}, 0.1, limits));
  check(pose_discontinuous({0, 0, 1, 0}, {0, 0, 0, 1}, 0.1, limits));
  check(
      !pose_discontinuous({0, 0, -1, 0.001}, {0, 0, -1, -0.001}, 0.1, limits));
  RollingLatency latency;
  for (int i = 1; i <= 100; ++i)
    latency.add(i);
  check(latency.percentile(.95) == 95 && latency.percentile(.99) == 99);
  latency.add(-1);
  latency.add(std::numeric_limits<double>::infinity());
  check(latency.percentile(.99) == 99);
  for (int i = 0; i < 512; ++i)
    latency.add(7);
  check(latency.percentile(.99) == 7);
  latency.clear();
  check(latency.percentile(.95) == 0);
  // When the plan starts: a package and its graph must agree, and a planning-time plan
  // starts at the newest odometry, never before the cloud.
  const auto refuses = [](const auto &call) {
    try {
      call();
    } catch (const std::runtime_error &) {
      return true;
    }
    return false;
  };
  check(parse_planning_time("cloud_stamp") == PlanningTime::kCloudStamp);
  check(parse_planning_time("planning_time") == PlanningTime::kPlanningTime);
  check(refuses([] { parse_planning_time("now"); }));
  check(refuses([] { parse_planning_time(""); }));
  check(std::string(planning_time_name(PlanningTime::kPlanningTime)) == "planning_time");
  check(!refuses([] { check_planning_time_inputs(PlanningTime::kCloudStamp, false); }));
  check(!refuses([] { check_planning_time_inputs(PlanningTime::kPlanningTime, true); }));
  check(refuses([] { check_planning_time_inputs(PlanningTime::kCloudStamp, true); }));
  check(refuses([] { check_planning_time_inputs(PlanningTime::kPlanningTime, false); }));
  const int64_t cloud = 1'000'000'000;
  const int64_t odometry = cloud + 146'000'000;
  check(planning_stamp_ns(PlanningTime::kCloudStamp, cloud, odometry) == cloud);
  check(planning_stamp_ns(PlanningTime::kPlanningTime, cloud, odometry) == odometry);
  check(planning_stamp_ns(PlanningTime::kPlanningTime, cloud, cloud) == cloud);
  check(!planning_stamp_ns(PlanningTime::kPlanningTime, cloud, cloud - 1));
  // The curvature bias, tick for tick as OnePlanner's projects/resworld/curvature_bias.py
  // runs it over these frames (values printed by that function, L = 2.75 m): held at
  // rest and below 1 m/s, started on the first moving tick, signed through a reverse.
  {
    const double v[] = {0.0, 0.0, 0.5, 3.0, 6.0, 8.0, 8.0, 0.4, 0.0, 7.0, 9.0, -2.0, 10.0};
    const double r[] = {0.0, 0.01, 0.02, 0.05, 0.06, 0.08, -0.04, 0.0, 0.0, 0.07, 0.09, 0.01, 0.1};
    const double s[] = {0.01, 0.01, 0.02, 0.03, 0.02, 0.03, -0.01, 0.0, 0.0, 0.025, 0.03, 0.0,
                        0.028};
    const double b[] = {0.0, 0.0, 0.0, 5.754301851692e-03, 5.606624598994e-03,
                        5.288689733601e-03, 4.964257873251e-03, 4.964257873251e-03,
                        4.964257873251e-03, 4.766392655051e-03, 4.489436385117e-03,
                        4.026631111451e-03, 3.821252805637e-03};
    CurvatureBiasFilter filter(2.0, 1.0);
    for (int i = 0; i < 13; ++i) {
      filter.update(v[i], r[i], s[i], 2.75, 0.1);
      check(std::abs(filter.value() - b[i]) <= 1e-7 * std::abs(b[i]) + 1e-12);
    }
  }
  check(refuses([] { CurvatureBiasFilter(0.0, 1.0); }));
  check(!refuses([] { check_curvature_bias_inputs(false, false); }));
  check(!refuses([] { check_curvature_bias_inputs(true, true); }));
  check(refuses([] { check_curvature_bias_inputs(false, true); }));
  check(refuses([] { check_curvature_bias_inputs(true, false); }));
  // The predicted start's state: none before the first published plan, then the start that
  // plan returned and the seconds since its planning time; a clock that went back gives
  // dt <= 0, which the graph reads as none.
  {
    StartAccelState state;
    check(!state.has_value());
    check(state.inputs(100.0) == std::make_pair(0.0f, 0.0f));
    state.record(0.75f, 100.0);
    const auto [previous, dt_s] = state.inputs(100.1);
    check(previous == 0.75f && std::abs(dt_s - 0.1f) < 1e-5f);
    check(state.inputs(99.0).second < 0.0f);
    state.record(-0.5f, 100.1);
    check(state.inputs(100.3).first == -0.5f);
  }
  check(!refuses([] { check_start_accel_tensors(false, false, false); }));
  check(!refuses([] { check_start_accel_tensors(true, true, true); }));
  check(refuses([] { check_start_accel_tensors(true, true, false); }));
  check(refuses([] { check_start_accel_tensors(false, false, true); }));
  check(refuses([] { check_start_accel_tensors(true, false, true); }));
  // The signal history: a row is followed by its lanelet, not its slot (the devkit's
  // test_a_row_is_followed_by_its_lanelet_not_by_its_slot, at 0.5 s ticks here).
  {
    constexpr int64_t points = 2, channels = 13, offset = 8, rows = 3;
    const auto rows_of = [&](const std::vector<int> &lights) {
      std::vector<float> data(rows * points * channels, 0.0f);
      for (size_t r = 0; r < lights.size(); ++r)
        for (int64_t p = 0; p < points; ++p)
          data[(r * points + p) * channels + offset + lights[r]] = 1.0f;
      return data;
    };
    const auto light = [](const std::vector<float> &timeline, int64_t row, int step) {
      int hot = -1;
      for (int s = 0; s < SIGNAL_STATES; ++s)
        if (timeline[(row * 3 + step) * SIGNAL_STATES + s] == 1.0f) hot = s;
      return hot;  // -1: all zeros, not observed
    };
    const int green = 0, red = 2, none = 4;
    const int64_t A = 11, B = 22, E = 33, tick = 500'000'000;
    SignalHistory history(3, 0.5);
    history.update(0 * tick, {A, B}, rows_of({green, none}), rows, points, channels, offset);
    history.update(1 * tick, {B, A}, rows_of({none, green}), rows, points, channels, offset);
    const auto now =
      history.update(2 * tick, {B, A, E}, rows_of({none, red, red}), rows, points, channels, offset);
    check(light(now, 1, 0) == green && light(now, 1, 1) == green && light(now, 1, 2) == red);
    check(light(now, 0, 0) == none && light(now, 0, 2) == none);
    check(light(now, 2, 0) == -1 && light(now, 2, 1) == -1 && light(now, 2, 2) == red);
    // A stamp 0.3 s off the step is further than step_s / 2: not observed.
    SignalHistory sparse(2, 0.5);
    sparse.update(0, {A}, rows_of({green}), rows, points, channels, offset);
    const auto late = sparse.update(800'000'000, {A}, rows_of({red}), rows, points, channels, offset);
    check(late[0] == 0.0f && late[SIGNAL_STATES + red] == 1.0f);
    // Time going backwards (a replay restarted) forgets everything before.
    const auto reset = history.update(0, {A}, rows_of({red}), rows, points, channels, offset);
    check(light(reset, 0, 0) == -1 && light(reset, 0, 2) == red);
  }
  check(refuses([] { SignalHistory(0, 0.5); }));
  check(!refuses([] { check_signal_history_inputs(false, false, false); }));
  check(!refuses([] { check_signal_history_inputs(true, true, true); }));
  check(refuses([] { check_signal_history_inputs(false, true, true); }));
  check(refuses([] { check_signal_history_inputs(true, false, false); }));
  check(refuses([] { check_signal_history_inputs(true, true, false); }));
  std::cout << "Engine identity, pose reset, rolling latency, planning time, curvature bias, "
               "signal history: PASS\n";
}
