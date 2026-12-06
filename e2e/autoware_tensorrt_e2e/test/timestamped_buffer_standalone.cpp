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

#include "autoware/tensorrt_e2e/scene_acceleration.hpp"
#include "autoware/tensorrt_e2e/timestamped_buffer.hpp"
#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include <cmath>
#include <iostream>
int main() {
  using autoware::tensorrt_e2e::TimestampedBuffer;
  TimestampedBuffer<double> buffer;
  for (int i = 0; i <= 100; ++i)
    buffer.insert(i * 10000000LL, i * 0.1, 300000000LL);
  assert(buffer.samples.front().stamp_ns == 700000000LL);
  auto b = buffer.bracket(955000000LL);
  assert(b);
  const auto &lo = buffer.samples[b->first];
  const auto &hi = buffer.samples[b->second];
  const double alpha =
      double(955000000LL - lo.stamp_ns) / (hi.stamp_ns - lo.stamp_ns);
  assert(std::abs((lo.value + alpha * (hi.value - lo.value)) - 9.55) < 1e-9);
  assert(!buffer.bracket(1001000000LL));
  assert(!buffer.bracket(699000000LL));
  auto n = buffer.samples.size();
  buffer.insert(1000000000LL, 42, 300000000LL);
  assert(buffer.samples.size() == n && buffer.samples.back().value == 42);
  assert(*buffer.at_or_before(1000000001LL, 100) == 42);
  assert(!buffer.at_or_before(1000000200LL, 100));
  assert(!buffer.at_or_before(0, 100));
  assert(buffer.insert(0, 0, 300000000LL));
  assert(buffer.samples.size() == 1);
  assert(buffer.bracket(0)->first == 0);
  // Irregular 50 Hz odometry, including missing samples, must still support
  // the training's 31-pose grid anchored to a non-grid LiDAR timestamp.
  TimestampedBuffer<double> history;
  for (int i = 0; i <= 200; ++i) {
    if (i == 53 || i == 109) continue;
    const int64_t stamp = i * 20000000LL + (i % 3) * 1000000LL;
    history.insert(stamp, stamp * 1e-9 * 10.0, 4000000000LL);
  }
  const int64_t lidar_stamp = 3955000000LL;
  for (int step = 0; step < 31; ++step) {
    const int64_t target = lidar_stamp - (30 - step) * 100000000LL;
    const auto bracket = history.bracket(target);
    assert(bracket);
    const auto & a = history.samples[bracket->first];
    const auto & b = history.samples[bracket->second];
    const double ratio = a.stamp_ns == b.stamp_ns ? 0.0 :
      double(target - a.stamp_ns) / (b.stamp_ns - a.stamp_ns);
    const double position = a.value + ratio * (b.value - a.value);
    assert(std::abs(position - target * 1e-9 * 10.0) < 1e-9);
  }
  std::cout << "31-pose 10 Hz grid from irregular odometry: PASS\n";
  // covers(): every sample stamped at or before the target has arrived once one stamped at
  // or after it is here -- the acceleration a pass waits for at its planning stamp.
  TimestampedBuffer<double> stream;
  assert(!stream.covers(0));
  stream.insert(1000, 1.0, 1000000);
  assert(stream.covers(999) && stream.covers(1000) && !stream.covers(1001));
  stream.insert(1020, 2.0, 1000000);
  assert(stream.covers(1020) && !stream.covers(1040));
  std::cout << "Stream coverage of a target stamp: PASS\n";
  // interpolate_or_hold(): T4Scene's rule, 200 ms.
  {
    constexpr int64_t kMs = 1000000, kMax = 200 * kMs;
    const auto lerp = [](double a, double b, double alpha) { return a + alpha * (b - a); };
    TimestampedBuffer<double> samples;
    samples.insert(1000 * kMs, 1.0, 10000 * kMs);
    samples.insert(1100 * kMs, 3.0, 10000 * kMs);
    samples.insert(1500 * kMs, 7.0, 10000 * kMs);
    const auto at = [&](int64_t ms) { return samples.interpolate_or_hold(ms * kMs, kMax, lerp); };
    assert(at(1000) && *at(1000) == 1.0 && *at(1100) == 3.0);   // on a sample
    assert(std::abs(*at(1025) - 1.5) < 1e-12);                   // between two
    assert(!at(900));                                            // only later samples
    assert(at(1300) && std::abs(*at(1300) - 5.0) < 1e-12);       // 200 ms from each side
    assert(!at(1200));                                           // 300 ms from the later one
    assert(!at(1301));                                           // 201 ms from the earlier one
    assert(*at(1500) == 7.0);
    assert(*at(1650) == 7.0);                                    // no later: previous held
    assert(!at(1701));                                           // held too long
  }
  std::cout << "Interpolate or hold previous: PASS\n";
  using namespace autoware::tensorrt_e2e;
  // scene_acceleration(): the ego turns at 1 rad/s while the world acceleration stays
  // (0, 1, 0); body-frame samples at 0 and 100 ms. The Scene's rule gives the exact body
  // value at 50 ms, a blend of the body samples does not.
  {
    constexpr int64_t kMs = 1000000;
    const auto yaw = [](int64_t ns) {
      const double h = ns * 1e-9 / 2.0;
      return Quat{0.0, 0.0, std::sin(h), std::cos(h)};
    };
    TimestampedBuffer<Vec3> body;
    for (const int64_t ms : {0, 100}) {
      const double a = ms * 1e-3;  // yaw: body = R(-yaw) (0, 1)
      body.insert(ms * kMs, Vec3{std::sin(a), std::cos(a), 0.0}, 10000 * kMs);
    }
    const auto orientation = [&](int64_t ns) -> std::optional<Quat> { return yaw(ns); };
    const auto linear = [](const Vec3 & v) { return v; };
    const auto got =
      scene_acceleration(body, 50 * kMs, 200 * kMs, yaw(50 * kMs), orientation, linear);
    assert(got && std::abs(got->x - std::sin(0.05)) < 1e-9);
    assert(std::abs(got->y - std::cos(0.05)) < 1e-9);
    const double blended_y = 0.5 * (1.0 + std::cos(0.1));
    assert(std::abs(blended_y - std::cos(0.05)) > 1e-4);  // body-frame blending differs
    // A sample without an orientation is dropped: the earlier one is held, still exact.
    const auto without_later = [&](int64_t ns) -> std::optional<Quat> {
      return ns == 0 ? std::optional<Quat>(yaw(ns)) : std::nullopt;
    };
    const auto held =
      scene_acceleration(body, 50 * kMs, 200 * kMs, yaw(50 * kMs), without_later, linear);
    assert(held && std::abs(held->x - std::sin(0.05)) < 1e-9);
    // Nothing within 200 ms: none.
    assert(!scene_acceleration(body, 400 * kMs, 200 * kMs, yaw(0), orientation, linear));
  }
  std::cout << "Scene acceleration through world axes: PASS\n";
  std::cout << "Timestamp buffer: interpolation, duration retention, "
               "duplicate, bounds, staleness and reset PASS\n";
}
