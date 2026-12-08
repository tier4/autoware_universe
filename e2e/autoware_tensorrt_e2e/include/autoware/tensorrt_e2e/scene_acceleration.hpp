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

#ifndef AUTOWARE__TENSORRT_E2E__SCENE_ACCELERATION_HPP_
#define AUTOWARE__TENSORRT_E2E__SCENE_ACCELERATION_HPP_

#include "autoware/tensorrt_e2e/timestamped_buffer.hpp"

#include <cmath>
#include <cstdint>
#include <optional>

namespace autoware::tensorrt_e2e
{

struct Vec3
{
  double x, y, z;
};

struct Quat
{
  double x, y, z, w;
};

inline Quat slerp(const Quat & a, Quat b, const double t)
{
  double dot = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
  if (dot < 0.0) {
    b = {-b.x, -b.y, -b.z, -b.w};
    dot = -dot;
  }
  double wa = 1.0 - t, wb = t;
  if (dot < 0.9995) {
    const double angle = std::acos(dot), s = std::sin(angle);
    wa = std::sin((1.0 - t) * angle) / s;
    wb = std::sin(t * angle) / s;
  }
  Quat q{wa * a.x + wb * b.x, wa * a.y + wb * b.y, wa * a.z + wb * b.z, wa * a.w + wb * b.w};
  const double norm = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
  return {q.x / norm, q.y / norm, q.z / norm, q.w / norm};
}

//! q v q^-1 for a unit quaternion q.
inline Vec3 rotate(const Quat & q, const Vec3 & v)
{
  const Vec3 c1{q.y * v.z - q.z * v.y, q.z * v.x - q.x * v.z, q.x * v.y - q.y * v.x};
  const Vec3 t{2.0 * c1.x, 2.0 * c1.y, 2.0 * c1.z};
  const Vec3 c2{q.y * t.z - q.z * t.y, q.z * t.x - q.x * t.z, q.x * t.y - q.y * t.x};
  return {v.x + q.w * t.x + c2.x, v.y + q.w * t.y + c2.y, v.z + q.w * t.z + c2.z};
}

/**
 * @brief The body-axes acceleration at ``target_ns`` by the Scene writer's rule
 * (e2e-data-producer t4scene_writer._acceleration_at): each sample is rotated into world
 * axes by the orientation at its own stamp (``orientation_at(stamp_ns)``; a sample without
 * one is dropped), the world vectors are interpolated or held at the target
 * (TimestampedBuffer::interpolate_or_hold), and the result is rotated back by
 * ``target_orientation``. No velocity scale: the Scene carries raw dynamics.
 *
 * @param linear  The body-axes acceleration of a sample, as Vec3.
 */
template <class T, class OrientationAt, class Linear>
std::optional<Vec3> scene_acceleration(
  const TimestampedBuffer<T> & samples, const int64_t target_ns, const int64_t max_delta_ns,
  const Quat & target_orientation, OrientationAt orientation_at, Linear linear)
{
  TimestampedBuffer<Vec3> world;
  for (const auto & sample : samples.samples) {
    const auto q = orientation_at(sample.stamp_ns);
    const Vec3 body = linear(sample.value);
    if (q && std::isfinite(body.x) && std::isfinite(body.y) && std::isfinite(body.z)) {
      world.samples.push_back({sample.stamp_ns, rotate(*q, body)});
    }
  }
  const auto at = world.interpolate_or_hold(
    target_ns, max_delta_ns, [](const Vec3 & lo, const Vec3 & hi, const double alpha) {
      return Vec3{
        lo.x + alpha * (hi.x - lo.x), lo.y + alpha * (hi.y - lo.y), lo.z + alpha * (hi.z - lo.z)};
    });
  if (!at) {
    return std::nullopt;
  }
  const Quat inverse{-target_orientation.x, -target_orientation.y, -target_orientation.z,
                     target_orientation.w};
  return rotate(inverse, *at);
}

}  // namespace autoware::tensorrt_e2e

#endif  // AUTOWARE__TENSORRT_E2E__SCENE_ACCELERATION_HPP_
