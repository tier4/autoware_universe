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

#ifndef AUTOWARE__QCNET__LANELET_MAP_HPP_
#define AUTOWARE__QCNET__LANELET_MAP_HPP_

#include "autoware/qcnet/types.hpp"

#include <Eigen/Core>

#include <lanelet2_core/LaneletMap.h>
#include <lanelet2_core/primitives/LineString.h>

#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace autoware::qcnet
{
/**
 * A map polygon in QCNet's representation: a lane segment or one direction of a
 * crosswalk. `left`, `right` and `center` are polylines in the map frame along the driving
 * direction; the network consumes their segment vectors (see `num_points`).
 */
struct Polygon
{
  std::string id;
  PolygonType type{PolygonType::VEHICLE};
  IntersectionFlag is_intersection{IntersectionFlag::FALSE_};
  std::vector<Eigen::Vector2d> left;
  std::vector<Eigen::Vector2d> right;
  std::vector<Eigen::Vector2d> center;
  PointType left_mark{PointType::NONE};
  PointType right_mark{PointType::NONE};
  // Topology as indices into the owning vector; links to polygons outside a crop are dropped there.
  std::vector<size_t> predecessors;
  std::vector<size_t> successors;
  std::optional<size_t> left_neighbor;
  std::optional<size_t> right_neighbor;
  // Bounding box of `left` and `right`, for cropping.
  Eigen::Vector2d bbox_min{0.0, 0.0};
  Eigen::Vector2d bbox_max{0.0, 0.0};

  Eigen::Vector2d position() const { return center.front(); }
  double orientation() const;
  /// Number of segment vectors: (|left| - 1) + (|right| - 1) + (|center| - 1).
  size_t num_points() const { return left.size() + right.size() + center.size() - 3; }
  /// Squared distance from `xy` to the nearest point of `left` or `right`, if within `radius`.
  std::optional<double> squared_distance_within(const Eigen::Vector2d & xy, double radius) const;
};

using PolygonsPtr = std::shared_ptr<const std::vector<Polygon>>;

/**
 * Converts a Lanelet2 map into QCNet polygons, mirroring the training code
 * (`t4_motion.lanelet_map.LaneletMap.from_osm`): lanelets of drivable subtypes become lane
 * segments with bounds resampled to `point_spacing`, lanes longer than `max_lane_length` are split
 * into chained pieces, successors/neighbors come from shared boundary nodes and linestrings, and
 * crosswalks become two polygons (one per direction).
 */
class LaneletMapConverter
{
public:
  LaneletMapConverter(double point_spacing, double max_lane_length);

  /// Convert the whole map (call once per map message).
  void convert(const lanelet::LaneletMapConstPtr & map);

  /// The converted polygons, or nullptr before the first `convert`.
  PolygonsPtr polygons() const;

  /// Convert in place without touching the stored result (used by tests and `convert`).
  std::vector<Polygon> convert_map(const lanelet::LaneletMap & map) const;

private:
  double point_spacing_;
  double max_lane_length_;
  mutable std::mutex mutex_;
  PolygonsPtr polygons_;
};

/**
 * Indices of the polygons with any boundary point within `radius` of `center`, in their original
 * order. If more than `max_num` qualify, the nearest `max_num` are kept.
 */
std::vector<size_t> crop_polygons(
  const std::vector<Polygon> & polygons, const Eigen::Vector2d & center, double radius,
  size_t max_num);

/// Lane-mark type of a boundary linestring (`t4_motion.lanelet_map.mark_type`).
PointType mark_type(const lanelet::ConstLineString3d & linestring);

/// Resample a polyline to `num` points equally spaced by 2D arc length (`resample_polyline`).
std::vector<Eigen::Vector3d> resample_polyline(
  const std::vector<Eigen::Vector3d> & points, size_t num);

/// 2D length of a polyline (`polyline_length`).
double polyline_length(const std::vector<Eigen::Vector3d> & points);
}  // namespace autoware::qcnet

#endif  // AUTOWARE__QCNET__LANELET_MAP_HPP_
