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

#include "autoware/qcnet/lanelet_map.hpp"

#include <lanelet2_core/primitives/Lanelet.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <string>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>

namespace autoware::qcnet
{
namespace
{
// Lanelet subtypes treated as drivable lanes, and their polygon type.
const std::unordered_map<std::string, PolygonType> kLaneSubtypes = {
  {"road", PolygonType::VEHICLE},    {"road_shoulder", PolygonType::VEHICLE},
  {"highway", PolygonType::VEHICLE}, {"play_street", PolygonType::VEHICLE},
  {"bus_lane", PolygonType::BUS},    {"bicycle_lane", PolygonType::BIKE},
};
constexpr const char * kCrosswalkSubtype = "crosswalk";

/// A boundary linestring oriented along the driving direction.
struct Bound
{
  lanelet::Id id{lanelet::InvalId};
  std::vector<lanelet::Id> node_ids;
  std::vector<Eigen::Vector3d> points;

  void reverse()
  {
    std::reverse(node_ids.begin(), node_ids.end());
    std::reverse(points.begin(), points.end());
  }
  const Eigen::Vector3d & front() const { return points.front(); }
  const Eigen::Vector3d & back() const { return points.back(); }
  const Eigen::Vector3d & middle() const { return points[points.size() / 2]; }
};

Bound to_bound(const lanelet::ConstLineString3d & linestring)
{
  Bound bound;
  bound.id = linestring.id();
  for (const auto & point : linestring) {
    bound.node_ids.push_back(point.id());
    bound.points.emplace_back(point.x(), point.y(), point.z());
  }
  return bound;
}

double cross2d(const Eigen::Vector2d & a, const Eigen::Vector2d & b)
{
  return a.x() * b.y() - a.y() * b.x();
}

/// Make both bounds point the same way, with `left` on the left of the driving direction
/// (`_orient_bounds`).
void orient_bounds(Bound & left, Bound & right)
{
  const auto dist = [](const Eigen::Vector3d & a, const Eigen::Vector3d & b) {
    return (a.head<2>() - b.head<2>()).norm();
  };
  const double same = dist(left.front(), right.front()) + dist(left.back(), right.back());
  const double flipped = dist(left.front(), right.back()) + dist(left.back(), right.front());
  if (flipped < same) {
    right.reverse();
  }
  const Eigen::Vector2d direction = (left.back().head<2>() + right.back().head<2>()) -
                                    (left.front().head<2>() + right.front().head<2>());
  const Eigen::Vector2d to_left = left.middle().head<2>() - right.middle().head<2>();
  if (cross2d(direction, to_left) < 0.0) {
    left.reverse();
    right.reverse();
  }
}

struct RawLane
{
  std::string id;
  Bound left;
  Bound right;
  PointType left_mark;
  PointType right_mark;
  PolygonType type;
  bool is_intersection;
};

/// A lane before topology indices are resolved (`t4_motion.lanelet_map.Lane`).
struct Lane
{
  std::string id;
  std::vector<Eigen::Vector3d> left;
  std::vector<Eigen::Vector3d> right;
  std::vector<Eigen::Vector3d> center;
  PointType left_mark;
  PointType right_mark;
  PolygonType type;
  bool is_intersection;
  std::vector<std::string> predecessors;
  std::vector<std::string> successors;
  std::optional<std::string> left_neighbor;
  std::optional<std::string> right_neighbor;
};

std::vector<Eigen::Vector2d> to_2d(const std::vector<Eigen::Vector3d> & points)
{
  std::vector<Eigen::Vector2d> out;
  out.reserve(points.size());
  for (const auto & p : points) {
    out.emplace_back(p.x(), p.y());
  }
  return out;
}

/// `_build_lanes`: resample bounds and link successors/neighbors through shared nodes/linestrings.
std::vector<Lane> build_lanes(const std::vector<RawLane> & raw, const double point_spacing)
{
  using NodeKey = std::pair<lanelet::Id, lanelet::Id>;
  // Successors: A ends where B starts (both bounds share end/start nodes).
  std::map<NodeKey, std::vector<std::string>> by_start;
  // Neighbors: A's left bound is B's right bound, traversed in the same direction.
  std::map<NodeKey, std::vector<std::string>> by_right_way;
  for (const auto & lane : raw) {
    by_start[{lane.left.node_ids.front(), lane.right.node_ids.front()}].push_back(lane.id);
    by_right_way[{lane.right.id, lane.right.node_ids.front()}].push_back(lane.id);
  }

  std::vector<Lane> lanes;
  std::unordered_map<std::string, size_t> index;
  for (const auto & lane : raw) {
    const double length =
      std::max(polyline_length(lane.left.points), polyline_length(lane.right.points));
    const auto num =
      std::max<size_t>(2, static_cast<size_t>(std::ceil(length / point_spacing)) + 1);
    Lane out;
    out.id = lane.id;
    out.left = resample_polyline(lane.left.points, num);
    out.right = resample_polyline(lane.right.points, num);
    out.center.reserve(num);
    for (size_t i = 0; i < num; ++i) {
      out.center.push_back((out.left[i] + out.right[i]) / 2.0);
    }
    out.left_mark = lane.left_mark;
    out.right_mark = lane.right_mark;
    out.type = lane.type;
    out.is_intersection = lane.is_intersection;
    if (
      const auto it = by_start.find({lane.left.node_ids.back(), lane.right.node_ids.back()});
      it != by_start.end()) {
      for (const auto & succ : it->second) {
        if (succ != lane.id) {
          out.successors.push_back(succ);
        }
      }
    }
    if (
      const auto it = by_right_way.find({lane.left.id, lane.left.node_ids.front()});
      it != by_right_way.end()) {
      for (const auto & neighbor : it->second) {
        if (neighbor != lane.id) {
          out.left_neighbor = neighbor;
          break;
        }
      }
    }
    index.emplace(out.id, lanes.size());
    lanes.push_back(std::move(out));
  }
  for (size_t i = 0; i < lanes.size(); ++i) {
    for (const auto & succ : lanes[i].successors) {
      lanes[index.at(succ)].predecessors.push_back(lanes[i].id);
    }
    if (lanes[i].left_neighbor) {
      lanes[index.at(*lanes[i].left_neighbor)].right_neighbor = lanes[i].id;
    }
  }
  return lanes;
}

/// `_split_long_lanes`: split lanes longer than `max_length` into chained pieces `<id>_<k>`.
std::vector<Lane> split_long_lanes(const std::vector<Lane> & lanes, const double max_length)
{
  std::unordered_map<std::string, std::vector<std::string>> pieces;
  std::vector<Lane> out;
  std::unordered_map<std::string, size_t> index;
  const auto add = [&](Lane lane) {
    index.emplace(lane.id, out.size());
    out.push_back(std::move(lane));
  };

  for (const auto & lane : lanes) {
    const auto num_pieces = std::max<size_t>(
      1, static_cast<size_t>(std::ceil(polyline_length(lane.center) / max_length)));
    const auto num_points = lane.center.size();
    if (num_pieces == 1 || num_points < 2 * num_pieces + 1) {
      pieces[lane.id] = {lane.id};
      Lane copy = lane;
      copy.predecessors.clear();
      copy.successors.clear();
      add(std::move(copy));
      continue;
    }
    // Consecutive pieces share their boundary point. Cut indices follow numpy's round-half-even.
    std::vector<size_t> cuts;
    for (size_t k = 0; k <= num_pieces; ++k) {
      const double value = static_cast<double>(num_points - 1) * static_cast<double>(k) /
                           static_cast<double>(num_pieces);
      cuts.push_back(static_cast<size_t>(std::nearbyint(value)));
    }
    std::vector<std::string> ids;
    for (size_t k = 0; k < num_pieces; ++k) {
      ids.push_back(lane.id + "_" + std::to_string(k));
    }
    pieces[lane.id] = ids;
    for (size_t k = 0; k < num_pieces; ++k) {
      const auto s = cuts[k];
      const auto e = cuts[k + 1];
      Lane piece;
      piece.id = ids[k];
      piece.left.assign(lane.left.begin() + s, lane.left.begin() + e + 1);
      piece.right.assign(lane.right.begin() + s, lane.right.begin() + e + 1);
      piece.center.assign(lane.center.begin() + s, lane.center.begin() + e + 1);
      piece.left_mark = lane.left_mark;
      piece.right_mark = lane.right_mark;
      piece.type = lane.type;
      piece.is_intersection = lane.is_intersection;
      if (k > 0) {
        piece.predecessors.push_back(ids[k - 1]);
      }
      if (k + 1 < num_pieces) {
        piece.successors.push_back(ids[k + 1]);
      }
      add(std::move(piece));
    }
  }

  for (const auto & lane : lanes) {
    const auto & own = pieces.at(lane.id);
    auto & first = out[index.at(own.front())];
    auto & last = out[index.at(own.back())];
    for (const auto & pred : lane.predecessors) {
      first.predecessors.push_back(pieces.at(pred).back());
    }
    for (const auto & succ : lane.successors) {
      last.successors.push_back(pieces.at(succ).front());
    }
    // Neighbors: pair each piece with the closest piece of the original neighbor.
    const auto assign_neighbor = [&](const std::optional<std::string> & neighbor, const bool left) {
      if (!neighbor) {
        return;
      }
      const auto & candidates = pieces.at(*neighbor);
      std::vector<Eigen::Vector2d> mids;
      for (const auto & c : candidates) {
        const auto & center = out[index.at(c)].center;
        mids.push_back(center[center.size() / 2].head<2>());
      }
      for (const auto & piece_id : own) {
        auto & piece = out[index.at(piece_id)];
        const Eigen::Vector2d mid = piece.center[piece.center.size() / 2].head<2>();
        size_t best = 0;
        double best_dist = std::numeric_limits<double>::infinity();
        for (size_t i = 0; i < mids.size(); ++i) {
          const double d = (mids[i] - mid).norm();
          if (d < best_dist) {
            best_dist = d;
            best = i;
          }
        }
        (left ? piece.left_neighbor : piece.right_neighbor) = candidates[best];
      }
    };
    assign_neighbor(lane.left_neighbor, true);
    assign_neighbor(lane.right_neighbor, false);
  }
  return out;
}

void set_bbox(Polygon & polygon)
{
  polygon.bbox_min = Eigen::Vector2d::Constant(std::numeric_limits<double>::infinity());
  polygon.bbox_max = -polygon.bbox_min;
  for (const auto * polyline : {&polygon.left, &polygon.right}) {
    for (const auto & p : *polyline) {
      polygon.bbox_min = polygon.bbox_min.cwiseMin(p);
      polygon.bbox_max = polygon.bbox_max.cwiseMax(p);
    }
  }
}

/// Crosswalk polygons (`_map_features`): forward and backward along the crossing direction.
std::pair<Polygon, Polygon> build_crosswalk(const std::string & id, Bound edge1, Bound edge2)
{
  orient_bounds(edge1, edge2);
  const Eigen::Vector3d start = (edge1.front() + edge2.front()) / 2.0;
  const Eigen::Vector3d end = (edge1.back() + edge2.back()) / 2.0;
  // Same convention as QCNet: the edge on the left of start->end is the left boundary.
  const Eigen::Vector3d mid1 = (edge1.front() + edge1.back()) / 2.0;
  const bool edge1_is_left = cross2d((end - start).head<2>(), (mid1 - start).head<2>()) > 0.0;
  const auto & left = edge1_is_left ? edge1.points : edge2.points;
  const auto & right = edge1_is_left ? edge2.points : edge1.points;
  const auto num_center = static_cast<size_t>(std::ceil((end - start).norm() / 2.0)) + 1;
  const auto left_resampled = resample_polyline(left, num_center);
  const auto right_resampled = resample_polyline(right, num_center);
  std::vector<Eigen::Vector3d> center;
  for (size_t i = 0; i < num_center; ++i) {
    center.push_back((left_resampled[i] + right_resampled[i]) / 2.0);
  }

  const auto make = [&](
                      const std::string & suffix, std::vector<Eigen::Vector2d> l,
                      std::vector<Eigen::Vector2d> r, std::vector<Eigen::Vector2d> c) {
    Polygon polygon;
    polygon.id = id + suffix;
    polygon.type = PolygonType::PEDESTRIAN;
    polygon.is_intersection = IntersectionFlag::NONE;
    polygon.left = std::move(l);
    polygon.right = std::move(r);
    polygon.center = std::move(c);
    polygon.left_mark = PointType::CROSSWALK;
    polygon.right_mark = PointType::CROSSWALK;
    set_bbox(polygon);
    return polygon;
  };
  auto left2d = to_2d(left);
  auto right2d = to_2d(right);
  auto center2d = to_2d(center);
  auto forward = make("_fwd", left2d, right2d, center2d);
  std::reverse(left2d.begin(), left2d.end());
  std::reverse(right2d.begin(), right2d.end());
  std::reverse(center2d.begin(), center2d.end());
  auto backward = make("_bwd", std::move(right2d), std::move(left2d), std::move(center2d));
  return {std::move(forward), std::move(backward)};
}
}  // namespace

double Polygon::orientation() const
{
  const Eigen::Vector2d d = center[1] - center[0];
  return std::atan2(d.y(), d.x());
}

std::optional<double> Polygon::squared_distance_within(
  const Eigen::Vector2d & xy, const double radius) const
{
  const Eigen::Vector2d clamped = xy.cwiseMax(bbox_min).cwiseMin(bbox_max);
  if ((clamped - xy).squaredNorm() > radius * radius) {
    return std::nullopt;
  }
  double best = std::numeric_limits<double>::infinity();
  for (const auto * polyline : {&left, &right}) {
    for (const auto & p : *polyline) {
      best = std::min(best, (p - xy).squaredNorm());
    }
  }
  return best <= radius * radius ? std::make_optional(best) : std::nullopt;
}

PointType mark_type(const lanelet::ConstLineString3d & linestring)
{
  static const std::vector<std::string> unpainted = {
    "virtual", "road_border", "curbstone", "guard_rail", "wall", "fence", "keepout"};
  static const std::unordered_map<std::string, PointType> painted = {
    {"dashed", PointType::DASHED_WHITE},
    {"solid", PointType::SOLID_WHITE},
    {"solid_solid", PointType::DOUBLE_SOLID_WHITE},
    {"dashed_dashed", PointType::DOUBLE_DASH_WHITE},
    {"dashed_solid", PointType::DASH_SOLID_WHITE},
    {"solid_dashed", PointType::SOLID_DASH_WHITE},
  };
  const auto type = linestring.attributeOr("type", std::string(""));
  const auto subtype = linestring.attributeOr("subtype", std::string(""));
  if (std::find(unpainted.begin(), unpainted.end(), type) != unpainted.end()) {
    return PointType::NONE;
  }
  if (type == "line_thin" || type == "line_thick") {
    const auto it = painted.find(subtype);
    return it == painted.end() ? PointType::UNKNOWN : it->second;
  }
  return PointType::UNKNOWN;
}

double polyline_length(const std::vector<Eigen::Vector3d> & points)
{
  double length = 0.0;
  for (size_t i = 1; i < points.size(); ++i) {
    length += (points[i].head<2>() - points[i - 1].head<2>()).norm();
  }
  return length;
}

std::vector<Eigen::Vector3d> resample_polyline(
  const std::vector<Eigen::Vector3d> & points, const size_t num)
{
  std::vector<double> dist{0.0};
  for (size_t i = 1; i < points.size(); ++i) {
    dist.push_back(dist.back() + (points[i].head<2>() - points[i - 1].head<2>()).norm());
  }
  std::vector<Eigen::Vector3d> out;
  out.reserve(num);
  if (dist.back() <= 0.0) {
    out.assign(num, points.front());
    return out;
  }
  for (size_t i = 0; i < num; ++i) {
    const double target = dist.back() * static_cast<double>(i) / static_cast<double>(num - 1);
    // np.interp: piecewise linear in arc length.
    auto upper = std::upper_bound(dist.begin(), dist.end(), target);
    if (upper == dist.end()) {
      out.push_back(points.back());
      continue;
    }
    if (upper == dist.begin()) {
      out.push_back(points.front());
      continue;
    }
    const auto j = static_cast<size_t>(upper - dist.begin());
    const double span = dist[j] - dist[j - 1];
    const double f = span > 0.0 ? (target - dist[j - 1]) / span : 0.0;
    out.push_back(points[j - 1] + f * (points[j] - points[j - 1]));
  }
  return out;
}

LaneletMapConverter::LaneletMapConverter(const double point_spacing, const double max_lane_length)
: point_spacing_(point_spacing), max_lane_length_(max_lane_length)
{
}

void LaneletMapConverter::convert(const lanelet::LaneletMapConstPtr & map)
{
  auto polygons = std::make_shared<const std::vector<Polygon>>(convert_map(*map));
  std::lock_guard<std::mutex> lock(mutex_);
  polygons_ = std::move(polygons);
}

PolygonsPtr LaneletMapConverter::polygons() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return polygons_;
}

std::vector<Polygon> LaneletMapConverter::convert_map(const lanelet::LaneletMap & map) const
{
  // Deterministic order: lanelets sorted by id (the training parser follows file order).
  std::vector<lanelet::ConstLanelet> lanelets(map.laneletLayer.begin(), map.laneletLayer.end());
  std::sort(lanelets.begin(), lanelets.end(), [](const auto & a, const auto & b) {
    return a.id() < b.id();
  });

  std::vector<RawLane> raw_lanes;
  std::vector<std::tuple<std::string, Bound, Bound>> crosswalks;
  for (const auto & lanelet : lanelets) {
    auto left = to_bound(lanelet.leftBound3d());
    auto right = to_bound(lanelet.rightBound3d());
    if (left.points.size() < 2 || right.points.size() < 2) {
      continue;
    }
    const auto subtype = lanelet.attributeOr("subtype", std::string("road"));
    orient_bounds(left, right);
    if (subtype == kCrosswalkSubtype) {
      crosswalks.emplace_back(std::to_string(lanelet.id()), std::move(left), std::move(right));
    } else if (const auto it = kLaneSubtypes.find(subtype); it != kLaneSubtypes.end()) {
      raw_lanes.push_back(
        RawLane{
          std::to_string(lanelet.id()), std::move(left), std::move(right),
          mark_type(lanelet.leftBound3d()), mark_type(lanelet.rightBound3d()), it->second,
          lanelet.hasAttribute("turn_direction")});
    }
  }

  const auto lanes = split_long_lanes(build_lanes(raw_lanes, point_spacing_), max_lane_length_);

  std::vector<Polygon> polygons;
  polygons.reserve(lanes.size() + 2 * crosswalks.size());
  std::unordered_map<std::string, size_t> index;
  for (const auto & lane : lanes) {
    Polygon polygon;
    polygon.id = lane.id;
    polygon.type = lane.type;
    polygon.is_intersection =
      lane.is_intersection ? IntersectionFlag::TRUE_ : IntersectionFlag::FALSE_;
    polygon.left = to_2d(lane.left);
    polygon.right = to_2d(lane.right);
    polygon.center = to_2d(lane.center);
    polygon.left_mark = lane.left_mark;
    polygon.right_mark = lane.right_mark;
    set_bbox(polygon);
    index.emplace(polygon.id, polygons.size());
    polygons.push_back(std::move(polygon));
  }
  for (size_t i = 0; i < lanes.size(); ++i) {
    for (const auto & pred : lanes[i].predecessors) {
      polygons[i].predecessors.push_back(index.at(pred));
    }
    for (const auto & succ : lanes[i].successors) {
      polygons[i].successors.push_back(index.at(succ));
    }
    if (lanes[i].left_neighbor) {
      polygons[i].left_neighbor = index.at(*lanes[i].left_neighbor);
    }
    if (lanes[i].right_neighbor) {
      polygons[i].right_neighbor = index.at(*lanes[i].right_neighbor);
    }
  }
  // Crosswalks: all forward polygons, then all backward ones (training order).
  std::vector<Polygon> backward;
  for (auto & [id, edge1, edge2] : crosswalks) {
    auto [fwd, bwd] = build_crosswalk(id, std::move(edge1), std::move(edge2));
    polygons.push_back(std::move(fwd));
    backward.push_back(std::move(bwd));
  }
  for (auto & bwd : backward) {
    polygons.push_back(std::move(bwd));
  }
  return polygons;
}

std::vector<size_t> crop_polygons(
  const std::vector<Polygon> & polygons, const Eigen::Vector2d & center, const double radius,
  const size_t max_num)
{
  std::vector<std::pair<size_t, double>> kept;
  for (size_t i = 0; i < polygons.size(); ++i) {
    if (const auto d = polygons[i].squared_distance_within(center, radius)) {
      kept.emplace_back(i, *d);
    }
  }
  if (kept.size() > max_num) {
    std::stable_sort(
      kept.begin(), kept.end(), [](const auto & a, const auto & b) { return a.second < b.second; });
    kept.resize(max_num);
    std::sort(
      kept.begin(), kept.end(), [](const auto & a, const auto & b) { return a.first < b.first; });
  }
  std::vector<size_t> indices;
  indices.reserve(kept.size());
  for (const auto & [i, _] : kept) {
    indices.push_back(i);
  }
  return indices;
}
}  // namespace autoware::qcnet
