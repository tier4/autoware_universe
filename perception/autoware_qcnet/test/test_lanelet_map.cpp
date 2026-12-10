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

#include <gtest/gtest.h>
#include <lanelet2_core/LaneletMap.h>
#include <lanelet2_core/primitives/Lanelet.h>

#include <cmath>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace autoware::qcnet
{
namespace
{
class Fixture
{
public:
  lanelet::Point3d point(const double x, const double y)
  {
    return lanelet::Point3d(next_id_++, x, y, 0.0);
  }

  lanelet::LineString3d line(
    const std::vector<lanelet::Point3d> & points, const lanelet::AttributeMap & attrs = {})
  {
    return lanelet::LineString3d(next_id_++, points, attrs);
  }

  lanelet::Lanelet lanelet(
    const lanelet::LineString3d & left, const lanelet::LineString3d & right,
    const lanelet::AttributeMap & attrs = {})
  {
    lanelet::Lanelet ll(next_id_++, left, right, attrs);
    map_->add(ll);
    return ll;
  }

  std::shared_ptr<lanelet::LaneletMap> map_ = std::make_shared<lanelet::LaneletMap>();

private:
  lanelet::Id next_id_{1};
};

const Polygon * find(const std::vector<Polygon> & polygons, const std::string & id)
{
  for (const auto & p : polygons) {
    if (p.id == id) {
      return &p;
    }
  }
  throw std::runtime_error("no polygon " + id);
}

size_t index_of(const std::vector<Polygon> & polygons, const std::string & id)
{
  return static_cast<size_t>(find(polygons, id) - polygons.data());
}
}  // namespace

TEST(LaneletMap, ResamplePolylineByArcLength)
{
  const std::vector<Eigen::Vector3d> points = {{0, 0, 0}, {3, 0, 1}, {3, 4, 2}};
  EXPECT_DOUBLE_EQ(polyline_length(points), 7.0);
  const auto out = resample_polyline(points, 8);
  ASSERT_EQ(out.size(), 8U);
  EXPECT_NEAR(out[0].x(), 0.0, 1e-9);
  EXPECT_NEAR(out[3].x(), 3.0, 1e-9);  // arc length 3.0: the corner
  EXPECT_NEAR(out[3].y(), 0.0, 1e-9);
  EXPECT_NEAR(out[3].z(), 1.0, 1e-9);
  EXPECT_NEAR(out[7].y(), 4.0, 1e-9);
  EXPECT_NEAR(out[5].y(), 2.0, 1e-9);  // arc length 5.0
  // Degenerate polyline repeats the first point.
  const auto same = resample_polyline({{1, 1, 0}, {1, 1, 0}}, 3);
  EXPECT_EQ(same.size(), 3U);
  EXPECT_DOUBLE_EQ(same[2].x(), 1.0);
}

TEST(LaneletMap, LanesTopologyAndCrosswalk)
{
  Fixture f;
  const lanelet::AttributeMap dashed = {{"type", "line_thin"}, {"subtype", "dashed"}};
  const lanelet::AttributeMap border = {{"type", "road_border"}};

  // A: x in [0, 20], y in [-1, 1], with a turn direction (intersection). B follows A.
  auto a_l0 = f.point(0, 1), a_l1 = f.point(20, 1), a_r0 = f.point(0, -1), a_r1 = f.point(20, -1);
  auto a_left = f.line({a_l0, a_l1}, dashed);
  auto a_right = f.line({a_r0, a_r1}, border);
  const auto a = f.lanelet(a_left, a_right, {{"subtype", "road"}, {"turn_direction", "straight"}});
  auto b_l1 = f.point(40, 1), b_r1 = f.point(40, -1);
  // B's bounds are stored reversed in the file: orientation must fix them.
  auto b_left = f.line({b_l1, a_l1}, dashed);
  auto b_right = f.line({b_r1, a_r1}, border);
  const auto b = f.lanelet(b_left, b_right, {{"subtype", "road"}});
  // C: left neighbor of A (its right bound is A's left bound), no subtype tag (defaults to road).
  auto c_left = f.line({f.point(0, 3), f.point(20, 3)}, dashed);
  const auto c = f.lanelet(c_left, a_left);
  // D: a 70 m bus lane, split into three pieces.
  auto d_left = f.line({f.point(100, 1), f.point(170, 1)}, border);
  auto d_right = f.line({f.point(100, -1), f.point(170, -1)}, border);
  const auto d = f.lanelet(d_left, d_right, {{"subtype", "bus_lane"}});
  // Crosswalk across x in [50, 54], along y in [0, 6].
  auto cw_e1 = f.line({f.point(50, 0), f.point(50, 6)});
  auto cw_e2 = f.line({f.point(54, 0), f.point(54, 6)});
  const auto cw = f.lanelet(cw_e1, cw_e2, {{"subtype", "crosswalk"}});
  // Ignored subtype.
  f.lanelet(
    f.line({f.point(0, 10), f.point(1, 10)}), f.line({f.point(0, 9), f.point(1, 9)}),
    {{"subtype", "walkway"}});

  const LaneletMapConverter converter(2.0, 30.0);
  const auto polygons = converter.convert_map(*f.map_);
  ASSERT_EQ(polygons.size(), 3U + 3U + 2U);

  const auto id = [](const lanelet::Lanelet & ll) { return std::to_string(ll.id()); };
  const auto & pa = *find(polygons, id(a));
  const auto & pb = *find(polygons, id(b));
  const auto & pc = *find(polygons, id(c));

  // Resampling: 20 m / 2 m + 1 = 11 points per bound, 30 segment vectors.
  ASSERT_EQ(pa.left.size(), 11U);
  EXPECT_EQ(pa.num_points(), 30U);
  EXPECT_NEAR(pa.left[5].x(), 10.0, 1e-9);
  EXPECT_NEAR(pa.left[5].y(), 1.0, 1e-9);
  EXPECT_NEAR(pa.center[5].y(), 0.0, 1e-9);
  EXPECT_NEAR(pa.position().x(), 0.0, 1e-9);
  EXPECT_NEAR(pa.orientation(), 0.0, 1e-9);
  EXPECT_EQ(pa.type, PolygonType::VEHICLE);
  EXPECT_EQ(pa.is_intersection, IntersectionFlag::TRUE_);
  EXPECT_EQ(pb.is_intersection, IntersectionFlag::FALSE_);
  EXPECT_EQ(pa.left_mark, PointType::DASHED_WHITE);
  EXPECT_EQ(pa.right_mark, PointType::NONE);
  EXPECT_EQ(pc.type, PolygonType::VEHICLE);

  // B was stored reversed; after orientation it runs from x = 20 to 40.
  EXPECT_NEAR(pb.position().x(), 20.0, 1e-9);
  EXPECT_NEAR(pb.left.front().y(), 1.0, 1e-9);

  // Topology.
  ASSERT_EQ(pa.successors.size(), 1U);
  EXPECT_EQ(pa.successors[0], index_of(polygons, id(b)));
  ASSERT_EQ(pb.predecessors.size(), 1U);
  EXPECT_EQ(pb.predecessors[0], index_of(polygons, id(a)));
  EXPECT_TRUE(pa.predecessors.empty());
  ASSERT_TRUE(pa.left_neighbor.has_value());
  EXPECT_EQ(*pa.left_neighbor, index_of(polygons, id(c)));
  EXPECT_FALSE(pa.right_neighbor.has_value());
  ASSERT_TRUE(pc.right_neighbor.has_value());
  EXPECT_EQ(*pc.right_neighbor, index_of(polygons, id(a)));

  // D: 36 points, cuts at round([0, 11.67, 23.33, 35]) = [0, 12, 23, 35].
  const auto & d0 = *find(polygons, id(d) + "_0");
  const auto & d1 = *find(polygons, id(d) + "_1");
  const auto & d2 = *find(polygons, id(d) + "_2");
  EXPECT_EQ(d0.center.size(), 13U);
  EXPECT_EQ(d1.center.size(), 12U);
  EXPECT_EQ(d2.center.size(), 13U);
  EXPECT_NEAR(d0.center.back().x(), d1.center.front().x(), 1e-9);
  EXPECT_EQ(d0.type, PolygonType::BUS);
  ASSERT_EQ(d0.successors.size(), 1U);
  EXPECT_EQ(d0.successors[0], index_of(polygons, id(d) + "_1"));
  ASSERT_EQ(d1.predecessors.size(), 1U);
  EXPECT_EQ(d1.predecessors[0], index_of(polygons, id(d) + "_0"));
  ASSERT_EQ(d1.successors.size(), 1U);
  EXPECT_TRUE(d2.successors.empty());

  // Crosswalk: forward then backward, at the end of the list.
  const auto & fwd = *find(polygons, id(cw) + "_fwd");
  const auto & bwd = *find(polygons, id(cw) + "_bwd");
  EXPECT_EQ(fwd.type, PolygonType::PEDESTRIAN);
  EXPECT_EQ(fwd.is_intersection, IntersectionFlag::NONE);
  EXPECT_EQ(fwd.left_mark, PointType::CROSSWALK);
  ASSERT_EQ(fwd.center.size(), 4U);  // ceil(6 / 2) + 1
  EXPECT_EQ(fwd.num_points(), 1U + 1U + 3U);
  EXPECT_NEAR(fwd.position().x(), 52.0, 1e-9);
  EXPECT_NEAR(fwd.position().y(), 0.0, 1e-9);
  EXPECT_NEAR(fwd.orientation(), M_PI / 2, 1e-9);
  EXPECT_NEAR(fwd.left.front().x(), 50.0, 1e-9);  // edge on the left of start->end
  EXPECT_NEAR(fwd.right.front().x(), 54.0, 1e-9);
  EXPECT_NEAR(bwd.position().y(), 6.0, 1e-9);
  EXPECT_NEAR(bwd.orientation(), -M_PI / 2, 1e-9);
  EXPECT_NEAR(bwd.left.front().x(), 54.0, 1e-9);  // reversed right edge
  EXPECT_NEAR(bwd.left.front().y(), 6.0, 1e-9);
  EXPECT_EQ(&polygons[polygons.size() - 1], &bwd);
  EXPECT_EQ(&polygons[polygons.size() - 2], &fwd);

  // Cropping around (10, 0): A (1 m), C (3 m) and B (10 m) are within 15 m.
  auto kept = crop_polygons(polygons, {10.0, 0.0}, 15.0, 100);
  ASSERT_EQ(kept.size(), 3U);
  EXPECT_TRUE(std::is_sorted(kept.begin(), kept.end()));
  kept = crop_polygons(polygons, {10.0, 0.0}, 15.0, 2);
  ASSERT_EQ(kept.size(), 2U);
  EXPECT_EQ(kept[0], std::min(index_of(polygons, id(a)), index_of(polygons, id(c))));
  EXPECT_EQ(kept[1], std::max(index_of(polygons, id(a)), index_of(polygons, id(c))));
  EXPECT_TRUE(crop_polygons(polygons, {300.0, 300.0}, 10.0, 100).empty());
}

TEST(LaneletMap, MarkTypes)
{
  Fixture f;
  const auto ls = [&](const lanelet::AttributeMap & attrs) {
    return lanelet::ConstLineString3d(f.line({f.point(0, 0), f.point(1, 0)}, attrs));
  };
  EXPECT_EQ(mark_type(ls({{"type", "virtual"}})), PointType::NONE);
  EXPECT_EQ(mark_type(ls({{"type", "curbstone"}, {"subtype", "high"}})), PointType::NONE);
  EXPECT_EQ(mark_type(ls({{"type", "line_thick"}, {"subtype", "solid"}})), PointType::SOLID_WHITE);
  EXPECT_EQ(
    mark_type(ls({{"type", "line_thin"}, {"subtype", "solid_solid"}})),
    PointType::DOUBLE_SOLID_WHITE);
  EXPECT_EQ(mark_type(ls({{"type", "line_thin"}, {"subtype", "zigzag"}})), PointType::UNKNOWN);
  EXPECT_EQ(mark_type(ls({{"type", "stop_line"}})), PointType::UNKNOWN);
  EXPECT_EQ(mark_type(ls({})), PointType::UNKNOWN);
}
}  // namespace autoware::qcnet
