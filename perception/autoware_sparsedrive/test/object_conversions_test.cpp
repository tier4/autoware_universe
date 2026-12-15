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

#include "autoware/sparsedrive/ros/object_conversions.hpp"

#include "autoware/sparsedrive/ros/online_map_markers.hpp"
#include "autoware/sparsedrive/ros/parameters.hpp"
#include "autoware/sparsedrive/ros/point_cloud_conversions.hpp"

#include <autoware/point_types/types.hpp>

#include <autoware_perception_msgs/msg/object_classification.hpp>

#include <gtest/gtest.h>

#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace autoware::sparsedrive
{
namespace test
{
using autoware_perception_msgs::msg::ObjectClassification;

TEST(RosUtilsTest, MapsDetectionClassNamesToLabelsInClassOrder)
{
  const auto labels = object_labels(
    {"car", "traffic_cone"}, {{"traffic_cone", "HAZARD"}, {"car", "CAR"}, {"bus", "BUS"}});
  EXPECT_EQ(
    labels, (std::vector<std::uint8_t>{ObjectClassification::CAR, ObjectClassification::HAZARD}));
}

TEST(RosUtilsTest, RejectsUnmappedClassesAndUnknownLabels)
{
  EXPECT_THROW(object_labels({"car", "truck"}, {{"car", "CAR"}}), std::runtime_error);
  EXPECT_THROW(object_labels({"car"}, {{"car", "VEHICLE"}}), std::invalid_argument);
}

TEST(RosUtilsTest, ConvertsBox3DToDetectedObject)
{
  constexpr float pi = 3.14159265358979323846F;
  const Box3D box{1, 0.75F, 1.0F, 2.0F, 3.0F, 4.0F, 5.0F, 6.0F, 0.5F * pi, 1.0F, 2.0F};
  autoware_perception_msgs::msg::DetectedObject object;

  box3d_to_detected_object(
    box, {ObjectClassification::CAR, ObjectClassification::PEDESTRIAN}, true, object);

  ASSERT_EQ(object.classification.size(), 1U);
  EXPECT_EQ(object.classification.front().label, ObjectClassification::PEDESTRIAN);
  EXPECT_FLOAT_EQ(object.existence_probability, 0.75F);
  EXPECT_FLOAT_EQ(object.kinematics.pose_with_covariance.pose.position.x, 1.0F);
  EXPECT_FLOAT_EQ(object.shape.dimensions.x, 4.0F);
  EXPECT_TRUE(object.kinematics.has_twist);
  EXPECT_NEAR(object.kinematics.twist_with_covariance.twist.linear.x, 2.0F, 1e-5F);
  EXPECT_NEAR(object.kinematics.twist_with_covariance.twist.linear.y, -1.0F, 1e-5F);
}

TEST(RosUtilsTest, ConvertsUnknownBoxLabelWithoutTwist)
{
  const Box3D box{99, 0.5F, 0.0F, 0.0F, 0.0F, 1.0F, 1.0F, 1.0F, 0.0F, 1.0F, 1.0F};
  autoware_perception_msgs::msg::DetectedObject object;

  box3d_to_detected_object(box, {ObjectClassification::CAR}, false, object);

  ASSERT_EQ(object.classification.size(), 1U);
  EXPECT_EQ(object.classification.front().label, ObjectClassification::UNKNOWN);
  EXPECT_FALSE(object.kinematics.has_twist);
}

class ClassificationMappingTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  static rclcpp::Node::SharedPtr make_node(const std::vector<rclcpp::Parameter> & overrides)
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides(overrides);
    return std::make_shared<rclcpp::Node>("class_mapping_test_node", options);
  }
};

TEST_F(ClassificationMappingTest, ResolvesMappingKeyedByClassName)
{
  const auto node = make_node(
    {{"segmentation3d.class_mapping.car", "CAR"},
     {"segmentation3d.class_mapping.traffic_cone", "HAZARD"}});

  const auto class_mapping = declare_class_mapping(
    *node, "segmentation3d", {"car", "traffic_cone"}, rcl_interfaces::msg::ParameterDescriptor{});

  ASSERT_EQ(class_mapping.size(), 2U);
  EXPECT_EQ(class_mapping.at("car"), "CAR");
  EXPECT_EQ(class_mapping.at("traffic_cone"), "HAZARD");
}

TEST_F(ClassificationMappingTest, SkipsMappingEntriesNotInClassNames)
{
  const auto node = make_node(
    {{"segmentation3d.class_mapping.car", "CAR"},
     {"segmentation3d.class_mapping.vegetation", "VEGETATION"}});

  const auto class_mapping = declare_class_mapping(
    *node, "segmentation3d", {"car"}, rcl_interfaces::msg::ParameterDescriptor{});

  ASSERT_EQ(class_mapping.size(), 1U);
  EXPECT_EQ(class_mapping.at("car"), "CAR");
  EXPECT_EQ(class_mapping.count("vegetation"), 0U);
}

TEST_F(ClassificationMappingTest, ThrowsWhenClassIsNotMapped)
{
  const auto node = make_node({{"segmentation3d.class_mapping.car", "CAR"}});

  EXPECT_THROW(
    declare_class_mapping(
      *node, "segmentation3d", {"car", "truck"}, rcl_interfaces::msg::ParameterDescriptor{}),
    std::runtime_error);
}

}  // namespace test
TEST(OnlineMapMarkersTest, PublishesOneLineStripPerPolylineAboveTheThreshold)
{
  std_msgs::msg::Header header;
  header.frame_id = "lidar";
  const std::vector<online_map::Polyline> polylines{
    {1, 0.9F, {{1.0F, 2.0F}, {3.0F, 4.0F}}},
    {0, 0.2F, {{0.0F, 0.0F}, {1.0F, 0.0F}}},
    {2, 0.5F, {{5.0F, 6.0F}, {7.0F, 8.0F}}},
  };
  const std::vector<std::string> class_names{"divider", "boundary", "ped_crossing"};
  const auto markers = to_online_map_markers(header, polylines, class_names, 0.3F);

  using visualization_msgs::msg::Marker;
  ASSERT_EQ(markers.markers.size(), 3U);
  EXPECT_EQ(markers.markers[0].action, Marker::DELETEALL);
  const auto & boundary = markers.markers[1];
  EXPECT_EQ(boundary.type, Marker::LINE_STRIP);
  EXPECT_EQ(boundary.header.frame_id, "lidar");
  EXPECT_EQ(boundary.ns, "boundary");
  EXPECT_EQ(boundary.text, "boundary 0.90");
  ASSERT_EQ(boundary.points.size(), 2U);
  EXPECT_DOUBLE_EQ(boundary.points[1].x, 3.0);
  EXPECT_DOUBLE_EQ(boundary.points[1].y, 4.0);
  EXPECT_DOUBLE_EQ(boundary.points[1].z, 0.0);
  EXPECT_EQ(markers.markers[2].ns, "ped_crossing");
  EXPECT_NE(markers.markers[1].id, markers.markers[2].id);
  EXPECT_NE(markers.markers[1].color, markers.markers[2].color);
}

TEST(PointCloudConversionsTest, MapsClassNamesToClassificationIdsInClassOrder)
{
  using autoware::point_types::PointCloudClassification;
  const auto ids = classification_ids(
    {"car", "drivable_flat"},
    {{"drivable_flat", "flat_surface"}, {"car", "CAR"}, {"truck", "TRUCK"}});
  EXPECT_EQ(
    ids, (std::vector<std::uint8_t>{
           static_cast<std::uint8_t>(PointCloudClassification::CAR),
           static_cast<std::uint8_t>(PointCloudClassification::FLAT_SURFACE)}));
}

TEST(PointCloudConversionsTest, RejectsUnmappedClassesAndUnknownClassifications)
{
  EXPECT_THROW(classification_ids({"car", "truck"}, {{"car", "CAR"}}), std::runtime_error);
  EXPECT_THROW(classification_ids({"car"}, {{"car", "UNKNOWN"}}), std::invalid_argument);
}

TEST(PointCloudConversionsTest, DetectsTheLayoutOfItsOwnFields)
{
  for (const auto format :
       {lidar::CloudFormat::XYZIRCAEDT, lidar::CloudFormat::XYZIRADRT, lidar::CloudFormat::XYZIRC,
        lidar::CloudFormat::XYZI}) {
    EXPECT_EQ(detect_cloud_format(cloud_fields(format)), format);
  }
  EXPECT_EQ(detect_cloud_format({}), lidar::CloudFormat::UNKNOWN);
}

}  // namespace autoware::sparsedrive
