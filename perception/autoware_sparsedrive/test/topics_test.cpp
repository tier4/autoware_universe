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

#include "autoware/sparsedrive/ros/topics.hpp"

#include <rclcpp/rclcpp.hpp>

#include <gtest/gtest.h>

#include <memory>
#include <string>

namespace autoware::sparsedrive
{
namespace test
{

class TopicsTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  NodeTopics create(const TopicSelection & selection)
  {
    node_ = std::make_shared<rclcpp::Node>("sparsedrive_topics_test");
    const TopicCallbacks callbacks{[](const auto &) {}};
    return create_topics(*node_, selection, callbacks, nullptr);
  }

  std::shared_ptr<rclcpp::Node> node_;
};

TEST_F(TopicsTest, LidarModelWithEveryHeadHasEveryOutput)
{
  const auto topics = create({true, true, true, true, true});
  EXPECT_NE(topics.pointcloud_sub, nullptr);
  EXPECT_NE(topics.detected_objects_pub, nullptr);
  EXPECT_NE(topics.tracked_objects_pub, nullptr);
  EXPECT_NE(topics.predicted_objects_pub, nullptr);
  EXPECT_NE(topics.segmented_pointcloud_pub, nullptr);
  EXPECT_NE(topics.visualization_pointcloud_pub, nullptr);
  EXPECT_NE(topics.filtered_pointcloud_pub, nullptr);
  EXPECT_EQ(topics.online_map_pub, nullptr);
  EXPECT_EQ(
    std::string(topics.detected_objects_pub->get_topic_name()),
    "/sparsedrive_topics_test/output/objects");
  EXPECT_EQ(
    std::string(topics.tracked_objects_pub->get_topic_name()),
    "/sparsedrive_topics_test/output/tracked_objects");
  EXPECT_EQ(
    std::string(topics.predicted_objects_pub->get_topic_name()),
    "/sparsedrive_topics_test/output/predicted_objects");
}

TEST_F(TopicsTest, DisabledHeadsHaveNoOutputs)
{
  const auto topics = create({true, true, false, false, false});
  EXPECT_NE(topics.detected_objects_pub, nullptr);
  EXPECT_NE(topics.tracked_objects_pub, nullptr);
  EXPECT_EQ(topics.predicted_objects_pub, nullptr);
  EXPECT_EQ(topics.segmented_pointcloud_pub, nullptr);
  EXPECT_EQ(topics.visualization_pointcloud_pub, nullptr);
  EXPECT_EQ(topics.filtered_pointcloud_pub, nullptr);
}

TEST_F(TopicsTest, OnlineMapHeadPublishesTheMapMarkers)
{
  const auto topics = create({true, true, true, false, false, true});
  ASSERT_NE(topics.online_map_pub, nullptr);
  EXPECT_EQ(
    std::string(topics.online_map_pub->get_topic_name()),
    "/sparsedrive_topics_test/output/online_map");
}

TEST_F(TopicsTest, SegmentationWithoutFilterHasNoFilteredCloud)
{
  const auto topics = create({true, false, false, true, false});
  EXPECT_EQ(topics.detected_objects_pub, nullptr);
  EXPECT_EQ(topics.tracked_objects_pub, nullptr);
  EXPECT_NE(topics.segmented_pointcloud_pub, nullptr);
  EXPECT_EQ(topics.filtered_pointcloud_pub, nullptr);
}

}  // namespace test
}  // namespace autoware::sparsedrive
