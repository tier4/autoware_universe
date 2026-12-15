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

#include "autoware/sparsedrive/architecture.hpp"

#include <gtest/gtest.h>

#include <stdexcept>
#include <string>
#include <vector>

namespace autoware::sparsedrive
{
namespace test
{

using Names = std::vector<std::string>;

Names concat(std::initializer_list<Names> parts)
{
  Names names;
  for (const auto & part : parts) {
    names.insert(names.end(), part.begin(), part.end());
  }
  return names;
}

// The tensors the exported graphs declare, inputs then outputs
const Names stage_inputs{"point_feat_1",      "point_feat_2",       "point_feat_3",
                         "point_feat_4",      "pooling_cluster_1",  "pooling_cluster_2",
                         "pooling_cluster_3", "point_grid_coord_1", "point_grid_coord_2",
                         "point_grid_coord_3"};
const Names lidar_graph{
  "voxels",       "num_points_per_voxel", "grid_coord",   "patch_order",  "serialized_inverse",
  "point_feat_0", "point_feat_1",         "point_feat_2", "point_feat_3", "point_feat_4"};
const Names detection3d_memory{
  "temp_instance_feature",
  "temp_anchor",
  "temp_confidence",
  "temp_valid",
  "time_interval",
  "prev2current",
  "classification",
  "prediction",
  "quality",
  "temp_instance_feature_out",
  "temp_anchor_out",
  "temp_confidence_out",
  "temp_query_index_out"};
const Names map_graph_stage1 = concat(
  {stage_inputs,
   {"map_temp_instance_feature", "map_temp_anchor", "map_temp_confidence", "temp_valid",
    "time_interval", "prev2current", "map_classification", "map_prediction",
    "map_temp_instance_feature_out", "map_temp_anchor_out", "map_temp_confidence_out"}});
const Names map_graph_stage2 =
  concat({map_graph_stage1, {"map_instance_feature", "map_anchor_embed", "map_score"}});
const Names motion_graph_alpha1{"instance_feature",   "prediction",        "classification",
                                "queue_feature",      "queue_anchor",      "queue_map",
                                "queue_count",        "queue_age",         "carried_index",
                                "temp_valid",         "prev2current",      "agent_mode_logits",
                                "agent_trajectories", "queue_feature_out", "queue_anchor_out",
                                "queue_map_out",      "queue_count_out",   "queue_age_out"};
const Names motion_graph_stage2 =
  concat({motion_graph_alpha1, {"map_instance_feature", "map_anchor_embed", "map_score"}});
const Names seg_graph{
  "point_feat_0", "pooling_cluster_0", "serialized_pooling_1_patch_order", "pred_labels",
  "pred_probs"};

Selection lidar_selection(const bool detection3d, const bool online_map, const bool motion)
{
  Selection selection;
  selection.use_lidar = true;
  selection.use_detection3d = detection3d;
  selection.use_online_map = online_map;
  selection.use_motion = motion;
  selection.use_segmentation3d = true;
  return selection;
}

std::string architecture_error(const Selection & selection, const GraphDeclarations & graphs)
{
  try {
    validate_architecture(selection, graphs);
  } catch (const std::runtime_error & error) {
    return error.what();
  }
  return "";
}

TEST(ArchitectureTest, ProducersFollowTheTensorNames)
{
  EXPECT_EQ(tensor_producer("point_feat_3"), Component::LIDAR_ENCODER);
  EXPECT_EQ(tensor_producer("serialized_pooling_2_grid_coord"), Component::LIDAR_ENCODER);
  EXPECT_EQ(tensor_producer("camera_feature_0"), Component::CAMERA_ENCODER);
  EXPECT_EQ(tensor_producer("prev2current"), Component::DETECTION3D_HEAD);
  EXPECT_EQ(tensor_producer("instance_feature"), Component::DETECTION3D_HEAD);
  EXPECT_EQ(tensor_producer("map_score"), Component::ONLINE_MAP_HEAD);
  EXPECT_EQ(tensor_producer("queue_count_out"), Component::MOTION_HEAD);
  EXPECT_EQ(tensor_producer("pred_probs"), Component::SEGMENTATION3D_HEAD);
  EXPECT_FALSE(tensor_producer("unknown_tensor").has_value());
}

// alpha.1: no map graph, a motion head reading no map
TEST(ArchitectureTest, AcceptsAModelWithoutAMapHead)
{
  const GraphDeclarations graphs{
    {Component::LIDAR_ENCODER, lidar_graph},
    {Component::DETECTION3D_HEAD, concat({stage_inputs, detection3d_memory, {"instance_feature"}})},
    {Component::MOTION_HEAD, motion_graph_alpha1},
    {Component::SEGMENTATION3D_HEAD, seg_graph}};
  EXPECT_NO_THROW(validate_architecture(lidar_selection(true, false, true), graphs));
}

// Stage 1: a map head, no motion head, a detection head without instance_feature
TEST(ArchitectureTest, AcceptsAMapHeadWithoutAMotionHead)
{
  const GraphDeclarations graphs{
    {Component::LIDAR_ENCODER, lidar_graph},
    {Component::DETECTION3D_HEAD, concat({stage_inputs, detection3d_memory})},
    {Component::ONLINE_MAP_HEAD, map_graph_stage1},
    {Component::SEGMENTATION3D_HEAD, seg_graph}};
  EXPECT_NO_THROW(validate_architecture(lidar_selection(true, true, false), graphs));
}

TEST(ArchitectureTest, AcceptsAMotionHeadReadingTheMap)
{
  const GraphDeclarations graphs{
    {Component::LIDAR_ENCODER, lidar_graph},
    {Component::DETECTION3D_HEAD, concat({stage_inputs, detection3d_memory, {"instance_feature"}})},
    {Component::ONLINE_MAP_HEAD, map_graph_stage2},
    {Component::MOTION_HEAD, motion_graph_stage2},
    {Component::SEGMENTATION3D_HEAD, seg_graph}};
  EXPECT_NO_THROW(validate_architecture(lidar_selection(true, true, true), graphs));
}

TEST(ArchitectureTest, RejectsAMotionHeadReadingADisabledMap)
{
  const GraphDeclarations graphs{
    {Component::LIDAR_ENCODER, lidar_graph},
    {Component::DETECTION3D_HEAD, concat({stage_inputs, detection3d_memory, {"instance_feature"}})},
    {Component::MOTION_HEAD, motion_graph_stage2},
    {Component::SEGMENTATION3D_HEAD, seg_graph}};
  EXPECT_EQ(
    architecture_error(lidar_selection(true, false, true), graphs),
    "The enabled components do not make up the model architecture: motion head reads "
    "map_instance_feature, map_anchor_embed, map_score from the online map head, but "
    "online_map.use is false.");
}

TEST(ArchitectureTest, RejectsAMotionHeadReadingAMapContextTheMapGraphLacks)
{
  const GraphDeclarations graphs{
    {Component::LIDAR_ENCODER, lidar_graph},
    {Component::DETECTION3D_HEAD, concat({stage_inputs, detection3d_memory, {"instance_feature"}})},
    {Component::ONLINE_MAP_HEAD, map_graph_stage1},
    {Component::MOTION_HEAD, motion_graph_stage2}};
  const auto error = architecture_error(lidar_selection(true, true, true), graphs);
  EXPECT_NE(
    error.find(
      "motion head reads map_instance_feature, map_anchor_embed, map_score from the online map "
      "head, but the online map head graph does not output them."),
    std::string::npos)
    << error;
}

TEST(ArchitectureTest, RejectsAMotionHeadReadingADetectionGraphWithoutQueries)
{
  const GraphDeclarations graphs{
    {Component::LIDAR_ENCODER, lidar_graph},
    {Component::DETECTION3D_HEAD, concat({stage_inputs, detection3d_memory})},
    {Component::MOTION_HEAD, motion_graph_alpha1}};
  const auto error = architecture_error(lidar_selection(true, false, true), graphs);
  EXPECT_NE(
    error.find(
      "motion head reads instance_feature from the detection3d head, but the detection3d head "
      "graph does not output them."),
    std::string::npos)
    << error;
}

TEST(ArchitectureTest, RejectsAMapHeadWithoutTheDetectionHead)
{
  const GraphDeclarations graphs{
    {Component::LIDAR_ENCODER, lidar_graph}, {Component::ONLINE_MAP_HEAD, map_graph_stage1}};
  const auto error = architecture_error(lidar_selection(false, true, false), graphs);
  EXPECT_NE(
    error.find(
      "online map head reads temp_valid, time_interval, prev2current from the detection3d head, "
      "but detection3d.use is false."),
    std::string::npos)
    << error;
}

TEST(ArchitectureTest, RejectsHeadsReadingADisabledEncoder)
{
  Selection selection = lidar_selection(true, false, false);
  selection.use_lidar = false;
  selection.use_camera = true;
  const GraphDeclarations graphs{
    {Component::DETECTION3D_HEAD, concat({stage_inputs, detection3d_memory})}};
  const auto error = architecture_error(selection, graphs);
  EXPECT_NE(error.find("detection3d head reads point_feat_1, point_feat_2"), std::string::npos)
    << error;
  EXPECT_NE(error.find("from the lidar encoder, but lidar.use is false."), std::string::npos)
    << error;
  EXPECT_NE(
    error.find(
      "camera.use is true but the detection3d head graph reads no tensor of the camera "
      "encoder."),
    std::string::npos)
    << error;
}

TEST(ArchitectureTest, RejectsATensorNoComponentProduces)
{
  const GraphDeclarations graphs{
    {Component::LIDAR_ENCODER, lidar_graph},
    {Component::DETECTION3D_HEAD, concat({stage_inputs, detection3d_memory, {"ego_status"}})}};
  EXPECT_NE(
    architecture_error(lidar_selection(true, false, false), graphs)
      .find("detection3d head reads ego_status, which no component of the node produces."),
    std::string::npos);
}

TEST(SelectionTest, AcceptsTheSupportedSelections)
{
  EXPECT_NO_THROW(validate_selection(lidar_selection(true, true, true)));
  EXPECT_NO_THROW(validate_selection(lidar_selection(true, false, false)));
  EXPECT_NO_THROW(validate_selection(lidar_selection(false, false, false)));
}

TEST(SelectionTest, RejectsBothModalitiesOffAndNoHead)
{
  EXPECT_THROW(validate_selection(Selection{}), std::runtime_error);
  Selection selection;
  selection.use_lidar = true;
  EXPECT_THROW(validate_selection(selection), std::runtime_error);
}

TEST(SelectionTest, NamesTheComponentAHeadBuildsOn)
{
  const auto selection_error = [](const Selection & selection) {
    try {
      validate_selection(selection);
    } catch (const std::runtime_error & error) {
      return std::string(error.what());
    }
    return std::string();
  };
  Selection segmentation;
  segmentation.use_camera = true;
  segmentation.use_segmentation3d = true;
  EXPECT_EQ(
    selection_error(segmentation),
    "segmentation3d head needs the lidar encoder, it labels the lidar points, but lidar.use is "
    "false.");
  EXPECT_EQ(
    selection_error(lidar_selection(false, false, true)),
    "motion head needs the detection3d head, it reads the queries and the temporal state of the "
    "detection head, but detection3d.use is false.");
  EXPECT_EQ(
    selection_error(lidar_selection(false, true, false)),
    "online map head needs the detection3d head, it shares the temporal state of the detection "
    "head, but detection3d.use is false.");
}

}  // namespace test
}  // namespace autoware::sparsedrive
