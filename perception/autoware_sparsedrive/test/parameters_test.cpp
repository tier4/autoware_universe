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

#include "autoware/sparsedrive/ros/parameters.hpp"

#include <rclcpp/rclcpp.hpp>

#include <gtest/gtest.h>

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <map>
#include <memory>
#include <ostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace autoware::sparsedrive
{
namespace test
{

using ParameterMap = std::map<std::string, rclcpp::ParameterValue>;
/// Parameter name to YAML value of one ML package parameter file.
using MlPackageFile = std::map<std::string, std::string>;

const std::vector<std::string> detection_classes{"car", "pedestrian"};

/// Writes dotted parameter names as nested YAML mappings under the indent.
void write_yaml(std::ostream & out, const MlPackageFile & values, const std::string & indent)
{
  std::map<std::string, MlPackageFile> children;
  for (const auto & [name, value] : values) {
    const auto dot = name.find('.');
    if (dot == std::string::npos) {
      out << indent << name << ": " << value << "\n";
    } else {
      children[name.substr(0, dot)][name.substr(dot + 1)] = value;
    }
  }
  for (const auto & [key, child] : children) {
    out << indent << key << ":\n";
    write_yaml(out, child, indent + "  ");
  }
}

/// A lidar model with every head and an ML package of empty graph files.
class NodeParametersTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override
  {
    model_path_ = std::filesystem::temp_directory_path() /
                  ("sparsedrive_parameters_test_" + std::to_string(::getpid()));
    std::filesystem::create_directories(model_path_);
    for (const auto * name :
         {"lidar_encoder.onnx", "det3d_head.onnx", "online_map_head.onnx", "motion_head.onnx",
          "seg3d_head.onnx"}) {
      std::ofstream(model_path_ / name).put('\0');
    }
    parameters_ = valid_parameters();
    ml_package_ = valid_ml_package();
  }

  void TearDown() override { std::filesystem::remove_all(model_path_); }

  ParameterMap valid_parameters() const
  {
    using rclcpp::ParameterValue;
    using Doubles = std::vector<double>;
    using Ints = std::vector<std::int64_t>;
    using Strings = std::vector<std::string>;
    ParameterMap parameters{
      {"model_path", ParameterValue(model_path_.string())},
      {"plugin_paths", ParameterValue(Strings{"libplugin.so"})},
      {"world_frame_id", ParameterValue("map")},
      {"lidar.use", ParameterValue(true)},
      {"camera.use", ParameterValue(false)},
      {"detection3d.use", ParameterValue(true)},
      {"online_map.use", ParameterValue(true)},
      {"online_map.score_threshold", ParameterValue(0.3)},
      {"motion.use", ParameterValue(true)},
      {"segmentation3d.use", ParameterValue(true)},
      {"lidar.cloud_capacity", ParameterValue(std::int64_t{8})},
      {"lidar.encoder.voxels_num", ParameterValue(Ints{1, 4, 8})},
      {"lidar.encoder.pooled_voxels_num_max", ParameterValue(Ints{8, 8})},
      {"detection3d.post_process_params.use_velocity", ParameterValue(true)},
      {"detection3d.detection_score_thresholds.distance_bin_upper_limits",
       ParameterValue(Doubles{50.0})},
      {"detection3d.class_mapping.car", ParameterValue("CAR")},
      {"detection3d.class_mapping.pedestrian", ParameterValue("PEDESTRIAN")},
      {"segmentation3d.class_mapping.car", ParameterValue("CAR")},
      {"segmentation3d.class_mapping.noise", ParameterValue("NOISE")},
      {"segmentation3d.filter.classes", ParameterValue(Strings{"noise"})},
      {"segmentation3d.filter.output_format", ParameterValue("")},
      {"segmentation3d.filter.apply_to_segmentation", ParameterValue(true)},
      {"segmentation3d.source_reconstruction", ParameterValue("partial")},
    };
    for (const auto * prefix :
         {"lidar.encoder", "detection3d", "online_map", "motion", "segmentation3d"}) {
      const std::map<std::string, std::string> files{
        {"lidar.encoder", "lidar_encoder"},
        {"detection3d", "det3d_head"},
        {"online_map", "online_map_head"},
        {"motion", "motion_head"},
        {"segmentation3d", "seg3d_head"}};
      const auto & file = files.at(prefix);
      parameters[std::string(prefix) + ".onnx_path"] = ParameterValue(file + ".onnx");
      parameters[std::string(prefix) + ".engine_path"] = ParameterValue(file + ".engine");
      parameters[std::string(prefix) + ".workspace_size"] = ParameterValue(std::int64_t{1} << 30);
      parameters[std::string(prefix) + ".trt_precision"] = ParameterValue("fp16");
    }
    for (const auto & name : detection_classes) {
      parameters["detection3d.detection_score_thresholds.min_confidence_scores." + name] =
        ParameterValue(Doubles{0.1});
    }
    return parameters;
  }

  /// Role name to the parameters of its file.
  static std::map<std::string, MlPackageFile> valid_ml_package()
  {
    return {
      {"lidar_encoder",
       {{"lidar.encoder.point_cloud_range", "[0.0, 0.0, 0.0, 16.0, 16.0, 4.0]"},
        {"lidar.encoder.voxel_size", "[1.0, 1.0, 1.0]"},
        {"lidar.encoder.max_points_per_voxel", "2"},
        {"lidar.encoder.point_features", "[\"x\", \"y\", \"z\", \"intensity\"]"},
        {"lidar.encoder.serialization_orders", "[\"z\", \"z-trans\"]"},
        {"lidar.encoder.pooling_strides", "[2, 2]"},
        {"lidar.encoder.enc_channels", "[8, 16, 32]"},
        {"lidar.encoder.patch_sizes", "[4, 4, 4]"}}},
      {"det3d_head",
       {{"detection3d.class_names", "[\"car\", \"pedestrian\"]"},
        {"detection3d.num_anchor", "8"},
        {"detection3d.num_temp_instances", "4"},
        {"detection3d.embed_dims", "16"},
        {"detection3d.default_time_interval", "0.1"},
        {"detection3d.min_time_interval", "0.05"},
        {"detection3d.max_time_interval", "2.0"},
        {"detection3d.track_birth_score", "0.2"}}},
      {"online_map_head",
       {{"online_map.class_names", "[\"divider\", \"boundary\", \"ped_crossing\"]"},
        {"online_map.num_anchor", "10"},
        {"online_map.num_output", "10"},
        {"online_map.num_temp_instances", "4"},
        {"online_map.num_points", "20"},
        {"online_map.embed_dims", "16"},
        {"online_map.default_time_interval", "0.1"},
        {"online_map.min_time_interval", "0.05"},
        {"online_map.max_time_interval", "2.0"}}},
      {"motion_head",
       {{"motion.step_seconds", "0.5"},
        {"motion.agent_modes", "6"},
        {"motion.agent_steps", "12"},
        {"motion.queue_length", "3"},
        {"motion.queue_stride", "5"}}},
      {"seg3d_head",
       {{"segmentation3d.class_names", "[\"car\", \"noise\"]"},
        {"segmentation3d.palette", "[0, 0, 0, 255, 255, 255]"},
        {"segmentation3d.dec_depths", "[0, 0]"}}},
    };
  }

  /// The parameter file of a role in the ML package directory.
  std::filesystem::path ml_package_file(const std::string & role) const
  {
    return model_path_ / ("ml_package_" + role + ".param.yaml");
  }

  /// Write the parameter file of every role in ml_package_, a role without an entry has no file.
  void write_ml_package() const
  {
    for (const auto * role :
         {"lidar_encoder", "det3d_head", "online_map_head", "motion_head", "seg3d_head"}) {
      std::filesystem::remove(ml_package_file(role));
    }
    for (const auto & [role, values] : ml_package_) {
      std::ofstream out(ml_package_file(role));
      out << "/**:\n  ros__parameters:\n";
      write_yaml(out, values, "    ");
    }
  }

  /// A fresh node with the overrides and the ML package written to model_path.
  std::unique_ptr<rclcpp::Node> make_node() const
  {
    write_ml_package();
    rclcpp::NodeOptions options;
    std::vector<rclcpp::Parameter> overrides;
    for (const auto & [name, value] : parameters_) {
      overrides.emplace_back(name, value);
    }
    options.parameter_overrides(overrides);
    return std::make_unique<rclcpp::Node>("sparsedrive_parameters_test", options);
  }

  /// Declare the node parameters of a fresh node with the overrides.
  NodeParameters declare() const
  {
    const auto node = make_node();
    return declare_node_parameters(*node);
  }

  /// Erase every node config parameter under the prefix but its use flag.
  void erase_component(const std::string & prefix)
  {
    for (auto it = parameters_.begin(); it != parameters_.end();) {
      const bool in_component = it->first.rfind(prefix + ".", 0) == 0;
      it = in_component && it->first != prefix + ".use" ? parameters_.erase(it) : std::next(it);
    }
  }

  /// The message of the error the declaration throws.
  std::string declaration_error() const
  {
    try {
      declare();
    } catch (const std::runtime_error & error) {
      return error.what();
    }
    return "";
  }

  std::filesystem::path model_path_;
  ParameterMap parameters_;
  std::map<std::string, MlPackageFile> ml_package_;
};

TEST_F(NodeParametersTest, BuildsALidarModelWithEveryHead)
{
  const auto parameters = declare();
  const auto selection = parameters.model.selection();
  EXPECT_TRUE(selection.use_lidar);
  EXPECT_FALSE(selection.use_camera);
  EXPECT_TRUE(selection.use_detection3d);
  EXPECT_TRUE(selection.use_motion);
  EXPECT_TRUE(selection.use_segmentation3d);
  ASSERT_TRUE(parameters.world_frame_id.has_value());
  EXPECT_EQ(*parameters.world_frame_id, "map");
  EXPECT_TRUE(parameters.use_segmentation3d_filter);
  ASSERT_TRUE(parameters.motion_step_seconds.has_value());
  EXPECT_DOUBLE_EQ(*parameters.motion_step_seconds, 0.5);
  EXPECT_EQ(parameters.model.detection3d->head.num_anchor_, 8U);
  // Graph paths resolve against model_path
  EXPECT_EQ(parameters.model.lidar->trt.onnx_path, (model_path_ / "lidar_encoder.onnx").string());
  EXPECT_EQ(
    parameters.model.detection3d->trt.engine_path, (model_path_ / "det3d_head.engine").string());
}

TEST_F(NodeParametersTest, DeclaresTheMlPackageValuesReadOnly)
{
  const auto node = make_node();
  declare_node_parameters(*node);
  for (const auto * name :
       {"lidar.encoder.voxel_size", "detection3d.num_anchor", "motion.agent_modes",
        "segmentation3d.dec_depths"}) {
    ASSERT_TRUE(node->has_parameter(name)) << name;
    EXPECT_TRUE(node->describe_parameter(name).read_only) << name;
  }
  EXPECT_EQ(node->get_parameter("motion.agent_modes").as_int(), 6);
  EXPECT_FALSE(node->set_parameter(rclcpp::Parameter("motion.agent_modes", 3)).successful);
}

TEST_F(NodeParametersTest, SwitchesTheHeadsOff)
{
  parameters_["motion.use"] = rclcpp::ParameterValue(false);
  parameters_["segmentation3d.use"] = rclcpp::ParameterValue(false);
  const auto parameters = declare();
  EXPECT_TRUE(parameters.model.detection3d.has_value());
  EXPECT_FALSE(parameters.model.motion.has_value());
  EXPECT_FALSE(parameters.model.segmentation3d.has_value());
  EXPECT_FALSE(parameters.motion_step_seconds.has_value());
}

TEST_F(NodeParametersTest, ReadsThePrecisionOfEveryGraph)
{
  parameters_["detection3d.trt_precision"] = rclcpp::ParameterValue("strongly-typed");
  parameters_["motion.trt_precision"] = rclcpp::ParameterValue("strongly-typed");
  parameters_["segmentation3d.trt_precision"] = rclcpp::ParameterValue("fp32");
  const auto parameters = declare();
  EXPECT_EQ(parameters.model.lidar->trt.precision, "fp16");
  EXPECT_EQ(parameters.model.detection3d->trt.precision, "strongly-typed");
  EXPECT_EQ(parameters.model.online_map->trt.precision, "fp16");
  EXPECT_EQ(parameters.model.motion->trt.precision, "strongly-typed");
  EXPECT_EQ(parameters.model.segmentation3d->trt.precision, "fp32");
}

TEST_F(NodeParametersTest, ReadsTheTrackBirthScoreFromTheMlPackage)
{
  ml_package_["det3d_head"]["detection3d.track_birth_score"] = "0.35";
  const auto parameters = declare();
  EXPECT_FLOAT_EQ(parameters.model.detection3d->head.track_birth_score_, 0.35F);
}

TEST_F(NodeParametersTest, DisabledComponentsDeclareNothing)
{
  parameters_["detection3d.use"] = rclcpp::ParameterValue(false);
  parameters_["online_map.use"] = rclcpp::ParameterValue(false);
  parameters_["motion.use"] = rclcpp::ParameterValue(false);
  const auto node = make_node();
  const auto parameters = declare_node_parameters(*node);
  EXPECT_FALSE(parameters.world_frame_id.has_value());
  EXPECT_FALSE(parameters.detection3d.has_value());
  EXPECT_FALSE(parameters.model.detection3d.has_value());
  EXPECT_FALSE(parameters.model.motion.has_value());
  EXPECT_TRUE(parameters.model.segmentation3d.has_value());
  EXPECT_FALSE(node->has_parameter("world_frame_id"));
  EXPECT_FALSE(node->has_parameter("detection3d.num_anchor"));
  EXPECT_FALSE(node->has_parameter("detection3d.track_birth_score"));
  EXPECT_FALSE(node->has_parameter("motion.agent_modes"));
  EXPECT_FALSE(node->has_parameter("online_map.num_anchor"));
  EXPECT_FALSE(node->has_parameter("online_map.score_threshold"));
  EXPECT_FALSE(parameters.model.online_map.has_value());
  EXPECT_TRUE(node->has_parameter("segmentation3d.dec_depths"));
}

// A disabled role never opens its parameter file, so the file, its graph and its node config
// section may be missing
TEST_F(NodeParametersTest, AcceptsAnMlPackageWithoutTheFilesOfADisabledRole)
{
  parameters_["detection3d.use"] = rclcpp::ParameterValue(false);
  parameters_["online_map.use"] = rclcpp::ParameterValue(false);
  parameters_["motion.use"] = rclcpp::ParameterValue(false);
  erase_component("detection3d");
  erase_component("online_map");
  erase_component("motion");
  parameters_.erase("world_frame_id");
  ml_package_.erase("det3d_head");
  ml_package_.erase("online_map_head");
  ml_package_.erase("motion_head");
  std::filesystem::remove(model_path_ / "det3d_head.onnx");
  std::filesystem::remove(model_path_ / "online_map_head.onnx");
  std::filesystem::remove(model_path_ / "motion_head.onnx");
  const auto parameters = declare();
  EXPECT_TRUE(parameters.model.lidar.has_value());
  EXPECT_TRUE(parameters.model.segmentation3d.has_value());
}

TEST_F(NodeParametersTest, RejectsAnEnabledRoleWithoutItsFile)
{
  ml_package_.erase("motion_head");
  const auto error = declaration_error();
  EXPECT_NE(error.find("is missing"), std::string::npos) << error;
  EXPECT_NE(error.find(ml_package_file("motion_head").string()), std::string::npos) << error;
  EXPECT_NE(error.find("the motion_head ML package parameter file"), std::string::npos) << error;
}

TEST_F(NodeParametersTest, RejectsAMalformedFile)
{
  const auto node = make_node();
  std::ofstream(ml_package_file("seg3d_head"))
    << "/**:\n  ros__parameters:\n    segmentation3d: [\n";
  try {
    declare_node_parameters(*node);
    FAIL() << "A malformed file must be rejected.";
  } catch (const std::runtime_error & error) {
    const std::string message = error.what();
    EXPECT_NE(message.find("is malformed"), std::string::npos) << message;
    EXPECT_NE(message.find(ml_package_file("seg3d_head").string()), std::string::npos) << message;
  }
}

TEST_F(NodeParametersTest, RejectsAParameterOutsideTheSectionOfTheRole)
{
  ml_package_["lidar_encoder"]["detection3d.num_anchor"] = "8";
  const auto error = declaration_error();
  EXPECT_NE(error.find("lies outside the lidar.encoder section"), std::string::npos) << error;
}

TEST_F(NodeParametersTest, RejectsAParameterTheNodeConfigAlsoSets)
{
  parameters_["motion.agent_modes"] = rclcpp::ParameterValue(std::int64_t{6});
  const auto error = declaration_error();
  EXPECT_NE(error.find("motion.agent_modes is set by both"), std::string::npos) << error;
}

TEST_F(NodeParametersTest, RejectsAFileOfAnotherNode)
{
  const auto node = make_node();
  std::ofstream(ml_package_file("motion_head"))
    << "other_node:\n  ros__parameters:\n    motion:\n      agent_modes: 6\n";
  try {
    declare_node_parameters(*node);
    FAIL() << "A file of another node must be rejected.";
  } catch (const std::runtime_error & error) {
    EXPECT_NE(std::string(error.what()).find("of the node /other_node"), std::string::npos)
      << error.what();
  }
}

TEST_F(NodeParametersTest, RejectsAValueOfTheWrongType)
{
  ml_package_["det3d_head"]["detection3d.num_anchor"] = "8.5";
  const auto error = declaration_error();
  EXPECT_NE(error.find("detection3d.num_anchor in"), std::string::npos) << error;
  EXPECT_NE(error.find("has the wrong type"), std::string::npos) << error;
}

TEST_F(NodeParametersTest, RejectsBothModalitiesOff)
{
  parameters_["lidar.use"] = rclcpp::ParameterValue(false);
  EXPECT_NE(declaration_error().find("lidar.use or camera.use"), std::string::npos);
}

TEST_F(NodeParametersTest, RejectsACameraModel)
{
  parameters_["camera.use"] = rclcpp::ParameterValue(true);
  EXPECT_NE(declaration_error().find("camera.use is not supported"), std::string::npos);
}

TEST_F(NodeParametersTest, RejectsNoHead)
{
  parameters_["detection3d.use"] = rclcpp::ParameterValue(false);
  parameters_["online_map.use"] = rclcpp::ParameterValue(false);
  parameters_["motion.use"] = rclcpp::ParameterValue(false);
  parameters_["segmentation3d.use"] = rclcpp::ParameterValue(false);
  EXPECT_NE(declaration_error().find("must be true"), std::string::npos);
}

TEST_F(NodeParametersTest, RejectsSegmentationWithoutLidar)
{
  parameters_["lidar.use"] = rclcpp::ParameterValue(false);
  parameters_["camera.use"] = rclcpp::ParameterValue(true);
  EXPECT_NE(
    declaration_error().find(
      "segmentation3d head needs the lidar encoder, it labels the lidar points, but lidar.use is "
      "false."),
    std::string::npos);
}

TEST_F(NodeParametersTest, RejectsMotionWithoutDetection)
{
  parameters_["detection3d.use"] = rclcpp::ParameterValue(false);
  parameters_["online_map.use"] = rclcpp::ParameterValue(false);
  EXPECT_NE(declaration_error().find("motion head needs the detection3d head"), std::string::npos);
}

TEST_F(NodeParametersTest, RejectsTheOnlineMapWithoutDetection)
{
  parameters_["detection3d.use"] = rclcpp::ParameterValue(false);
  parameters_["motion.use"] = rclcpp::ParameterValue(false);
  EXPECT_NE(
    declaration_error().find(
      "online map head needs the detection3d head, it shares the temporal state of the detection "
      "head, but detection3d.use is false."),
    std::string::npos);
}

TEST_F(NodeParametersTest, ReadsTheOnlineMapHead)
{
  parameters_["online_map.score_threshold"] = rclcpp::ParameterValue(0.45);
  const auto parameters = declare();
  ASSERT_TRUE(parameters.model.online_map.has_value());
  const auto & head = parameters.model.online_map->head;
  EXPECT_EQ(head.class_names_.size(), 3U);
  EXPECT_EQ(head.num_points_, 20U);
  EXPECT_EQ(head.anchor_dim(), 40U);
  EXPECT_EQ(head.num_temp_instances_, 4U);
  ASSERT_TRUE(parameters.online_map.has_value());
  EXPECT_FLOAT_EQ(parameters.online_map->score_threshold, 0.45F);
  EXPECT_EQ(parameters.online_map->class_names[2], "ped_crossing");
  EXPECT_EQ(
    parameters.model.online_map->trt.onnx_path, (model_path_ / "online_map_head.onnx").string());
}

TEST_F(NodeParametersTest, RejectsAScoreThresholdOutsideZeroToOne)
{
  parameters_["online_map.score_threshold"] = rclcpp::ParameterValue(1.5);
  EXPECT_NE(
    declaration_error().find("online_map.score_threshold must be between 0 and 1."),
    std::string::npos);
}

TEST_F(NodeParametersTest, RejectsParametersMissingFromTheMlPackage)
{
  const auto rejects_without = [this](const std::string & role, const std::string & name) {
    const auto saved = ml_package_;
    ml_package_.at(role).erase(name);
    const auto error = declaration_error();
    EXPECT_NE(
      error.find(name + " is not set in " + ml_package_file(role).string()), std::string::npos)
      << error;
    ml_package_ = saved;
  };
  rejects_without("lidar_encoder", "lidar.encoder.point_cloud_range");
  rejects_without("det3d_head", "detection3d.num_anchor");
  rejects_without("motion_head", "motion.queue_length");
  rejects_without("seg3d_head", "segmentation3d.dec_depths");

  // An enabled role without its graph and engine files
  std::filesystem::remove(model_path_ / "motion_head.onnx");
  EXPECT_NE(declaration_error().find("does not contain the motion graph"), std::string::npos);
}

}  // namespace test
}  // namespace autoware::sparsedrive
