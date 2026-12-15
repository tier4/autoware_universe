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

#include "autoware/sparsedrive/ros/point_cloud_conversions.hpp"

#include "autoware/sparsedrive/segmentation3d/output_cloud.hpp"

#include <autoware/point_types/memory.hpp>
#include <autoware/point_types/types.hpp>
#include <point_cloud_msg_wrapper/point_cloud_msg_wrapper.hpp>

#include <algorithm>
#include <array>
#include <cctype>
#include <cstddef>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <vector>

namespace autoware::sparsedrive
{
namespace
{

using sensor_msgs::msg::PointField;

// autoware::point_types::to_pointcloud_classification of a newer autoware_core: the
// classification whose to_string() matches the name, case ignored.
point_types::PointCloudClassification to_pointcloud_classification(const std::string & name)
{
  std::string uppercase(name);
  std::transform(uppercase.begin(), uppercase.end(), uppercase.begin(), [](unsigned char c) {
    return static_cast<char>(std::toupper(c));
  });
  using point_types::PointCloudClassification;
  constexpr std::array<PointCloudClassification, 13> classifications{
    PointCloudClassification::CAR,          PointCloudClassification::TRUCK,
    PointCloudClassification::BUS,          PointCloudClassification::MOTORCYCLE,
    PointCloudClassification::BICYCLE,      PointCloudClassification::PEDESTRIAN,
    PointCloudClassification::ANIMAL,       PointCloudClassification::HAZARD,
    PointCloudClassification::FLAT_SURFACE, PointCloudClassification::STRUCTURE,
    PointCloudClassification::VEGETATION,   PointCloudClassification::NOISE,
    PointCloudClassification::INVALID};
  for (const auto classification : classifications) {
    if (uppercase == point_types::to_string(classification)) {
      return classification;
    }
  }
  throw std::invalid_argument("Unknown point cloud classification: '" + name + "'");
}

// The model writes and reads the Autoware point types by its own layouts
#define SPARSEDRIVE_CHECK_FIELD(model, autoware, field)                                    \
  static_assert(                                                                           \
    offsetof(model, field) == offsetof(autoware, field), "Offset of " #field " differs."); \
  static_assert(                                                                           \
    std::is_same_v<decltype(model::field), decltype(autoware::field)>,                     \
    "Type of " #field " differs.")

SPARSEDRIVE_CHECK_FIELD(lidar::CloudPointTypeXYZI, point_types::PointXYZI, intensity);
static_assert(sizeof(lidar::CloudPointTypeXYZI) == sizeof(point_types::PointXYZI));

SPARSEDRIVE_CHECK_FIELD(lidar::CloudPointTypeXYZIRC, point_types::PointXYZIRC, intensity);
SPARSEDRIVE_CHECK_FIELD(lidar::CloudPointTypeXYZIRC, point_types::PointXYZIRC, return_type);
SPARSEDRIVE_CHECK_FIELD(lidar::CloudPointTypeXYZIRC, point_types::PointXYZIRC, channel);
static_assert(sizeof(lidar::CloudPointTypeXYZIRC) == sizeof(point_types::PointXYZIRC));

SPARSEDRIVE_CHECK_FIELD(lidar::CloudPointTypeXYZIRADRT, point_types::PointXYZIRADRT, intensity);
SPARSEDRIVE_CHECK_FIELD(lidar::CloudPointTypeXYZIRADRT, point_types::PointXYZIRADRT, ring);
SPARSEDRIVE_CHECK_FIELD(lidar::CloudPointTypeXYZIRADRT, point_types::PointXYZIRADRT, azimuth);
SPARSEDRIVE_CHECK_FIELD(lidar::CloudPointTypeXYZIRADRT, point_types::PointXYZIRADRT, distance);
SPARSEDRIVE_CHECK_FIELD(lidar::CloudPointTypeXYZIRADRT, point_types::PointXYZIRADRT, return_type);
SPARSEDRIVE_CHECK_FIELD(lidar::CloudPointTypeXYZIRADRT, point_types::PointXYZIRADRT, time_stamp);
static_assert(sizeof(lidar::CloudPointTypeXYZIRADRT) == sizeof(point_types::PointXYZIRADRT));

SPARSEDRIVE_CHECK_FIELD(lidar::CloudPointTypeXYZIRCAEDT, point_types::PointXYZIRCAEDT, intensity);
SPARSEDRIVE_CHECK_FIELD(lidar::CloudPointTypeXYZIRCAEDT, point_types::PointXYZIRCAEDT, channel);
SPARSEDRIVE_CHECK_FIELD(lidar::CloudPointTypeXYZIRCAEDT, point_types::PointXYZIRCAEDT, azimuth);
SPARSEDRIVE_CHECK_FIELD(lidar::CloudPointTypeXYZIRCAEDT, point_types::PointXYZIRCAEDT, elevation);
SPARSEDRIVE_CHECK_FIELD(lidar::CloudPointTypeXYZIRCAEDT, point_types::PointXYZIRCAEDT, distance);
SPARSEDRIVE_CHECK_FIELD(lidar::CloudPointTypeXYZIRCAEDT, point_types::PointXYZIRCAEDT, time_stamp);
static_assert(sizeof(lidar::CloudPointTypeXYZIRCAEDT) == sizeof(point_types::PointXYZIRCAEDT));

SPARSEDRIVE_CHECK_FIELD(segmentation3d::SegmentedPoint, point_types::PointXYZCPE, class_id);
SPARSEDRIVE_CHECK_FIELD(segmentation3d::SegmentedPoint, point_types::PointXYZCPE, probability);
SPARSEDRIVE_CHECK_FIELD(segmentation3d::SegmentedPoint, point_types::PointXYZCPE, entropy);
static_assert(sizeof(segmentation3d::SegmentedPoint) == sizeof(point_types::PointXYZCPE));
static_assert(
  segmentation3d::invalid_class_id ==
  static_cast<std::uint8_t>(point_types::PointCloudClassification::INVALID));

#undef SPARSEDRIVE_CHECK_FIELD

PointField make_field(const std::string & name, const std::uint32_t offset, const std::uint8_t type)
{
  PointField field;
  field.name = name;
  field.offset = offset;
  field.datatype = type;
  field.count = 1;
  return field;
}

}  // namespace

lidar::CloudFormat detect_cloud_format(const std::vector<PointField> & fields)
{
  const auto num_fields = fields.size();
  if (num_fields == 10 && point_types::is_data_layout_compatible_with_point_xyzircaedt(fields)) {
    return lidar::CloudFormat::XYZIRCAEDT;
  }
  if (num_fields == 9 && point_types::is_data_layout_compatible_with_point_xyziradrt(fields)) {
    return lidar::CloudFormat::XYZIRADRT;
  }
  if (num_fields == 6 && point_types::is_data_layout_compatible_with_point_xyzirc(fields)) {
    return lidar::CloudFormat::XYZIRC;
  }
  if (num_fields == 4 && point_types::is_data_layout_compatible_with_point_xyzi(fields)) {
    return lidar::CloudFormat::XYZI;
  }
  return lidar::CloudFormat::UNKNOWN;
}

lidar::PointCloudView to_point_cloud_view(const cuda_blackboard::CudaPointCloud2 & cloud)
{
  return lidar::PointCloudView{
    cloud.data.get(), static_cast<std::size_t>(cloud.height) * cloud.width,
    detect_cloud_format(cloud.fields)};
}

std::vector<PointField> segmented_cloud_fields()
{
  return point_cloud_msg_wrapper::generate_fields_from_point<
    point_types::PointXYZCPE, point_types::PointXYZCPEFieldGenerator>();
}

std::vector<PointField> visualization_cloud_fields()
{
  return {
    make_field("x", 0, PointField::FLOAT32), make_field("y", 4, PointField::FLOAT32),
    make_field("z", 8, PointField::FLOAT32), make_field("rgb", 12, PointField::FLOAT32)};
}

std::vector<PointField> cloud_fields(const lidar::CloudFormat format)
{
  switch (format) {
    case lidar::CloudFormat::XYZIRCAEDT:
      return {make_field("x", 0, PointField::FLOAT32),
              make_field("y", 4, PointField::FLOAT32),
              make_field("z", 8, PointField::FLOAT32),
              make_field("intensity", 12, PointField::UINT8),
              make_field("return_type", 13, PointField::UINT8),
              make_field("channel", 14, PointField::UINT16),
              make_field("azimuth", 16, PointField::FLOAT32),
              make_field("elevation", 20, PointField::FLOAT32),
              make_field("distance", 24, PointField::FLOAT32),
              make_field("time_stamp", 28, PointField::UINT32)};
    case lidar::CloudFormat::XYZIRADRT:
      return {make_field("x", 0, PointField::FLOAT32),
              make_field("y", 4, PointField::FLOAT32),
              make_field("z", 8, PointField::FLOAT32),
              make_field("intensity", 12, PointField::FLOAT32),
              make_field("ring", 16, PointField::UINT16),
              make_field("azimuth", 20, PointField::FLOAT32),
              make_field("distance", 24, PointField::FLOAT32),
              make_field("return_type", 28, PointField::UINT8),
              make_field("time_stamp", 32, PointField::FLOAT64)};
    case lidar::CloudFormat::XYZIRC:
      return {make_field("x", 0, PointField::FLOAT32),
              make_field("y", 4, PointField::FLOAT32),
              make_field("z", 8, PointField::FLOAT32),
              make_field("intensity", 12, PointField::UINT8),
              make_field("return_type", 13, PointField::UINT8),
              make_field("channel", 14, PointField::UINT16)};
    case lidar::CloudFormat::XYZI:
      return {
        make_field("x", 0, PointField::FLOAT32), make_field("y", 4, PointField::FLOAT32),
        make_field("z", 8, PointField::FLOAT32), make_field("intensity", 12, PointField::FLOAT32)};
    default:
      throw std::invalid_argument("A cloud of an unknown point layout has no fields.");
  }
}

std::vector<std::uint8_t> classification_ids(
  const std::vector<std::string> & class_names,
  const std::unordered_map<std::string, std::string> & class_mapping)
{
  std::vector<std::uint8_t> ids;
  ids.reserve(class_names.size());
  for (const auto & class_name : class_names) {
    const auto it = class_mapping.find(class_name);
    if (it == class_mapping.end()) {
      throw std::runtime_error("class_mapping has no entry for class name '" + class_name + "'.");
    }
    ids.push_back(static_cast<std::uint8_t>(to_pointcloud_classification(it->second)));
  }
  return ids;
}

}  // namespace autoware::sparsedrive
