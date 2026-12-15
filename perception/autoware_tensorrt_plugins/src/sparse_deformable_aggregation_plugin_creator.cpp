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

#include "autoware/tensorrt_plugins/sparse_deformable_aggregation_plugin_creator.hpp"

#include "autoware/sparse_deformable_aggregation_ops/sparse_deformable_aggregation.hpp"
#include "autoware/tensorrt_plugins/plugin_utils.hpp"
#include "autoware/tensorrt_plugins/sparse_deformable_aggregation_plugin.hpp"

#include <NvInferRuntimePlugin.h>

#include <algorithm>
#include <cstdint>
#include <exception>
#include <string>
#include <vector>

namespace autoware::tensorrt_plugins
{

namespace
{

using sparse_deformable_aggregation::require;

template <typename T>
std::vector<T> read_field(
  const nvinfer1::PluginField & field, const nvinfer1::PluginFieldType expected_type)
{
  const std::string name = field.name;
  require(field.type == expected_type, name + " has the wrong type");
  require(field.data != nullptr, name + " has no data");
  require(field.length >= 0, name + " has a negative length");
  const auto * data = static_cast<const T *>(field.data);
  return std::vector<T>(data, data + field.length);
}

}  // namespace

REGISTER_TENSORRT_PLUGIN(SparseDeformableAggregationPluginCreator);

SparseDeformableAggregationPluginCreator::SparseDeformableAggregationPluginCreator()
{
  plugin_attributes_.emplace_back("grid_dims", nullptr, nvinfer1::PluginFieldType::kINT32, 0);
  plugin_attributes_.emplace_back("voxel_sizes", nullptr, nvinfer1::PluginFieldType::kFLOAT32, 0);
  plugin_attributes_.emplace_back("grid_origin", nullptr, nvinfer1::PluginFieldType::kFLOAT32, 3);
  plugin_attributes_.emplace_back("min_occupancy", nullptr, nvinfer1::PluginFieldType::kFLOAT32, 1);
  fc_.nbFields = static_cast<std::int32_t>(plugin_attributes_.size());
  fc_.fields = plugin_attributes_.data();
}

nvinfer1::PluginFieldCollection const *
SparseDeformableAggregationPluginCreator::getFieldNames() noexcept
{
  return &fc_;
}

nvinfer1::IPluginV3 * SparseDeformableAggregationPluginCreator::createPlugin(
  char const * name, nvinfer1::PluginFieldCollection const * fc,
  [[maybe_unused]] nvinfer1::TensorRTPhase phase) noexcept
{
  try {
    require(fc != nullptr, "no plugin fields");
    SparseDeformableAggregationParameters params{};
    std::vector<float> min_occupancy;
    for (std::int32_t i = 0; i < fc->nbFields; ++i) {
      const auto & field = fc->fields[i];
      const std::string field_name = field.name;
      if (field_name == "grid_dims") {
        params.grid_dims = read_field<std::int32_t>(field, nvinfer1::PluginFieldType::kINT32);
      } else if (field_name == "voxel_sizes") {
        params.voxel_sizes = read_field<float>(field, nvinfer1::PluginFieldType::kFLOAT32);
      } else if (field_name == "grid_origin") {
        params.grid_origin = read_field<float>(field, nvinfer1::PluginFieldType::kFLOAT32);
      } else if (field_name == "min_occupancy") {
        min_occupancy = read_field<float>(field, nvinfer1::PluginFieldType::kFLOAT32);
      }
    }
    const auto num_levels = params.voxel_sizes.size();
    require(num_levels > 0, "voxel_sizes needs at least one level");
    require(
      num_levels <=
        static_cast<std::size_t>(autoware::sparse_deformable_aggregation_ops::kMaxLevels),
      "at most " + std::to_string(autoware::sparse_deformable_aggregation_ops::kMaxLevels) +
        " levels are supported");
    require(params.grid_dims.size() == 3 * num_levels, "grid_dims needs (x, y, z) per level");
    require(params.grid_origin.size() == 3, "grid_origin needs (x, y, z)");
    require(min_occupancy.size() == 1, "min_occupancy needs one value");
    params.min_occupancy = min_occupancy[0];
    require(params.min_occupancy > 0.0F, "min_occupancy must be positive");
    require(
      std::all_of(
        params.voxel_sizes.begin(), params.voxel_sizes.end(),
        [](const float size) { return size > 0.0F; }),
      "voxel_sizes must be positive");
    require(
      std::all_of(
        params.grid_dims.begin(), params.grid_dims.end(),
        [](const std::int32_t size) { return size > 0; }),
      "grid_dims must be positive");
    return new SparseDeformableAggregationPlugin(std::string(name), params);
  } catch (std::exception const & e) {
    caughtError(e);
  }
  return nullptr;
}

}  // namespace autoware::tensorrt_plugins
