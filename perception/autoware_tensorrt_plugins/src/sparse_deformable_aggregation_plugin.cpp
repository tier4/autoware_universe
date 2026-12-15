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

#include "autoware/tensorrt_plugins/sparse_deformable_aggregation_plugin.hpp"

#include "autoware/sparse_deformable_aggregation_ops/sparse_deformable_aggregation.hpp"
#include "autoware/tensorrt_plugins/plugin_utils.hpp"

#include <NvInferRuntime.h>
#include <NvInferRuntimePlugin.h>
#include <cuda_fp16.h>
#include <cuda_runtime.h>

#include <cstddef>
#include <cstdint>
#include <exception>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <vector>

namespace autoware::tensorrt_plugins
{

namespace ops = autoware::sparse_deformable_aggregation_ops;

using nvinfer1::DataType;
using nvinfer1::Dims;
using nvinfer1::DimsExprs;
using nvinfer1::DynamicPluginTensorDesc;
using nvinfer1::IExprBuilder;
using nvinfer1::IPluginCapability;
using nvinfer1::IPluginResourceContext;
using nvinfer1::IPluginV3;
using nvinfer1::IPluginV3OneBuild;
using nvinfer1::IPluginV3OneCore;
using nvinfer1::IPluginV3OneRuntime;
using nvinfer1::PluginCapabilityType;
using nvinfer1::PluginFieldCollection;
using nvinfer1::PluginFieldType;
using nvinfer1::PluginTensorDesc;
using nvinfer1::TensorFormat;

namespace
{

using sparse_deformable_aggregation::require;

// A dimension that is not known yet (-1 at build time) matches anything
bool matches(const std::int64_t actual, const std::int64_t expected)
{
  return actual < 0 || expected < 0 || actual == expected;
}

Dims dims_of(DynamicPluginTensorDesc const & desc)
{
  return desc.desc.dims;
}

Dims dims_of(PluginTensorDesc const & desc)
{
  return desc.dims;
}

template <typename Desc>
std::vector<Dims> collect_dims(Desc const * descs, const std::int32_t count)
{
  std::vector<Dims> dims;
  dims.reserve(count);
  for (std::int32_t i = 0; i < count; ++i) {
    dims.push_back(dims_of(descs[i]));
  }
  return dims;
}

std::size_t max_shared_bytes_per_block()
{
  std::int32_t device = 0;
  std::int32_t max_bytes = 0;
  require(
    cudaGetDevice(&device) == cudaSuccess &&
      cudaDeviceGetAttribute(&max_bytes, cudaDevAttrMaxSharedMemoryPerBlock, device) == cudaSuccess,
    "cannot query the shared memory per block of the device");
  return static_cast<std::size_t>(max_bytes);
}

}  // namespace

void sparse_deformable_aggregation::require(const bool condition, const std::string & message)
{
  if (!condition) {
    throw std::invalid_argument("SparseDeformableAggregation: " + message);
  }
}

SparseDeformableAggregationPlugin::SparseDeformableAggregationPlugin(
  const std::string & name, const SparseDeformableAggregationParameters & params)
: layer_name_{name}, params_{params}
{
  initFieldsToSerialize();
}

std::int32_t SparseDeformableAggregationPlugin::numLevels() const
{
  return static_cast<std::int32_t>(params_.voxel_sizes.size());
}

std::int32_t SparseDeformableAggregationPlugin::firstGridIndex() const
{
  return INOUT_FIRST_FEATURES_INDEX + numLevels();
}

void SparseDeformableAggregationPlugin::validateShapes(
  std::vector<Dims> const & inputs, std::vector<Dims> const & outputs) const
{
  const std::int32_t num_levels = numLevels();
  require(
    static_cast<std::int32_t>(inputs.size()) == firstGridIndex() + num_levels,
    "expected 2 + 2 * num_levels inputs");
  require(outputs.size() == 1, "expected one output");

  const auto & key_points_dims = inputs[INOUT_KEY_POINTS_INDEX];
  const auto & weights_dims = inputs[INOUT_WEIGHTS_INDEX];
  require(key_points_dims.nbDims == 4, "key_points must be (B, N, P, 3)");
  require(matches(key_points_dims.d[3], 3), "key_points must end with 3 coordinates");
  require(
    matches(key_points_dims.d[0], 1),
    "B must be 1, the features and grids have no batch dimension");
  require(weights_dims.nbDims == 4, "weights must be (B, N, L * P, G)");
  require(
    matches(weights_dims.d[0], key_points_dims.d[0]) &&
      matches(weights_dims.d[1], key_points_dims.d[1]),
    "weights and key_points must share B and N");
  if (key_points_dims.d[2] >= 0) {
    require(
      matches(weights_dims.d[2], num_levels * key_points_dims.d[2]),
      "weights must hold L * P samples");
  }

  const auto & first_features_dims = inputs[INOUT_FIRST_FEATURES_INDEX];
  for (std::int32_t level = 0; level < num_levels; ++level) {
    const auto & features_dims = inputs[INOUT_FIRST_FEATURES_INDEX + level];
    require(features_dims.nbDims == 2, "features of every level must be (V + 1, C)");
    require(
      matches(features_dims.d[1], first_features_dims.d[1]),
      "features of every level must share C");

    const auto & grid_dims = inputs[firstGridIndex() + level];
    std::int64_t grid_volume = 1;
    for (std::int32_t axis = 0; axis < grid_dims.nbDims; ++axis) {
      grid_volume = grid_dims.d[axis] < 0 ? -1 : grid_volume * grid_dims.d[axis];
      if (grid_volume < 0) {
        break;
      }
    }
    const std::int64_t expected_volume = static_cast<std::int64_t>(params_.grid_dims[level * 3]) *
                                         params_.grid_dims[level * 3 + 1] *
                                         params_.grid_dims[level * 3 + 2];
    require(matches(grid_volume, expected_volume), "grid of every level must hold X * Y * Z cells");
  }

  const std::int64_t num_channels = first_features_dims.d[1];
  const std::int64_t num_groups = weights_dims.d[3];
  if (num_channels >= 0 && num_groups >= 0) {
    require(
      num_groups > 0 && num_channels >= num_groups && num_channels % num_groups == 0,
      "C must be a positive multiple of G");
  }

  const std::int64_t num_points = key_points_dims.d[2];
  if (num_points >= 0 && num_groups >= 0) {
    const std::size_t shared_bytes = ops::sparse_deformable_aggregation_shared_bytes(
      num_levels, static_cast<std::int32_t>(num_points), static_cast<std::int32_t>(num_groups));
    const std::size_t max_shared_bytes = max_shared_bytes_per_block();
    require(
      shared_bytes <= max_shared_bytes,
      "L * P samples with G groups need " + std::to_string(shared_bytes) +
        " bytes of shared memory per block, the device has " + std::to_string(max_shared_bytes));
  }

  require(outputs[0].nbDims == 3, "output must be (B, N, C)");
}

void SparseDeformableAggregationPlugin::initFieldsToSerialize()
{
  data_to_serialize_.emplace_back(
    "grid_dims", params_.grid_dims.data(), PluginFieldType::kINT32, params_.grid_dims.size());
  data_to_serialize_.emplace_back(
    "voxel_sizes", params_.voxel_sizes.data(), PluginFieldType::kFLOAT32,
    params_.voxel_sizes.size());
  data_to_serialize_.emplace_back(
    "grid_origin", params_.grid_origin.data(), PluginFieldType::kFLOAT32,
    params_.grid_origin.size());
  data_to_serialize_.emplace_back(
    "min_occupancy", &params_.min_occupancy, PluginFieldType::kFLOAT32, 1);
  fc_to_serialize_.nbFields = static_cast<std::int32_t>(data_to_serialize_.size());
  fc_to_serialize_.fields = data_to_serialize_.data();
}

IPluginCapability * SparseDeformableAggregationPlugin::getCapabilityInterface(
  PluginCapabilityType type) noexcept
{
  if (type == PluginCapabilityType::kBUILD) {
    return static_cast<IPluginV3OneBuild *>(this);
  }
  if (type == PluginCapabilityType::kRUNTIME) {
    return static_cast<IPluginV3OneRuntime *>(this);
  }
  if (type == PluginCapabilityType::kCORE) {
    return static_cast<IPluginV3OneCore *>(this);
  }
  return nullptr;
}

IPluginV3 * SparseDeformableAggregationPlugin::clone() noexcept
{
  try {
    return new SparseDeformableAggregationPlugin{layer_name_, params_};
  } catch (std::exception const & e) {
    caughtError(e);
  }
  return nullptr;
}

char const * SparseDeformableAggregationPlugin::getPluginName() const noexcept
{
  return kSPARSE_DEFORMABLE_AGGREGATION_PLUGIN_NAME;
}

char const * SparseDeformableAggregationPlugin::getPluginVersion() const noexcept
{
  return kSPARSE_DEFORMABLE_AGGREGATION_PLUGIN_VERSION;
}

char const * SparseDeformableAggregationPlugin::getPluginNamespace() const noexcept
{
  return kSPARSE_DEFORMABLE_AGGREGATION_PLUGIN_NAMESPACE;
}

std::int32_t SparseDeformableAggregationPlugin::getNbOutputs() const noexcept
{
  return 1;
}

std::int32_t SparseDeformableAggregationPlugin::configurePlugin(
  DynamicPluginTensorDesc const * in, std::int32_t num_inputs, DynamicPluginTensorDesc const * out,
  std::int32_t num_outputs) noexcept
{
  try {
    validateShapes(collect_dims(in, num_inputs), collect_dims(out, num_outputs));
    return 0;
  } catch (std::exception const & e) {
    caughtError(e);
  }
  return -1;
}

bool SparseDeformableAggregationPlugin::supportsFormatCombination(
  std::int32_t pos, DynamicPluginTensorDesc const * in_out, std::int32_t num_inputs,
  [[maybe_unused]] std::int32_t num_outputs) noexcept
{
  const auto & desc = in_out[pos].desc;
  if (desc.format != TensorFormat::kLINEAR) {
    return false;
  }
  if (pos == INOUT_KEY_POINTS_INDEX || pos == INOUT_WEIGHTS_INDEX) {
    return desc.type == DataType::kFLOAT;
  }
  if (pos >= firstGridIndex() && pos < num_inputs) {
    return desc.type == DataType::kINT32;
  }
  // Features of every level and the output share the feature type of the first level
  const auto feature_type = in_out[INOUT_FIRST_FEATURES_INDEX].desc.type;
  return desc.type == feature_type &&
         (feature_type == DataType::kFLOAT || feature_type == DataType::kHALF);
}

std::int32_t SparseDeformableAggregationPlugin::getOutputDataTypes(
  DataType * output_types, [[maybe_unused]] std::int32_t num_outputs, DataType const * input_types,
  [[maybe_unused]] std::int32_t num_inputs) const noexcept
{
  output_types[0] = input_types[INOUT_FIRST_FEATURES_INDEX];
  return 0;
}

std::int32_t SparseDeformableAggregationPlugin::getOutputShapes(
  DimsExprs const * inputs, std::int32_t num_inputs,
  [[maybe_unused]] DimsExprs const * shape_inputs, [[maybe_unused]] std::int32_t num_shape_inputs,
  DimsExprs * outputs, std::int32_t num_outputs,
  [[maybe_unused]] IExprBuilder & expr_builder) noexcept
{
  // Runs before configurePlugin, so a wrong ONNX fails the build here instead of reading past the
  // inputs
  try {
    require(num_inputs == firstGridIndex() + numLevels(), "expected 2 + 2 * num_levels inputs");
    require(num_outputs == 1, "expected one output");
    require(inputs[INOUT_KEY_POINTS_INDEX].nbDims == 4, "key_points must be (B, N, P, 3)");
    require(
      inputs[INOUT_FIRST_FEATURES_INDEX].nbDims == 2, "features of every level must be (V + 1, C)");

    outputs[0].nbDims = 3;
    outputs[0].d[0] = inputs[INOUT_KEY_POINTS_INDEX].d[0];
    outputs[0].d[1] = inputs[INOUT_KEY_POINTS_INDEX].d[1];
    outputs[0].d[2] = inputs[INOUT_FIRST_FEATURES_INDEX].d[1];
    return 0;
  } catch (std::exception const & e) {
    caughtError(e);
  }
  return -1;
}

std::int32_t SparseDeformableAggregationPlugin::enqueue(
  PluginTensorDesc const * input_desc, PluginTensorDesc const * output_desc,
  void const * const * inputs, void * const * outputs, [[maybe_unused]] void * workspace,
  cudaStream_t stream) noexcept
{
  const auto & key_points_dims = input_desc[INOUT_KEY_POINTS_INDEX].dims;
  const auto & weights_dims = input_desc[INOUT_WEIGHTS_INDEX].dims;
  const auto num_anchors = static_cast<std::int32_t>(key_points_dims.d[0] * key_points_dims.d[1]);
  const auto num_points = static_cast<std::int32_t>(key_points_dims.d[2]);
  const auto num_groups = static_cast<std::int32_t>(weights_dims.d[3]);
  const auto num_channels =
    static_cast<std::int32_t>(input_desc[INOUT_FIRST_FEATURES_INDEX].dims.d[1]);

  const auto * key_points = static_cast<const float *>(inputs[INOUT_KEY_POINTS_INDEX]);
  const auto * weights = static_cast<const float *>(inputs[INOUT_WEIGHTS_INDEX]);
  const auto launch = [&](auto * output) {
    using T = std::remove_pointer_t<decltype(output)>;
    ops::SparseLevels<T> levels{};
    levels.num_levels = numLevels();
    for (std::int32_t level = 0; level < levels.num_levels; ++level) {
      const std::int32_t features_index = INOUT_FIRST_FEATURES_INDEX + level;
      levels.features[level] = static_cast<const T *>(inputs[features_index]);
      levels.num_voxels[level] =
        static_cast<std::int32_t>(input_desc[features_index].dims.d[0] - 1);
      levels.grids[level] = static_cast<const std::int32_t *>(inputs[firstGridIndex() + level]);
      for (std::int32_t axis = 0; axis < 3; ++axis) {
        levels.grid_dims[level][axis] = params_.grid_dims[level * 3 + axis];
      }
      levels.voxel_sizes[level] = params_.voxel_sizes[level];
    }
    for (std::int32_t axis = 0; axis < 3; ++axis) {
      levels.grid_origin[axis] = params_.grid_origin[axis];
    }
    return ops::sparse_deformable_aggregation_launch(
      key_points, weights, levels, num_anchors, num_points, num_groups, num_channels,
      params_.min_occupancy, output, stream);
  };
  const cudaError_t status = PLUGIN_CUDA_CHECK(
    output_desc[0].type == DataType::kHALF ? launch(static_cast<half *>(outputs[0]))
                                           : launch(static_cast<float *>(outputs[0])));
  return status == cudaSuccess ? 0 : -1;
}

std::int32_t SparseDeformableAggregationPlugin::onShapeChange(
  PluginTensorDesc const * in, std::int32_t num_inputs, PluginTensorDesc const * out,
  std::int32_t num_outputs) noexcept
{
  try {
    validateShapes(collect_dims(in, num_inputs), collect_dims(out, num_outputs));
    return 0;
  } catch (std::exception const & e) {
    caughtError(e);
  }
  return -1;
}

IPluginV3 * SparseDeformableAggregationPlugin::attachToContext(
  [[maybe_unused]] IPluginResourceContext * context) noexcept
{
  return clone();
}

PluginFieldCollection const * SparseDeformableAggregationPlugin::getFieldsToSerialize() noexcept
{
  return &fc_to_serialize_;
}

std::size_t SparseDeformableAggregationPlugin::getWorkspaceSize(
  [[maybe_unused]] DynamicPluginTensorDesc const * inputs, [[maybe_unused]] std::int32_t num_inputs,
  [[maybe_unused]] DynamicPluginTensorDesc const * outputs,
  [[maybe_unused]] std::int32_t num_outputs) const noexcept
{
  return 0;
}

}  // namespace autoware::tensorrt_plugins
