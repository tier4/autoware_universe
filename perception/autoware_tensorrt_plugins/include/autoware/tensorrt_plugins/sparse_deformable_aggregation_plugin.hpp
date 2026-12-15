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

#ifndef AUTOWARE__TENSORRT_PLUGINS__SPARSE_DEFORMABLE_AGGREGATION_PLUGIN_HPP_
#define AUTOWARE__TENSORRT_PLUGINS__SPARSE_DEFORMABLE_AGGREGATION_PLUGIN_HPP_

#include <NvInferRuntime.h>
#include <NvInferRuntimePlugin.h>
#include <cuda_runtime.h>

#include <cstdint>
#include <string>
#include <vector>

constexpr char const * const kSPARSE_DEFORMABLE_AGGREGATION_PLUGIN_NAME{
  "SparseDeformableAggregation"};
constexpr char const * const kSPARSE_DEFORMABLE_AGGREGATION_PLUGIN_VERSION{"1"};
constexpr char const * const kSPARSE_DEFORMABLE_AGGREGATION_PLUGIN_NAMESPACE{""};

namespace autoware::tensorrt_plugins
{

namespace sparse_deformable_aggregation
{
// Throws std::invalid_argument, prefixed with the plugin name, unless the condition holds
void require(bool condition, std::string const & message);
}  // namespace sparse_deformable_aggregation

// Geometry of the sampled levels: dense grid cells (x, y, z) and voxel size of every level, the
// metric origin of the grids and the smallest occupied weight the aggregation divides by.
struct SparseDeformableAggregationParameters
{
  std::vector<std::int32_t> grid_dims;
  std::vector<float> voxel_sizes;
  std::vector<float> grid_origin;
  float min_occupancy;
};

// Inputs: key points (B, N, P, 3), weights after softmax (B, N, L * P, G), the features of the L
// levels (V + 1, C) whose row 0 is never read, then their dense [Z, Y, X] grids of feature rows.
// B must be 1, the features and grids have no batch dimension.
// Output: aggregated features (B, N, C).
class SparseDeformableAggregationPlugin : public nvinfer1::IPluginV3,
                                          public nvinfer1::IPluginV3OneCore,
                                          public nvinfer1::IPluginV3OneBuild,
                                          public nvinfer1::IPluginV3OneRuntime
{
public:
  SparseDeformableAggregationPlugin(
    const std::string & name, const SparseDeformableAggregationParameters & params);

  // fc_to_serialize_ points into params_, so a copy would serialize the fields of its source
  SparseDeformableAggregationPlugin(const SparseDeformableAggregationPlugin &) = delete;
  SparseDeformableAggregationPlugin & operator=(const SparseDeformableAggregationPlugin &) = delete;

  ~SparseDeformableAggregationPlugin() override = default;

  nvinfer1::IPluginCapability * getCapabilityInterface(
    nvinfer1::PluginCapabilityType type) noexcept override;

  nvinfer1::IPluginV3 * clone() noexcept override;

  char const * getPluginName() const noexcept override;

  char const * getPluginVersion() const noexcept override;

  char const * getPluginNamespace() const noexcept override;

  std::int32_t getNbOutputs() const noexcept override;

  std::int32_t configurePlugin(
    nvinfer1::DynamicPluginTensorDesc const * in, std::int32_t num_inputs,
    nvinfer1::DynamicPluginTensorDesc const * out, std::int32_t num_outputs) noexcept override;

  bool supportsFormatCombination(
    std::int32_t pos, nvinfer1::DynamicPluginTensorDesc const * in_out, std::int32_t num_inputs,
    std::int32_t num_outputs) noexcept override;

  std::int32_t getOutputDataTypes(
    nvinfer1::DataType * output_types, std::int32_t num_outputs,
    nvinfer1::DataType const * input_types, std::int32_t num_inputs) const noexcept override;

  std::int32_t getOutputShapes(
    nvinfer1::DimsExprs const * inputs, std::int32_t num_inputs,
    nvinfer1::DimsExprs const * shape_inputs, std::int32_t num_shape_inputs,
    nvinfer1::DimsExprs * outputs, std::int32_t num_outputs,
    nvinfer1::IExprBuilder & expr_builder) noexcept override;

  std::int32_t enqueue(
    nvinfer1::PluginTensorDesc const * input_desc, nvinfer1::PluginTensorDesc const * output_desc,
    void const * const * inputs, void * const * outputs, void * workspace,
    cudaStream_t stream) noexcept override;

  std::int32_t onShapeChange(
    nvinfer1::PluginTensorDesc const * in, std::int32_t num_inputs,
    nvinfer1::PluginTensorDesc const * out, std::int32_t num_outputs) noexcept override;

  nvinfer1::IPluginV3 * attachToContext(
    nvinfer1::IPluginResourceContext * context) noexcept override;

  nvinfer1::PluginFieldCollection const * getFieldsToSerialize() noexcept override;

  std::size_t getWorkspaceSize(
    nvinfer1::DynamicPluginTensorDesc const * inputs, std::int32_t num_inputs,
    nvinfer1::DynamicPluginTensorDesc const * outputs,
    std::int32_t num_outputs) const noexcept override;

private:
  static constexpr std::int32_t INOUT_KEY_POINTS_INDEX{0};
  static constexpr std::int32_t INOUT_WEIGHTS_INDEX{1};
  static constexpr std::int32_t INOUT_FIRST_FEATURES_INDEX{2};

  std::int32_t numLevels() const;

  std::int32_t firstGridIndex() const;

  // Throws std::invalid_argument when the tensors break a shape relation the kernel relies on, or
  // when a block needs more shared memory than the device has. Dimensions that are not known yet
  // (-1) are skipped.
  void validateShapes(
    std::vector<nvinfer1::Dims> const & inputs, std::vector<nvinfer1::Dims> const & outputs) const;

  void initFieldsToSerialize();

  std::string layer_name_;
  SparseDeformableAggregationParameters params_;
  std::vector<nvinfer1::PluginField> data_to_serialize_;
  nvinfer1::PluginFieldCollection fc_to_serialize_;
};

}  // namespace autoware::tensorrt_plugins

#endif  // AUTOWARE__TENSORRT_PLUGINS__SPARSE_DEFORMABLE_AGGREGATION_PLUGIN_HPP_
