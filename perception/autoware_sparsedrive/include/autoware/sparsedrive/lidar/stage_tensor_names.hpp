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

#ifndef AUTOWARE__SPARSEDRIVE__LIDAR__STAGE_TENSOR_NAMES_HPP_
#define AUTOWARE__SPARSEDRIVE__LIDAR__STAGE_TENSOR_NAMES_HPP_

#include <cstddef>
#include <string>

namespace autoware::sparsedrive::lidar
{

/// Name of the point features of an encoder stage in the encoder and the head graphs.
inline std::string stage_feature_name(const std::size_t stage_index)
{
  return "point_feat_" + std::to_string(stage_index);
}

/// Name of the voxel coordinates of an encoder stage in the head graphs.
inline std::string stage_grid_coord_name(const std::size_t stage_index)
{
  return "point_grid_coord_" + std::to_string(stage_index);
}

/// Name of the pooling cluster linking an encoder stage to the next one in the head graphs.
inline std::string pooling_cluster_name(const std::size_t stage_index)
{
  return "pooling_cluster_" + std::to_string(stage_index);
}

}  // namespace autoware::sparsedrive::lidar

#endif  // AUTOWARE__SPARSEDRIVE__LIDAR__STAGE_TENSOR_NAMES_HPP_
