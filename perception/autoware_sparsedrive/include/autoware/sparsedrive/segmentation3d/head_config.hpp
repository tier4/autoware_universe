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

#ifndef AUTOWARE__SPARSEDRIVE__SEGMENTATION3D__HEAD_CONFIG_HPP_
#define AUTOWARE__SPARSEDRIVE__SEGMENTATION3D__HEAD_CONFIG_HPP_

#include <algorithm>
#include <cctype>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

namespace autoware::sparsedrive::segmentation3d
{

/// How the labels of the voxels reach the points of the published clouds.
enum class SourceReconstruction {
  NONE,
  PARTIAL,
  FULL,
};

/// Classes, colors and filter of the segmentation head, a PTv3 decoder over the lidar encoder
/// stages, plus the lidar capacities its output clouds are sized by.
class HeadConfig
{
public:
  HeadConfig(
    const std::vector<std::string> & segmentation_class_names,
    const std::vector<std::uint8_t> & class_id_to_classification,
    const std::vector<std::int64_t> & palette, const std::vector<std::string> & filter_classes,
    const std::string & filter_output_format, const bool filter_apply_to_segmentation,
    const std::string & source_reconstruction, const std::vector<std::int64_t> & dec_depths,
    const std::size_t num_decoder_stages, const std::int64_t cloud_capacity,
    const std::int64_t max_num_voxels)
  {
    if (segmentation_class_names.empty()) {
      throw std::runtime_error("segmentation3d.class_names must not be empty.");
    }
    cloud_capacity_ = cloud_capacity;
    max_num_voxels_ = max_num_voxels;
    segmentation_class_names_ = segmentation_class_names;
    colors_rgb_ = make_palette(segmentation_class_names_, palette);
    if (class_id_to_classification.size() != segmentation_class_names_.size()) {
      throw std::runtime_error(
        "class_id_to_classification must hold one classification per segmentation class.");
    }
    class_id_to_classification_ = class_id_to_classification;
    for (auto & class_name : segmentation_class_names_) {
      std::transform(class_name.begin(), class_name.end(), class_name.begin(), [](unsigned char c) {
        return std::tolower(c);
      });
    }
    filter_class_indices_ = make_filter_class_indices(segmentation_class_names_, filter_classes);
    filter_output_format_ = filter_output_format;
    filter_apply_to_segmentation_ = filter_apply_to_segmentation;
    source_reconstruction_ = parse_source_reconstruction(source_reconstruction);

    // dec_depths drives the seg-head engine input set: block stages consume their serialization
    if (dec_depths.size() != num_decoder_stages) {
      throw std::runtime_error(
        "dec_depths must contain one entry per decoder stage (pooling_strides size = " +
        std::to_string(num_decoder_stages) + "), got " + std::to_string(dec_depths.size()) + ".");
    }
    for (const auto depth : dec_depths) {
      if (depth < 0) {
        throw std::runtime_error("dec_depths entries must be non-negative.");
      }
    }
    dec_depths_ = dec_depths;
  }

  static SourceReconstruction parse_source_reconstruction(const std::string & value)
  {
    if (value == "none") {
      return SourceReconstruction::NONE;
    }
    if (value == "partial") {
      return SourceReconstruction::PARTIAL;
    }
    if (value == "full") {
      return SourceReconstruction::FULL;
    }
    throw std::runtime_error("source_reconstruction must be one of: 'none', 'partial', or 'full'.");
  }

  static std::vector<std::uint32_t> make_filter_class_indices(
    const std::vector<std::string> & class_names, const std::vector<std::string> & filter_classes)
  {
    std::vector<std::uint32_t> indices;
    for (const auto & filter_class : filter_classes) {
      auto it = std::find(class_names.begin(), class_names.end(), filter_class);
      if (it == class_names.end()) {
        throw std::runtime_error("Filter class '" + filter_class + "' not found in class names.");
      }
      indices.push_back(static_cast<std::uint32_t>(std::distance(class_names.begin(), it)));
    }
    return indices;
  }

  static std::vector<float> make_palette(
    const std::vector<std::string> & class_names, const std::vector<std::int64_t> & palette)
  {
    if (palette.size() % 3 != 0) {
      throw std::runtime_error("Palette size must be a multiple of 3.");
    }
    if (palette.size() != class_names.size() * 3) {
      throw std::runtime_error("Palette size does not match class names size.");
    }

    std::vector<float> colors;
    colors.reserve(class_names.size());
    for (size_t i = 0; i < palette.size(); i += 3) {
      const auto r = palette[i];
      const auto g = palette[i + 1];
      const auto b = palette[i + 2];
      if (r < 0 || r > 255 || g < 0 || g > 255 || b < 0 || b > 255) {
        throw std::runtime_error("Color values must be within 0-255 range.");
      }

      const std::uint32_t rgb = (static_cast<std::uint32_t>(r) << 16u) |
                                (static_cast<std::uint32_t>(g) << 8u) |
                                static_cast<std::uint32_t>(b);
      float rgb_float = 0.0f;
      memcpy(&rgb_float, &rgb, sizeof(rgb_float));
      colors.push_back(rgb_float);
    }
    return colors;
  }

  // CUDA parameters
  const std::uint32_t threads_per_block_{256};  // threads number for a block

  std::vector<std::string> segmentation_class_names_;
  std::vector<std::int64_t> dec_depths_;  // decoder block counts per stage
  std::vector<float> colors_rgb_;
  // Classification id the output points carry for every class id of the model
  std::vector<std::uint8_t> class_id_to_classification_;
  std::vector<std::uint32_t> filter_class_indices_;
  std::string filter_output_format_;
  bool filter_apply_to_segmentation_{};
  SourceReconstruction source_reconstruction_{SourceReconstruction::NONE};

  // Capacities of the lidar encoder the output clouds are sized by
  std::int64_t cloud_capacity_{};
  std::int64_t max_num_voxels_{};
};

}  // namespace autoware::sparsedrive::segmentation3d

#endif  // AUTOWARE__SPARSEDRIVE__SEGMENTATION3D__HEAD_CONFIG_HPP_
