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

#ifndef AUTOWARE__QCNET__SNAPSHOT__PIPELINE_HPP_
#define AUTOWARE__QCNET__SNAPSHOT__PIPELINE_HPP_

#include "autoware/qcnet/lanelet_map.hpp"
#include "autoware/qcnet/pipeline.hpp"
#include "autoware/qcnet/postprocess.hpp"
#include "autoware/qcnet/preprocess.hpp"
#include "autoware/qcnet/snapshot/runtime.hpp"
#include "autoware/qcnet/track_histories.hpp"
#include "autoware/qcnet/types.hpp"

#include <tl_expected/expected.hpp>

#include <lanelet2_core/LaneletMap.h>

#include <memory>
#include <string>

namespace autoware::qcnet::snapshot
{
/**
 * ROS-independent orchestration: history update -> map crop -> preprocess -> inference ->
 * postprocess. The map is converted once in `set_map`; `run` is called per tracked-objects message
 * and runs the whole network on the full history window.
 */
class Pipeline : public PipelineBase
{
public:
  Pipeline(const ModelSpec & spec, const PipelineParams & params, std::unique_ptr<Runtime> runtime);

  void set_map(const lanelet::LaneletMapConstPtr & map) override;
  bool has_map() const override { return map_converter_.polygons() != nullptr; }

  /**
   * Predict every object of `objects` (the caller handles an empty message itself). An error means
   * nothing can be published: the ego odometry is not available at the objects' stamp, no map was
   * received, no map polygon lies within `map_radius` of the ego, or inference failed. Objects that
   * are never predicted (see `is_predictable`) are context for the network and are published
   * without paths; a message with only such objects is returned without running the network.
   */
  tl::expected<PipelineResult, std::string> run(
    const TrackedObjects & objects, const Odometry & odometry) override;

  /// The last network input, for debugging (empty before the first inference).
  const QCNetInput & last_input() const { return last_input_; }

private:
  ModelSpec spec_;
  PipelineParams params_;
  std::unique_ptr<Runtime> runtime_;
  LaneletMapConverter map_converter_;
  Preprocessor preprocessor_;
  Postprocessor postprocessor_;
  TrackHistories histories_;
  QCNetInput last_input_;
};
}  // namespace autoware::qcnet::snapshot

#endif  // AUTOWARE__QCNET__SNAPSHOT__PIPELINE_HPP_
