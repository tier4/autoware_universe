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

#ifndef AUTOWARE__QCNET__STREAM__PIPELINE_HPP_
#define AUTOWARE__QCNET__STREAM__PIPELINE_HPP_

#include "autoware/qcnet/lanelet_map.hpp"
#include "autoware/qcnet/pipeline.hpp"
#include "autoware/qcnet/postprocess.hpp"
#include "autoware/qcnet/preprocess.hpp"
#include "autoware/qcnet/stream/runtime.hpp"
#include "autoware/qcnet/stream/state.hpp"
#include "autoware/qcnet/track_histories.hpp"
#include "autoware/qcnet/types.hpp"

#include <Eigen/Core>
#include <tl_expected/expected.hpp>

#include <cstddef>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace autoware::qcnet::stream
{
/**
 * Streaming inference: the agent encodings of past history steps and the map encoding are kept on
 * the device between messages, so each message encodes only the newest step (`qcnet_step`) and then
 * decodes (`qcnet_decoder`). The map is encoded (`qcnet_map`) within `streaming.map_radius` of the
 * ego and re-encoded after the ego has moved `streaming.map_update_distance`.
 *
 * Grid: every message is one history step at its stamp. When messages are missing, the skipped
 * steps (`time_step` apart, ending at the stamp) are caught up from the buffered observations
 * before the current one; after a gap longer than the history window, or when time goes
 * backwards, the stream restarts. A step's samples are final once encoded (they are not
 * re-interpolated later), unlike the full-window `snapshot::Pipeline`.
 *
 * Targets are the predictable objects of the message that are observed at the current step, even
 * one seen for the first time: its history is then all invalid and the network predicts from its
 * current pose only, as in `snapshot::Pipeline`. An object whose heading convention is reversed
 * restarts its history (and is predicted from its current pose again).
 */
class Pipeline : public PipelineBase
{
public:
  Pipeline(const ModelSpec & spec, const PipelineParams & params, std::unique_ptr<Runtime> runtime);

  void set_map(const lanelet::LaneletMapConstPtr & map) override;
  bool has_map() const override { return map_converter_.polygons() != nullptr; }

  tl::expected<PipelineResult, std::string> run(
    const TrackedObjects & objects, const Odometry & odometry) override;

  const State & state() const { return state_; }
  /// Number of `qcnet_map` / `qcnet_step` calls so far.
  size_t num_map_encodings() const { return num_map_encodings_; }
  size_t num_steps() const { return num_steps_; }

private:
  void reset_stream();
  tl::expected<void, std::string> update_map(const Eigen::Vector2d & ego);
  tl::expected<void, std::string> encode_step(double t, double dt, PipelineStats & stats);

  ModelSpec spec_;
  PipelineParams params_;
  std::unique_ptr<Runtime> runtime_;
  LaneletMapConverter map_converter_;
  Preprocessor preprocessor_;
  Postprocessor postprocessor_;
  TrackHistories histories_;
  State state_;

  std::optional<double> last_step_stamp_;
  // Map encoding: polygons it was built from, its center (the frame origin of every input).
  PolygonsPtr encoded_polygons_;
  std::optional<Eigen::Vector2d> map_center_;
  int32_t num_polygons_{0};
  int32_t num_points_{0};
  size_t num_truncated_polygons_{0};
  // Agents of the latest step, in the rows passed to the step graph.
  std::vector<SampledHistory> step_agents_;
  std::vector<int32_t> step_slots_;
  size_t step_ego_index_{0};

  size_t num_map_encodings_{0};
  size_t num_steps_{0};
};
}  // namespace autoware::qcnet::stream

#endif  // AUTOWARE__QCNET__STREAM__PIPELINE_HPP_
