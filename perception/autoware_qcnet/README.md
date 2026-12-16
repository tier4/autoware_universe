# autoware_qcnet

## Purpose

The `autoware_qcnet` package predicts the future trajectories of tracked objects with QCNet [1], a query-centric
trajectory prediction network. The model runtime runs ONNX exports with TensorRT.

Two inference modes are available, selected by `model_params.streaming`:

| Mode                | Graphs                                                    | What runs at every message                                     |
| ------------------- | --------------------------------------------------------- | -------------------------------------------------------------- |
| Streaming (default) | `qcnet_map.onnx`, `qcnet_step.onnx`, `qcnet_decoder.onnx` | Encode the newest history step, then decode from cached states |
| Full-window         | `qcnet.onnx`                                              | Encode the whole history window and the map, then decode       |

Both modes give the same predictions up to small numerical differences (see
[Performance and verification](#performance-and-verification)); streaming is about 4× faster.

## Inner-workings / Algorithms

### Pipeline

The diagram shows the streaming pipeline. The preprocessing mirrors the training pipeline so that the network sees
the same features at runtime.

```mermaid
flowchart TD
    map[/LaneletMapBin/] --> convert["Convert lanelets to polygons<br/>(once per map)"]
    objects[/TrackedObjects/] --> history["Update per-object histories<br/>(resolve headings)"]
    odometry[/Odometry/] --> history

    history --> grid["For each new 0.1 s grid step<br/>(skipped steps, then the current one)"]
    grid --> sample["Sample agents at the step<br/>and assign cache slots"]

    convert --> region{"New map, or ego moved more than<br/>map_update_distance?"}
    sample --> region
    region -- yes --> mapgraph["qcnet_map<br/>encode polygons within streaming.map_radius"]
    mapgraph --> mapcache[(Map encoding)]

    sample --> stepgraph["qcnet_step<br/>encode the newest step of every agent"]
    stepgraph --> agentcache[(Agent encodings<br/>512 slots × history)]

    mapcache --> decoder["qcnet_decoder<br/>predict the targets"]
    agentcache --> decoder
    decoder --> post["Target frame to map frame,<br/>softmax, score_threshold"]
    post --> out[/PredictedObjects/]
```

In full-window mode, the grid, slot and cache steps are replaced by resampling the whole history window at every
message, and a single graph encodes the agents and the map and decodes the targets.

### Agent histories

Each tracked object keeps a buffer of timestamped observations (position and heading in the map frame). Objects
that disappear are kept for `history_timeout`, so short dropouts are bridged. The ego comes from the odometry: it is
an agent, but never a target.

**Resampling.** Histories are sampled on a grid of `time_step` ending at the message stamp
(`num_historical_steps` steps in full-window mode, one or more new steps in streaming mode). A grid step is:

- **interpolated** linearly (shortest-arc heading) when it lies between two observations at most
  `max_interpolation_gap` apart;
- **copied** from an observation within `interpolation_tolerance`;
- **unobserved** otherwise.

Velocity is the backward finite difference of the sampled positions (the first step of an observed run copies the
next one). A current step that starts a run, such as an object seen for the first time, has neither and takes the
tracker's twist, rotated into the map frame by the tracker's pose orientation. In streaming mode the first step of
every run is encoded this way. The network's valid mask requires both the step and the previous step to be observed.

**Heading.** The network predicts in the frame of each target's current heading, so a heading that flips between
frames would rotate the whole prediction. The heading is resolved from the tracker's orientation availability:

| Orientation availability | Heading used                                                                                                                                                              |
| ------------------------ | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `AVAILABLE`              | The tracker's orientation                                                                                                                                                 |
| `SIGN_UNKNOWN`           | The direction along the tracker's axis closest to the previous heading; reversed only after moving backwards faster than `heading_min_speed` for `heading_flip_hold_time` |
| `UNAVAILABLE`            | The velocity direction when faster than `heading_min_speed`, else the previous heading                                                                                    |

When the heading convention is reversed, the object's buffered headings are reversed too.

### Targets

| Object                                                         | Fed to the network     | Published with paths |
| -------------------------------------------------------------- | ---------------------- | -------------------- |
| Ego                                                            | Yes                    | — (not published)    |
| Label `UNKNOWN`, `HAZARD`, `OVER_DRIVABLE` or `UNDER_DRIVABLE` | Yes, as type `unknown` | No                   |
| Other objects of the current message                           | Yes                    | Yes                  |
| Objects beyond the maximum of `profile.num_agents`             | No (nearest kept)      | No                   |

An object seen for the first time has no valid history yet. Both modes still predict it, from its current pose and
the tracker's velocity, the map and the other agents only. The model was not trained with such targets, so treat those first predictions with
care.

### Map

On map arrival, lanelets are converted once into polygons:

- **Lanes.** Subtypes `road`, `road_shoulder`, `highway`, `play_street`, `bus_lane` and `bicycle_lane`. Both bounds
  are oriented along the driving direction and resampled every `lane_point_spacing`; the centerline is their mean.
  Lanes longer than `max_lane_length` are split into chained pieces.
- **Crosswalks.** Two polygons, one per crossing direction.
- **Topology.** Successors share boundary nodes; neighbors share a boundary linestring.
- **Boundary marks** follow the linestring `type` and `subtype`.

The polygons with a boundary point within the map radius of the ego are selected (the nearest ones up to the maximum
of `profile.num_polygons` if there are more), and their topology is written as a dense edge-type matrix.

### Streaming inference

QCNet's agent encoder is causal in time: each history step attends to the 10 previous steps of the same agent, then
to the map and the other agents at that step. Its map encoding does not depend on the agents. The streaming mode
exploits this by splitting the network into three graphs whose state is kept on the GPU:

| Graph                | Runs                                  | Does                                                          |
| -------------------- | ------------------------------------- | ------------------------------------------------------------- |
| `qcnet_map.onnx`     | When the map region changes           | Encodes the map polygons                                      |
| `qcnet_step.onnx`    | Once per history step (every message) | Encodes the newest step of every agent and updates the caches |
| `qcnet_decoder.onnx` | Every message                         | Predicts the targets from the cached agent and map encodings  |

- **Caches.** Each tracked agent holds a fixed row (slot) of the device caches. A new agent takes the lowest free
  slot; the slot is freed after 50 steps without the agent. The number of slots (512) is fixed by the export. The
  caches take 13 MB; the step graph alternates between two copies.
- **Grid.** Every message is one history step at its stamp. When messages are missing, the skipped steps
  (`time_step` apart, ending at the stamp) are encoded first from the buffered observations. The stream restarts
  after a gap longer than the history window, or when time goes backwards.
- **Final samples.** A step's samples are final once encoded: an object missing from one message stays
  unobserved at that step, whereas the full-window mode would interpolate it from the next observation.
- **Map region.** The polygons within `streaming.map_radius` of the ego are encoded in a frame centered on the ego
  at that time. They are re-encoded once the ego is `streaming.map_update_distance` away from that center, or when
  a new map arrives. A polygon's encoding depends on its neighbors up to 150 m away, so the region should extend
  about 150 m beyond the agents of interest; infrequent re-encoding keeps the results stable.
- **Heading reversal.** An object whose heading convention is reversed restarts its history, since its cached
  encodings used the old heading.

### When nothing is published

An empty `TrackedObjects` message is republished as an empty `PredictedObjects` without running the pipeline.
Nothing is published, and a throttled error is logged, when:

- the ego odometry is not available at the objects' stamp;
- no map has been received;
- no map polygon lies within the map radius of the ego;
- inference fails.

## Inputs / Outputs

### Inputs

| Name                 | Type                                            | Description           |
| -------------------- | ----------------------------------------------- | --------------------- |
| `~/input/objects`    | `autoware_perception_msgs::msg::TrackedObjects` | Tracked objects       |
| `~/input/vector_map` | `autoware_map_msgs::msg::LaneletMapBin`         | Lanelet2 map          |
| `~/input/odometry`   | `nav_msgs::msg::Odometry`                       | Ego odometry (polled) |

### Outputs

| Name               | Type                                              | Description       |
| ------------------ | ------------------------------------------------- | ----------------- |
| `~/output/objects` | `autoware_perception_msgs::msg::PredictedObjects` | Predicted objects |

### Debug Outputs

| Name                         | Type                                                | Description                   |
| ---------------------------- | --------------------------------------------------- | ----------------------------- |
| `~/debug/cyclic_time_ms`     | `autoware_internal_debug_msgs::msg::Float64Stamped` | Time between two callbacks    |
| `~/debug/processing_time_ms` | `autoware_internal_debug_msgs::msg::Float64Stamped` | Processing time of a callback |

## Parameters

### Node parameters

{{ json_to_markdown("perception/autoware_qcnet/schema/qcnet.schema.json") }}

### Model parameters

{{ json_to_markdown("perception/autoware_qcnet/schema/ml_package_qcnet.schema.json") }}

## ML package

### Model files

The launch file looks for the ONNX files in `model_path` (default `~/autoware_data/ml_models/qcnet`):

- streaming mode: `qcnet_map.onnx`, `qcnet_step.onnx` and `qcnet_decoder.onnx`;
- full-window mode: `qcnet.onnx`.

The values that depend on the export (`num_historical_steps`, `num_future_steps`, `num_modes`, `time_step`,
precision and paths) live in `config/ml_package_qcnet.param.yaml`. For a different model, ship a copy of this file
next to it and point `model_param_path` at it. At startup the node checks these values against the model's static
dimensions and refuses to start on a mismatch.

<details>
<summary>Network I/O</summary>

### Network inputs

All tensors have dynamic shapes: $N$ agents, $T$ targets, $M$ polygons and $P$ points per polygon. Positions are
relative to the ego's current position (the network is translation invariant; this keeps `float32` precise).

| Name                      | Shape                   | Description                                           |
| ------------------------- | ----------------------- | ----------------------------------------------------- |
| `agent_position`          | $N \times T_h \times 2$ | History positions                                     |
| `agent_heading`           | $N \times T_h$          | History headings                                      |
| `agent_velocity`          | $N \times T_h \times 2$ | History velocities                                    |
| `agent_valid`             | $N \times T_h$          | Observed at the step and the previous one             |
| `agent_type`              | $N$                     | Agent type index                                      |
| `target_index`            | $T$                     | Rows of the agents to decode                          |
| `polygon_position`        | $M \times 2$            | First centerline point                                |
| `polygon_orientation`     | $M$                     | Direction of the first centerline segment             |
| `polygon_type`            | $M$                     | `VEHICLE`, `BIKE`, `BUS`, `PEDESTRIAN`                |
| `polygon_is_intersection` | $M$                     | `True`, `False`, `None` (crosswalks)                  |
| `polygon_edge_type`       | $M \times M$            | `[dst, src]`: `NONE`, `PRED`, `SUCC`, `LEFT`, `RIGHT` |
| `point_position`          | $M \times P \times 2$   | Start of each boundary / centerline segment           |
| `point_orientation`       | $M \times P$            | Segment direction                                     |
| `point_magnitude`         | $M \times P$            | Segment length                                        |
| `point_type`              | $M \times P$            | Lane mark type (QCNet vocabulary) or `CENTERLINE`     |
| `point_side`              | $M \times P$            | `LEFT`, `RIGHT`, `CENTER`                             |
| `point_valid`             | $M \times P$            | Padding mask                                          |

### Network outputs

| Name           | Shape                            | Description                                                                            |
| -------------- | -------------------------------- | -------------------------------------------------------------------------------------- |
| `trajectories` | $T \times K \times T_f \times 2$ | Positions in each target's frame (origin at its current position, x along its heading) |
| `scores`       | $T \times K$                     | Mode logits; a softmax gives the published confidences                                 |

Each mode becomes a `PredictedPath` of $T_f + 1$ poses (the current pose first) spaced by `time_step`, in the map
frame. Modes below `score_threshold` are dropped. Each pose faces the next waypoint, except in a mode whose
waypoints all stay within `stationary_distance` of the current position: there every pose keeps the current
heading, since a stationary object's waypoints jitter by a few centimetres and the direction between them is
noise.

</details>

### TensorRT engines

The engines are built on the first launch for the optimization profile in `qcnet.param.yaml` and cached next to
each ONNX file; changing the profile rebuilds them. To only build the engines:

```bash
ros2 launch autoware_qcnet qcnet.launch.xml build_only:=true model_path:=~/autoware_data/ml_models/qcnet
```

## Testing

```bash
colcon build --symlink-install --packages-up-to autoware_qcnet
colcon test --packages-select autoware_qcnet --event-handlers console_cohesion+
colcon test-result --all --verbose
```

## Assumptions / Known limits

- **Agent types.** Autoware labels map to the training vocabulary as follows; `UNKNOWN`, `HAZARD`,
  `OVER_DRIVABLE` and `UNDER_DRIVABLE` objects are never predicted, while `ANIMAL` is (as `unknown`).

  | Autoware label            | QCNet type     |
  | ------------------------- | -------------- |
  | `CAR`, `TRUCK`, `TRAILER` | `vehicle`      |
  | `BUS`                     | `bus`          |
  | `PEDESTRIAN`              | `pedestrian`   |
  | `MOTORCYCLE`              | `motorcyclist` |
  | `BICYCLE`                 | `cyclist`      |
  | Others                    | `unknown`      |

- **Precision.** The engines run in FP32 with TensorRT's default TF32 allowed. FP16 is not usable: the Fourier
  features evaluate `cos/sin` of raw distances and lose meters of accuracy.
- **Horizon.** `num_future_steps × time_step` (6 s by default) at `time_step` resolution.
- **Neighbor limits.** The export gathers at most 128 polygons and 128 agents per agent and history step. On scenes
  with more than 128 agents within 50 m, the output can deviate from the original model.
- **Profile.** Each `profile.num_*` is `[min, opt, max]`. Engines with more than 128 agents need `workspace_size` of
  at least 33. Agents beyond the limit are dropped (the nearest to the ego are kept) and a throttled warning is
  logged.
- **Streaming slots.** The number of agent slots is fixed by the export (512); agents beyond it are dropped and
  counted as dropped agents. Each graph has its own TensorRT context and device memory.
- **Streaming map radius.** With a larger `streaming.map_radius`, raise the maximum of `profile.num_polygons` too,
  otherwise only the nearest polygons are encoded.
- **New objects** are predicted from their current pose only until their history fills in.
- **Agent selection (TODO).** Every tracked object is fed to the network, and when there are more than the profile
  maximum only the nearest to the ego are kept. Distance is a poor criterion in the real world: driving past a
  large parking lot fills the agent slots with parked vehicles, while the objects that matter, such as a crossing
  pedestrian further ahead, may be dropped; the parked vehicles also inflate the latency. A selection that
  considers the road context (objects on or near drivable lanes, approaching the ego's route, moving rather than
  parked) should replace the distance cap before this node is used in dense environments.

## References / External Links

[1] Z. Zhou, J. Wang, Y.-H. Li, and Y.-K. Huang, "Query-Centric Trajectory Prediction," CVPR 2023. <!-- cspell:disable-line -->
