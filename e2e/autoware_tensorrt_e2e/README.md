# autoware_tensorrt_e2e

One node that runs end-to-end trajectory planners with TensorRT. The model decides what
the node does: at startup the node reads the engine's input and output manifest, asks the
configured input providers to claim the tensors they can produce, validates every claimed
shape, and refuses to start if any model input is left unclaimed. Deploying another model,
or a re-trained variant of the same one, is a launch argument and a generated
configuration file, never an edit to this package.

The node does not reimplement what Autoware already has. Point clouds are taken and
voxelized the way `autoware_bevfusion` takes and voxelizes them; the map, route, ego and
traffic-light tensors are built by `autoware_diffusion_planner`'s own functions; the
output trajectory, its candidate list and its planning factors are produced by
`autoware_diffusion_planner`'s postprocessing. Where the two reference nodes report
something, this node reports the same thing under the same name.

## Supported models

| Model                            | Launch file                              | Sensing input                                                                                                                     |
| -------------------------------- | ---------------------------------------- | --------------------------------------------------------------------------------------------------------------------------------- |
| **ResWorld** (OnePlanner)        | `e2e_planner_resworld.launch.xml`        | Concatenated point cloud, frozen BEVFusion-L features, 3-frame temporal history                                                   |
| **ResWorld camera** (OnePlanner) | `e2e_planner_resworld_camera.launch.xml` | Five compressed surround cameras, camera BEV graph, 3-frame temporal history; HD map or a navigation map (`context.nav_map.path`) |

```bash
ros2 launch autoware_tensorrt_e2e e2e_planner_resworld.launch.xml
ros2 launch autoware_tensorrt_e2e e2e_planner_resworld_camera.launch.xml
```

In the full stack, autoware_launch.xx1's `planning_setting:=resworld` picks one of the two with `resworld_sensor:=lidar`
(the default) or `camera`. A camera model directory holds `camera_bev.onnx`, `resworld_planner.simplified.onnx`,
`ml_package_resworld_camera.param.yaml` and, for a model without HD map, the `.navmap` file its ml_package names.
[`FIELD_TEST_20261215.md`](FIELD_TEST_20261215.md) is the step-by-step manual for running the released models on the
Japan taxi (download, model switch, build, checks).

The model directory (by default `$HOME/autoware_data/OnePlanner`, one directory of its
own under `~/autoware_data` as every other model package has) holds two graphs and one
configuration file. The files inside it are named by `model_name`, not the directory:

| File                               | Role                                                                                                                                                                                                                                                                                                                                                                          |
| ---------------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `resworld_planner.simplified.onnx` | The planner graph, batch frozen to 1.                                                                                                                                                                                                                                                                                                                                         |
| `bevfusion_lidar_feature.onnx`     | The production BEVFusion lidar branch exported with its `bev_feature` map `[1, 512, 180, 180]` as the output, and the frozen BEVFusion detection head beside it (`bbox_pred`, `score`, `label_pred`; see [Detection head](#detection-head)). Carries the sparse-convolution custom nodes, so its engine needs `autoware_tensorrt_plugins` and an `spconv` build for this GPU. |
| `ml_package_resworld.param.yaml`   | The whole network description, generated from those graphs and the exporter's contract (see [Configuration layout](#configuration-layout)). The copy under `config/` is a reference; the node reads the one beside the artifacts.                                                                                                                                             |

The planner runs in fp32 until OnePlanner ships it typed: its exporter can write a float16
core with a float32 rim into the graph (`--fp16-core`), which this node builds at the speed of
pure fp16 with the trajectory within half a centimetre of fp32 (numbers in `docs/design.md`);
the ml_package file generated for such a graph says `precision: "fp16"`. The extractor runs in
fp16. The ResWorld graph
declares a `turn_indicators` input it never reads (perturbing it changes no output), so its
ml_package file sets `context.turn_indicators.enabled: false` and the node subscribes to
nothing for it.

## Architecture

```
the pacing sensor delivers
  └─ ego frame            odometry, acceleration, ego→map transform
  └─ input providers      each claims tensors by name, fills them per tick
  │    camera             images + intrinsics + extrinsics (from TF)
  │    lidar              raw points, for a model that voxelizes internally
  │    bev_feature        frozen BEVFusion-L features, temporal history, SE(2)-warped
  │    context            the diffusion planner's ego / map / route / traffic-light tensors
  └─ inference            one TensorRT engine, built in-node with TrtCommon
  └─ postprocess          diffusion planner's trajectory conversion, the model's horizon at 0.1 s
  └─ publish              Trajectory, CandidateTrajectories, planning factors, diagnostics
```

Sensor providers are looked up in a registry by the names in `sensor_inputs`; each provider
registers itself from its own source file, so a model line adds a provider by adding a file,
and the node is identical on every branch that carries it.

## Sensor prototypes

| Prototype           | Launch file                               | Sensing input                                                                 |
| ------------------- | ----------------------------------------- | ----------------------------------------------------------------------------- |
| Front camera        | `e2e_planner_front_camera.launch.xml`     | `CAM_FRONT_WIDE`                                                              |
| Surround cameras    | `e2e_planner_surround_cameras.launch.xml` | Front wide plus four corner wide cameras                                      |
| LiDAR, raw points   | `e2e_planner_lidar.launch.xml`            | `/sensing/lidar/concatenated/pointcloud`, for a model that voxelizes in-graph |
| LiDAR, BEV features | `e2e_planner_resworld.launch.xml`         | Concatenated point cloud, temporal BEV feature history                        |

Add `build_only:=true` to any launch to build the TensorRT engines and exit.

## Model contract

The node accepts any single ONNX graph whose inputs are covered by the enabled providers,
matched by tensor name and validated by shape at startup, and whose primary output is an
ego trajectory tensor.

**Output.** `[B, A, T, 4]` (agent 0 is the ego, the rest are neighbour predictions) or
`[B, T, 4]` (ego only): `(x, y, cos yaw, sin yaw)` per 0.1 s step, in the ego frame. `T`
is validated against `postprocess.horizon_seconds` (the ml_package file states it: 40 steps for a 4 s model, 60 for a 6 s one).
The tensor name is `postprocess.prediction_tensor`; further ego-only trajectory outputs
listed in `postprocess.extra_trajectory_tensors` are published as extra candidates.

**Claimable inputs.**

| Provider    | Tensor (default name)                                 | Shape                              | Built by                                                                                                                                                         |
| ----------- | ----------------------------------------------------- | ---------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| camera      | `camera_images`                                       | `[1, N, 3, H, W]`                  | this package, normalized RGB, `H` and `W` from the engine                                                                                                        |
| camera      | `camera_intrinsics`                                   | `[1, N, 3, 3]`                     | rescaled to the model resolution                                                                                                                                 |
| camera      | `camera2ego`                                          | `[1, N, 4, 4]`                     | TF, camera frame to `base_link`; the node listens to `/tf` only when a provider declares it uses TF, so a model line without cameras has no TF subscription      |
| lidar       | `points`                                              | `[1, P, D]`                        | `D` in 3 to 5, padded or truncated to `P`                                                                                                                        |
| lidar       | `num_points`                                          | `[1, 1]`                           | valid point count                                                                                                                                                |
| bev_feature | `bev_feature_history`                                 | `[1, K, C, H, W]`                  | `autoware_bevfusion` voxelizer, the frozen extractor engine, this package's temporal cache and SE(2) warp                                                        |
| context     | `ego_current_state`                                   | `[1, 10]`                          | `autoware_diffusion_planner`                                                                                                                                     |
| context     | `ego_agent_past`                                      | `[1, T, 4]`                        | `autoware_diffusion_planner`                                                                                                                                     |
| context     | `lanes`, `lanes_speed_limit`, `lanes_has_speed_limit` | `[1, S, 20, 33]`, `[1, S, 1]`      | `autoware_diffusion_planner`; traffic-light state in channels 8 to 12                                                                                            |
| context     | `route_lanes` and its two speed-limit tensors         | as above                           | `autoware_diffusion_planner`                                                                                                                                     |
| context     | `lanes_on_route`                                      | `[1, S, 2]`                        | per lane slot: on-route flag and position along the route (0 first, 1 last); an index match between the lane and route selections, OnePlanner's `lanes_on_route` |
| context     | `lane_signals`, `route_signals`                       | `[1, rows, steps, 5]`              | every lane / route row's traffic-light one-hot over the last seconds, oldest first; kept per tick by `context.signal_history.*` (the contract's `signal_history`)  |
| context     | `ego_curvature_bias`                                  | `[1, 1]`                           | the steering sensor's curvature bias, low-passed once per planning tick by `context.curvature_bias.*` (the contract's `curvature_bias`)                          |
| planning    | `sensor_latency`                                      | `[1, 1]`                           | seconds from the cloud stamp to planning time; only under `planning_time: planning_time`                                                                         |
| context     | `polygons`, `line_strings`                            | `[1, 10, 40, 3]`, `[1, 60, 20, 4]` | `autoware_diffusion_planner`                                                                                                                                     |
| context     | `goal_pose`, `ego_shape`                              | `[1, 4]`, `[1, 3]`                 | route goal in the ego frame; vehicle info                                                                                                                        |
| context     | `turn_indicators`                                     | `[1, T]`                           | report history, or a constant when disabled                                                                                                                      |
| context     | `static_objects`                                      | any                                | zero-filled, as in `autoware_diffusion_planner`                                                                                                                  |

Only the context tensors named in the engine manifest are produced, and only the
subscriptions they need are created. A model input that no provider can produce is a
startup error naming the tensor.

## Interface

### Inputs

| Topic                           | Type                                                                                                                                                                    | Used by                                                                           |
| ------------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------- | --------------------------------------------------------------------------------- |
| `~/input/odometry`              | `nav_msgs/msg/Odometry`                                                                                                                                                 | always                                                                            |
| `~/input/acceleration`          | `geometry_msgs/msg/AccelWithCovarianceStamped`                                                                                                                          | `ego_current_state`                                                               |
| `~/input/camera{i}/image`       | `sensor_msgs/msg/Image`, raw or compressed                                                                                                                              | camera provider                                                                   |
| `~/input/camera{i}/camera_info` | `sensor_msgs/msg/CameraInfo`                                                                                                                                            | `camera_intrinsics`                                                               |
| `~/input/pointcloud`            | `sensor_msgs/msg/PointCloud2` through `cuda_blackboard`: a GPU-resident cloud is negotiated on `~/input/pointcloud/cuda`, a plain publisher is accepted as the fallback | lidar providers, as `autoware_bevfusion`                                          |
| `~/input/traffic_signals`       | `autoware_perception_msgs/msg/TrafficLightGroupArray`                                                                                                                   | `lanes`, `route_lanes`                                                            |
| `~/input/route`                 | `autoware_planning_msgs/msg/LaneletRoute`                                                                                                                               | `route_lanes`, `goal_pose`                                                        |
| `~/input/vector_map`            | `autoware_map_msgs/msg/LaneletMapBin`                                                                                                                                   | map tensors                                                                       |
| `~/input/turn_indicators`       | `autoware_vehicle_msgs/msg/TurnIndicatorsReport`                                                                                                                        | `turn_indicators`; not subscribed when `context.turn_indicators.enabled` is false |

A missing input stops planning for that tick with a throttled warning and a `WARN`
diagnostic naming the input. It is never an error and never fatal: at start-up this node
is regularly running before the publishers it reads, and none of them has to exist for the
node to load. The one exception mirrors `autoware_diffusion_planner`: a missing
traffic-signal message leaves lanes marked as having no signal.

Every subscription exists from the moment the node is constructed, before either engine is
built, and stays for the life of the node: the sensor subscription as `autoware_bevfusion`
creates its own, the context subscriptions as `autoware_diffusion_planner` declares them --
the same topics, the same QoS, polling for everything but the map, and the same set whether
or not the model turns out to claim the tensor behind one (turn indicators are the one
exception, gated by `context.turn_indicators.enabled`). `ros2 node info` on a healthy node
therefore lists the whole set, and every `inference_status` -- the per-tick one and the 1 Hz
one published while nothing ticks -- carries `<provider>.received`, the number of messages the
sensor subscription has actually delivered, so a subscription that receives nothing and a node
that receives and does nothing are told apart on `/diagnostics`.

The node is composed without `use_intra_process_comms`, exactly as `autoware_bevfusion` is.
The zero-copy point cloud handover does not need the node-wide flag -- `cuda_blackboard`
enables intra-process on its own two subscriptions explicitly and the publisher counts
exactly those -- and the flag is incompatible with everything latched: rclcpp refuses
intra-process for any non-volatile publisher or subscription, `cuda_blackboard`'s own
supported-types publisher is one, and so are the route and the map. With the flag on, the
node came up in the container with no cloud subscription at all and reported it only on
`/diagnostics`; that was the vehicle failure of 2026-09-14.

### Outputs

| Topic                                                                                                                       | Type                                                        | Content                                                                                                              |
| --------------------------------------------------------------------------------------------------------------------------- | ----------------------------------------------------------- | -------------------------------------------------------------------------------------------------------------------- |
| `~/output/trajectory`                                                                                                       | `autoware_planning_msgs/msg/Trajectory`                     | Ego trajectory in `map`, one point per 0.1 s of the model's horizon, stamped with the odometry it was planned from                           |
| `~/output/trajectories`                                                                                                     | `autoware_internal_planning_msgs/msg/CandidateTrajectories` | One candidate per batch and per extra trajectory tensor, with `GeneratorInfo`                                        |
| `~/output/turn_indicators` | `autoware_vehicle_msgs/msg/TurnIndicatorsCommand` | When the model has a `postprocess.turn_indicator.tensor` output: DISABLE / ENABLE_LEFT / ENABLE_RIGHT from its `[B, 3]` logits, held steady by `min_probability`, `confirm_cycles` and `hold_s` (the head is stateless, so the node owns the state); stamped with the odometry the plan started from |
| `~/output/detected_objects`                                                                                                 | `autoware_perception_msgs/msg/DetectedObjects`              | The extractor graph's detection head, when the model carries one; one message per LiDAR frame, in that cloud's frame |
| `/planning/planning_factors/tensorrt_e2e`                                                                                   | `autoware_internal_planning_msgs/msg/PlanningFactorArray`   | Stop and slow-down factors read off the trajectory, as `autoware_diffusion_planner` reports them                     |
| `~/debug/processing_time_ms`                                                                                                | `autoware_internal_debug_msgs/msg/Float64Stamped`           | Per-tick processing time                                                                                             |
| `~/debug/cyclic_time_ms`, `~/debug/pipeline_latency_ms`, `~/debug/processing_time/{total,collect,inference,postprocess}_ms` | `autoware_internal_debug_msgs/msg/Float64Stamped`           | The `autoware_bevfusion` debug set                                                                                   |
| `~/debug/processing_time/collect/<provider>_ms`                                                                             | `autoware_internal_debug_msgs/msg/Float64Stamped`           | Each provider's share of `collect_ms` (`context`, `bev_feature`, ...)                                                |
| `~/debug/processing_time/finish_ms`                                                                                         | `autoware_internal_debug_msgs/msg/Float64Stamped`           | Provider work done after the trajectory is out (`finish_tick()`); not part of `total_ms`                             |
| `/diagnostics`                                                                                                              |                                                             | `inference_status`                                                                                                   |

While the pacing sensor has not delivered for `input_timeout_seconds` (default 1.0, and so
for the whole of start-up before the LiDAR pipeline is up), a 1 Hz timer reports the wait on
`inference_status` as a `WARN` naming the provider it is waiting for. It never plans; it
exists so that "waiting" and "dead" do not look the same from outside, and so a start-up
failure keeps being reported instead of being said once and going stale in the aggregator.

The `inference_status` diagnostic carries the readiness state, the reason a tick was skipped,
a `WARN` when processing exceeded the planning period, and the keys the reference nodes
publish: `is_num_voxels_within_range` from `autoware_bevfusion`, and `valid_lane_count`,
`valid_route_count`, `valid_polygon_count`, `valid_line_string_count`,
`valid_neighbor_count` from `autoware_diffusion_planner`, each counted the same way.

### Trajectory semantics

Every field of the output is derived by `autoware_diffusion_planner`'s
`create_ego_trajectory`, so a consumer sees the same message shape from either planner:
velocity is the chord length between consecutive points over 0.1 s, seeded from the
current ego position; it is smoothed with a trailing window of `velocity_smoothing_window`
points; a drop below `stopping_threshold` while the ego is moving latches a stop, after
which velocity is zero and the pose is held; acceleration is the forward difference of the
smoothed velocity; a point at t = 0 is prepended at the ego's base_link pose (position and
heading) at the trajectory stamp, carrying the first plan point's velocity and acceleration,
and the model's steps follow at 0.1 s, 0.2 s, ...; `z`
is the ego's current `z`; lateral velocity and heading rate are left at zero. The only
difference from `autoware_diffusion_planner` is the horizon, the model's own (4 s or 6 s) instead of 8 s.

## Operation

The node runs when the sensor the model waits on delivers: the provider reading it says so
and drives the pass, as `autoware_bevfusion` does with the same cloud. There is no timer and
no second way to plan -- a tick firing between sweeps would plan on the previous one and
publish a trajectory indistinguishable from a fresh one.

Nothing that can be reported at runtime is raised out of the constructor. The deployed
configuration composes this node into `/pointcloud_container` next to the CUDA sensing
stack, and a component constructor that throws is not loaded at all: the operator gets
launch_ros's `Component constructor threw an exception` and a node that is simply absent,
while the real reason -- a model that failed to build, a missing artifact, an ml_package
that does not match the graph -- stays buried in the container's log. Instead the node
loads, disables inference, and reports that reason on `inference_status` once a second for
as long as it holds. A model that consumes no sensor (nothing would ever trigger planning)
is reported the same way. The same rule covers the subscription callbacks: an exception
escaping one of those does not fail the node, it terminates the process -- which here is
the vehicle's whole CUDA sensing stack -- so the BEV extraction and the vector-map parse
catch, and the extraction is rethrown inside the tick, which already catches, latches
`ERROR` and stops planning with the container still standing.

Each sensor input has a staleness bound (`*.max_delay_ms`), measured
against the node clock, so a run on recorded data has to put the node on the same clock as
the recording -- `use_sim_time` is not declared here, the way it is not declared by any
other planning node; whatever assembles the run sets it. Left unset against a bag, every
input is measured against wall time, every frame is rejected as stale, and the node
publishes nothing while looking healthy. Processing time is
published per stage, and a pass taking longer than the interval the sensor actually
delivered raises a `WARN` diagnostic
(`Processing time exceeded the planning period`). Model and preprocessing must fit the
100 ms budget on the target hardware.

TensorRT engines are built in-node by `TrtCommon` and cached beside the ONNX files. The
extractor's is `bevfusion_lidar_feature.trt.engine`, not `.engine`: `TrtCommon` writes its
layer dump beside the engine with `.json`, and `bevfusion_lidar_feature.json` is the exporter's
metadata when a package carries it. Both
engines are built with the `trt_workspace_mib` workspace (default 4 GiB), an upper bound on the
builder's scratch rather than an allocation; raise it only for a graph whose build reports
insufficient workspace.

## Detection head

The ResWorld extractor graph is the production BEVFusion-L lidar branch, and it is exported
with that model's detection head attached: the same engine pass that produces the BEV
feature map the planner consumes also produces the boxes BEVFusion itself would publish.
The graph stops where AWML's released `bevfusion_lidar.onnx` stops — undecoded proposals
(`bbox_pred [10, P]`, `score [P]`, `label_pred [P]`) — because `autoware_bevfusion` decodes
and suppresses on the C++ side. This node does the same, in that node's order: one fused
kernel on the device (TransFusion bbox coder, per-class yaw-norm gate, the calibrated
per-(distance band, class) score thresholds, compaction of the survivors), then on the host
circle NMS, `box3DToDetectedObject`, BEV-IoU NMS and the optional area-based class remapper.

The result is published on `~/output/detected_objects` once per LiDAR frame, in that
cloud's frame. **Nothing in the planner path reads it.** The model's view of other agents is
the BEV feature map itself, which the same engine pass already produced; the head is an
auxiliary output that costs one decode and changes no trajectory.

Two things differ from a plain `autoware_bevfusion` deployment, both because the head's
config says so:

- **Calibrated score thresholds, per class and distance.** Every package carries the head's
  calibration from its perception release (`bevfusion_lidar.param.yaml`,
  `detection_score_thresholds`), and the node refuses a package without it. The box
  centre's radial distance picks the first band whose upper limit exceeds it, a box beyond
  the last band is dropped, and the box is kept when its score reaches the band's threshold
  for its class -- `autoware_bevfusion`'s rule, with its float arithmetic (squared limits,
  a threshold outside [0, 1) read as 0). The ml_package file holds the table distance-major:

  ```yaml
  distance_bin_upper_limits: [50.0, 90.0, 121.0, 200.0]
  score_thresholds: [  # one row per band, one column per head class
    0.194733, 0.167118, ...,  # [0, 50) m
    ...
  ]
  ```

  `make_ml_package_param.py --detection-thresholds` writes it (release_resworld.py takes the
  file from the backbone directory, beside the checkpoint it was calibrated for).
- **Where each step runs.** The `PostprocessCuda` in this workspace predates the calibrated
  thresholds and allocates device memory every frame, so the decode is this package's own
  kernel (`detection_decode_kernel.cu`): `autoware_bevfusion`'s current decode arithmetic,
  with the survivors compacted on the device and brought back in one copy and one wait.
  Circle NMS (class-agnostic, 0.5 m) then runs on the host, over score-descending boxes in
  that node's order (score, then proposal index, as its stable radix sort leaves them): the
  survivors number tens, where a device NMS costs a launch, a mask copy and a host pass
  anyway. The thresholds come before circle NMS, as in `autoware_bevfusion`: a box its own
  threshold rejects never suppresses a neighbour.
- **Classes Autoware has no label for.** The gen2 head predicts seven classes; the last two
  (`traffic_cone`, `barrier`) have no `ObjectClassification` counterpart, so the generated
  ml_package file writes those slots as `UNKNOWN`:

  ```yaml
  class_names: ["CAR", "TRUCK", "BUS", "BICYCLE", "PEDESTRIAN", "UNKNOWN", "UNKNOWN"]
  ```

  `getSemanticType` would fold an unrecognised name to `UNKNOWN` anyway; naming it in the
  deployed file makes the configuration state what is actually published.

The head's `nms_clusters` (per-cluster IoU thresholds and `post_max_size` caps) are **not**
applied cluster-wise: `autoware_bevfusion` does not implement cluster NMS for its own
released model either, and this node follows that node rather than inventing a second
behaviour. The single `circle_nms_dist_threshold` / `iou_nms_threshold` pair is used
instead, with `autoware_bevfusion`'s values.

A model whose extractor graph predates the head needs no configuration:
`bev_feature.detection.enabled` defaults to false, and the provider behaves exactly as
before. Enabled against a graph that has no head, the node warns at startup and publishes
nothing rather than looking like a dead detector.

## Configuration layout

Parameters are split the way `autoware_bevfusion` splits them, so that deploying a model
never edits this package:

| File                            | Lives in                                   | Holds                                                                                                                                                                                |
| ------------------------------- | ------------------------------------------ | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| `config/e2e_planner.param.yaml` | the package                                | Deployment defaults, model-agnostic: artifact paths (from launch arguments), TensorRT workspace, planning rate, staleness bounds, context, postprocess and planning-factor behaviour |
| `ml_package_<model>.param.yaml` | the model directory, beside the ONNX files | The network: which providers it needs, tensor names, voxelization geometry, temporal contract, horizon, validated precision, and which declared inputs it actually reads             |

The launch loads the package defaults first and the ml_package second, so the model's
values win. Fields that describe the network are declared without defaults, as
`autoware_bevfusion` declares its ml_package fields: a model directory that lacks one fails
at startup instead of running with another network's geometry.

```bash
ros2 launch autoware_tensorrt_e2e <launch file> \
  data_path:=$HOME/autoware_data/OnePlanner model_name:=<model>
```

One file describes the network, and the node reads no other. Everything the runtime needs
about a model is in its ml_package file: which providers it needs, its tensor names, its
voxelization geometry, its history length and cadence, its horizon and its validated
precision. A graph can also carry its precision itself: when the exporter has written a
float16 core with a float32 rim into the ONNX, `precision: "fp16"` makes the node pin every
layer to its tensor type and the builder obey it, so the engine runs exactly the split the
exporter validated rather than whatever the FP16 flag would pick.

This package does not produce that file, or the graphs beside it. It receives artifacts
that are already prepared and runs them; exporting a checkpoint, freezing the graph's batch
dimension and generating the ml_package file are steps of the model's own repository, which
is the only place that knows the checkpoint, the training cadence and the tensor semantics.
For ResWorld that is [OnePlanner](https://github.com/tier4/OnePlanner)
(`projects/resworld/scripts/`). The file is generated from the artifacts, never
hand-written, so a new checkpoint cannot disagree with a stale configuration.

Every parameter is described in `schema/tensorrt_e2e.schema.json`.

## Visualization

This package starts no RViz and ships no layout, the way `autoware_diffusion_planner`
does not: what a window should show belongs to the stack that assembles the run, not to
one node inside it.

Autoware's standard layout draws `/planning/trajectory`, so a run that wants to see this
node's output there remaps it:

```bash
ros2 launch autoware_tensorrt_e2e <launch file> \
  output_trajectory:=/planning/trajectory
```

Nothing here draws the ego either. `/robot_description` comes from the vehicle launch in a
full stack, and from whatever assembles the run otherwise, the same way the window itself
does.

## Extending

- **Another checkpoint of a supported model.** Point `model_name` or `model_path` at the new
  artifacts and regenerate their ml_package file. No code change.
- **Another sensing modality.** Implement `InputProviderInterface` (`claim_inputs`,
  `collect`, and optionally `add_diagnostics` and `latest_input_stamp`) in its own source
  file, register it with `TENSORRT_E2E_REGISTER_INPUT_PROVIDER("<name>", factory)`, and name
  it in `sensor_inputs`. The node is not edited.
- **Another context feature.** Extend `ContextInputProvider` with the new claim; keep it
  optional, driven by the engine manifest.

## Reference nodes

| Package                                                                             | What this node takes from it                                                                                                                                                            |
| ----------------------------------------------------------------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| [`autoware_bevfusion`](../../perception/autoware_bevfusion/README.md)               | `cuda_blackboard` point cloud input, `PreprocessCuda` voxelization, the engine build through `TrtCommon`, the ml_package convention, the debug topic set and the voxel-range diagnostic |
| [`autoware_diffusion_planner`](../../planning/autoware_diffusion_planner/README.md) | Every context tensor, the trajectory conversion, candidate trajectories, planning factors and the valid-count diagnostics                                                               |
| [`autoware_tensorrt_vad`](../autoware_tensorrt_vad/README.md)                       | Camera synchronization and the separation of ROS and CUDA domains                                                                                                                       |
