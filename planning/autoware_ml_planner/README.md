# Autoware ML Planner

## Overview

The **Autoware ML Planner** is a trajectory generation module for autonomous vehicles, designed to work within the [Autoware](https://autoware.org/) ecosystem. It leverages the [ML Planner](https://github.com/ZhengYinan-AIR/Diffusion-Planner) model, as described in the paper ["Diffusion-Based Planning for Autonomous Driving with Flexible Guidance"](https://arxiv.org/abs/2501.15564) by Zheng et al. <!-- cSpell:ignore Zheng -->

This planner generates smooth, feasible, and safe trajectories by considering:

- Dynamic and static obstacles
- Vehicle kinematics
- User-defined constraints
- Lanelet2 map context
- Traffic signals and speed limits

It is implemented as a ROS 2 component node, making it easy to integrate into Autoware-based stacks. The node is aimed at working within the proposed [Autoware new planning framework](https://github.com/tier4/new_planning_framework).

---

## How to use

### (1) Prerequisites

Make sure that `model.base_model_directory` in `planning/autoware_ml_planner/config/ml_planner.param.yaml` points to the correct model version. The ONNX file is resolved as `base_model_directory / onnx_model_filename`. ml_planner does not ship an args JSON.

```bash
$ ls ~/autoware_data/ml_models/ml_planner/v6.0/
metadata.json ml_planner.onnx
```

This can be downloaded by following [Download artifacts](https://github.com/autowarefoundation/autoware/blob/main/ansible/roles/artifacts/README.md#download-artifacts).

### (2) Launch the planning simulator

Pass `planning_setting:=ml_planner` to switch the planning stack from the rule-based scenario planner to the ML planner. This argument automatically swaps the trajectory generator, the planning validator input topic, and the diagnostics graph, so no additional launch-file edits are required.

```bash
ros2 launch autoware_launch planning_simulator.launch.xml \
  map_path:=/path/to/your/map \
  vehicle_model:=sample_vehicle \
  sensor_model:=sample_sensor_kit \
  planning_setting:=ml_planner
```

## Features

- **Diffusion-based trajectory generation** for flexible and robust planning

  [![Diffusion-Based trajectory generation](media/ml_planner.gif)](media/ml_planner.gif)

- **Integration with Lanelet2 maps** for lane-level context

  [![Lanelet Map Integration](media/lanelet_map_integration.png)](media/lanelet_map_integration.png)

- **Dynamic and static obstacle handling** using perception inputs

  [![Static Agent Reaction](media/ml_planner_reacts_to_bus.gif)](media/ml_planner_reacts_to_bus.gif)

  [![ML Planner](media/reaction_to_other_agents.gif)](media/reaction_to_other_agents.gif)

- **Traffic signal and speed limit awareness**

  [![Traffic Light Support](media/traffic_light_support.gif)](media/traffic_light_support.gif)

- **ONNX Runtime** inference for fast neural network execution
- **ROS 2 publishers** for planned trajectories, predicted objects, and debug markers

---

## Trajectory optimization

The raw model output is a noisy, position-only 80-point sequence (x, y, cos(yaw), sin(yaw) at t = 0.1 .. 8.0 s) that does not necessarily start at base_link. When `trajectory_optimization.enable` is true, an [acados](https://docs.acados.org/)-based OCP refines it before publishing:

- **Model**: kinematic bicycle — states (x, y, yaw, v, delta, acceleration), inputs (jerk, steering rate). Jerk is the minimized longitudinal input so acceleration cannot jump between cycles
- **Horizon**: N = 80, dt = 0.1 s (aligned 1:1 with the model output)
- **Cost**: tracks the raw positions (and weakly heading), penalizes velocity, steering-angle, and acceleration magnitude relative to zero, and regularizes jerk and steering rate for smoothness. The position error is split along the reference heading — longitudinal (schedule/velocity-profile freedom) and lateral (path deviation) errors are weighted separately via a per-stage rotated 2x2 weight block. No velocity or steering reference is fabricated from the model output
- **Constraints**: initial state fixed to the current ego state (base_link pose, odometry velocity, measured steering angle, measured longitudinal acceleration), velocity/steering/acceleration state bounds, jerk and steering-rate input bounds, soft lateral acceleration bound
- **Goal terminal penalty**: once the predicted endpoint enters `goal.snap_distance_m`, additional longitudinal, lateral, yaw, and zero-velocity terminal weights are latched until the route goal position changes, or until ego-to-goal exceeds `unlatch_horizon_s * max(|current_speed|, unlatch_min_speed_mps)` (set `unlatch_horizon_s <= 0` to disable). A route-goal change still clears the previous-cycle solutions. Far-away unlatch drops the terminal snap only, so temporal consistency is not reset; the temporal term itself is skipped for that one cycle while the latch flag changes, so a latched terminal does not keep pulling after a drive-away.
- **Output**: 80 points (t = 0.1 .. 8.0 s, same timing convention as the raw output) that are dynamically consistent with the current ego state, with velocity, acceleration, steering angle, and heading rate profiles

The OCP is defined in `scripts/generate_solver.py` (vehicle model in `scripts/vehicle_model.py`); the C code is generated at build time into the build tree. Cost weights and constraint bounds are injected at node startup from ROS parameters, so tuning does not require rebuilding. Building requires acados at `ACADOS_SOURCE_DIR` (default `/opt/acados`) with its Python venv; without it the package builds with optimization support disabled.

`scripts/run_optimizer_offline.py` solves the same OCP offline against a recorded or synthetic reference and plots the result for tuning:

```bash
cd scripts
/opt/acados/.venv/bin/python3 run_optimizer_offline.py --output result.png
```

Debug topics (published while the optimizer runs): `~/debug/optimization/raw_trajectory` (raw model output), `~/debug/optimization/solver_status`, `~/debug/optimization/solve_time_ms`. On solver failure the raw trajectory is published unchanged.

The trajectory is created with a naive velocity profile derived from the predicted poses (as in `autoware_diffusion_planner`): the speed of each point is its distance to the previous point divided by the time step, with the current ego position as the predecessor of the first point, and the acceleration is the forward difference of that speed profile, with 0 on the last point. The heading rate and steering angle stay at zero, since the model predicts poses only. That profile is what gets published when `trajectory_optimization.enable` is false (or the build has no acados support); when the optimization runs, it replaces all of these with values consistent with the vehicle model.

### Road border avoidance

When `road_border_avoidance.enable` is true, the raw model output is checked against the road borders of the lanelet map before being handed to the trajectory optimization. Points before `start_time_s` are left unchanged. For every point at or after that time, the ego footprint, inflated by `footprint_margin_m`, is placed at the point's pose and tested for overlap with the road border line strings (boost::geometry). Overlapping points are shifted perpendicular to their heading, away from the nearest border: up to three `shift_step_m` probes, then bisection to `max_lateral_shift_m` (linear fallback if the cap still collides). If the cap is reached the shift is kept as best effort and a warning is logged. With `propagate_shift` enabled (default) the offset is carried over to all subsequent points along each point's own lateral direction, so the path stays shifted after passing the border instead of snapping back to the raw output. Yaw and all other fields stay untouched. To handle grade-separated roads (overpasses / underpasses), only road borders within 2.5 m of the reference height are checked; the reference height starts at the ego height and follows the nearest same-height border along the trajectory, so slopes are also handled. Debug topics: `~/debug/road_border_avoidance/adjusted_trajectory` (the shifted reference) and `~/debug/road_border_avoidance/shifted_point_count`.

### Stop point fixing

When `stop_point_fixing.enable` is true, the optimized trajectory is post-processed so that a stopping maneuver ends in a clean stop. The first point at or below `velocity_threshold_mps` after at least `min_deceleration_duration_sec` of continuous deceleration becomes the stop point. A non-decelerating point resets the measured duration. The stop point and all subsequent points are fixed to its pose with zero velocity, acceleration, and heading rate. The trajectory before the fixing is published on `~/debug/stop_point_fixing/unfixed_trajectory`. This prevents the small residual velocities of the optimized solution from making the vehicle creep past the intended stop point.

### Virtual pose

When `virtual_pose.enable` is true and Autoware drives the vehicle (control mode AUTONOMOUS), the model plans from the point of its last published trajectory closest to the vehicle (the virtual pose) instead of the measured pose, as if that trajectory had been followed exactly; the controller alone corrects the vehicle's deviation from it. The closest point is searched on a cubic spline through the published trajectory, preceded by earlier virtual poses, and the heading is the mean spline tangent around it. The model's ego history is made of the virtual poses of earlier cycles, and road border avoidance and the trajectory optimization start from the virtual pose with the measured speed and steering, and the planned steering stays `trajectory_optimization.steering_angle_margin_rad` inside the vehicle's `max_steer_angle`, leaving the controller steering to bring the vehicle back onto the plan. The virtual pose is reset onto the vehicle when the vehicle is farther than `max_longitudinal_error_m` / `max_lateral_error_m` from it along / across its heading, or the headings differ by more than `max_yaw_error_deg`; the history then restarts from the measured poses and the optimizer drops its previous solutions. At standstill (below `hold_max_speed_mps`) the virtual pose is held until the vehicle has moved `hold_position_tolerance_m` or turned `hold_yaw_tolerance_deg`. Debug topics: `~/debug/virtual_pose/pose` and `~/debug/virtual_pose/vehicle_marker` (the vehicle body, red at the virtual pose, yellow on the vehicle while Autoware does not drive; drawn with the `base_link` mesh of the vehicle description, or as a box of the vehicle size until that is received).

---

## Parameters

{{ json_to_markdown("planning/autoware_ml_planner/schema/ml_planner.schema.json") }}

Parameters can be set via YAML (see `config/ml_planner.param.yaml`).

---

## Inputs

| Topic                       | Message Type                                        | Description                                                                                                            |
| --------------------------- | --------------------------------------------------- | ---------------------------------------------------------------------------------------------------------------------- |
| `~/input/odometry`          | nav_msgs/msg/Odometry                               | Ego vehicle odometry                                                                                                   |
| `~/input/tracked_objects`   | autoware_perception_msgs/msg/TrackedObjects         | Detected dynamic objects                                                                                               |
| `~/input/traffic_signals`   | autoware_perception_msgs/msg/TrafficLightGroupArray | Traffic light states                                                                                                   |
| `~/input/vector_map`        | autoware_map_msgs/msg/LaneletMapBin                 | Lanelet2 map                                                                                                           |
| `~/input/route`             | autoware_planning_msgs/msg/LaneletRoute             | Route information                                                                                                      |
| `~/input/turn_indicators`   | autoware_vehicle_msgs/msg/TurnIndicatorsReport      | Turn indicator information                                                                                             |
| `~/input/steering_status`   | autoware_vehicle_msgs/msg/SteeringReport            | Measured steering angle (ego history preprocessing and trajectory optimization; major version 6 models do not read it) |
| `~/input/control_mode`      | autoware_vehicle_msgs/msg/ControlModeReport         | Vehicle control mode (the virtual pose applies in AUTONOMOUS)                                                          |
| `~/input/robot_description` | std_msgs/msg/String                                 | Vehicle URDF (body mesh of the virtual pose vehicle marker)                                                            |

## Services

| Service           | Type                 | Description                                                                                                                                                                                                                                                  |
| ----------------- | -------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| `~/service/start` | std_srvs/srv/SetBool | While enabled (`data: true`), every ego velocity entry of the model input (`ego_agent_past`) is overwritten with 1 m/s, making the model plan as if the vehicle were already moving (useful to trigger a start from standstill). Disable with `data: false`. |

## Outputs

| Topic                           | Message Type                                              | Description                                                |
| ------------------------------- | --------------------------------------------------------- | ---------------------------------------------------------- |
| `~/output/trajectory`           | autoware_planning_msgs/msg/Trajectory                     | Planned trajectory for the ego vehicle                     |
| `~/output/trajectories`         | autoware_internal_planning_msgs/msg/CandidateTrajectories | Multiple candidate trajectories                            |
| `~/output/predicted_objects`    | autoware_perception_msgs/msg/PredictedObjects             | Predicted future states of dynamic objects                 |
| `~/output/turn_indicators`      | autoware_vehicle_msgs/msg/TurnIndicatorsCommand           | Planned turn indicator command                             |
| `~/output/debug/traffic_signal` | autoware_perception_msgs/msg/TrafficLightGroup            | First traffic light on route (ego forward) for RViz/ad_api |
| `~/debug/lane_marker`           | visualization_msgs/msg/MarkerArray                        | Lane debug markers                                         |
| `~/debug/route_marker`          | visualization_msgs/msg/MarkerArray                        | Route debug markers                                        |

---

## Testing

Unit tests are provided and can be run with:

```bash
colcon test --packages-select autoware_ml_planner
colcon test-result --all
```

---

## ONNX Model and Versioning

The ML Planner relies on an ONNX model for inference.

The sampler model consumes the `turn_indicators` history tensor and returns both `trajectory`
and `turn_indicator_logits`. The three logit classes are DISABLE, ENABLE_LEFT, and ENABLE_RIGHT.
To ensure compatibility between models and the ROS 2 node implementation, the model versioning scheme follows **major** and **minor** numbers.

A `metadata.json` must be placed in the same directory as the ONNX model:

```json
{
  "major_version": 6,
  "onnx_sha256": "<sha256sum of the ONNX model>"
}
```

Other fields may be added freely; they are not interpreted by the node, but the whole file is printed to the log.
On load, the node:

1. checks that `onnx_sha256` matches the SHA-256 of the ONNX file (`sha256sum <onnx_model_filename>`),
2. prints the contents of `metadata.json` to the log,
3. checks that `major_version` equals `ML_PLANNER_WEIGHT_MAJOR_VERSION` in `CMakeLists.txt`.

If any check fails, the model is not loaded and inference is disabled.

Each `lanes` point holds the left and right boundary points (4 values), without the centerline. Models that read the centerline and the boundary offsets (6 values) do not match this input.

The route is given as `route_waypoints` (1 x 25 x 4): x, y, cos, sin of the route direction at points 5 m apart along the centerlines of the route lanelets, starting at the ego's projection on the route, with points beyond the end of the route set to zero. It replaces `route_lanes`, `route_lane_types`, `route_lanes_speed_limit`, `route_traffic_light_past` and `route_traffic_light_future`, so models that read those route lanelet inputs do not match this input.

- **Major version**
  Incremented when there are changes in the model **inputs/outputs or architecture**.

  > :warning: Models with different major versions are **not compatible** with the current ROS node.

- **Minor version**
  Incremented when **only the weight files are updated**.
  As long as the major version matches, the node remains compatible, and the new model can be used directly.

To download the latest model, follow [Download artifacts](https://github.com/autowarefoundation/autoware/blob/main/ansible/roles/artifacts/README.md#download-artifacts).

### Model Version History

| Version | Release Date | Notes                                                                                                                                                                                                                                                                                                                                                                                                                                    | ROS Node Compatibility |
| ------- | ------------ | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ---------------------- |
| **0.1** | 2025/07/05   | - First public release<br>- Route planning based on TIER IV real data                                                                                                                                                                                                                                                                                                                                                                    | NG                     |
| **1.0** | 2025/09/12   | - Route Termination learning<br>- Output turn-signal (indicator) <br>- Lane type integration in HD map for improved accuracy<br>- Added datasets:<br>&nbsp;&nbsp;- Synthetic Data: **4.0M points**<br>&nbsp;&nbsp;- Real Data: **1.5M points**                                                                                                                                                                                           | NG                     |
| **2.0** | 2025/11/26   | - Increased the number of acceptable lane types ("crosswalk", "pedestrian_lane" and "walkway") for left and right boundaries. <br>- Added `Polygon` and `LineString` as acceptable input types. <br>- Increased the maximum length of each history record to 3 seconds. <br>- Added support for turn_indicator as an input (this is just an interface, not used in v2.0 weights). <br>- Increased `NUM_SEGMENTS_IN_LANE` from 70 to 140. | NG                     |
| **3.0** | 2026/01/09   | - Added `TURN_INDICATOR_OUTPUT_KEEP` to allow the model to focus on the timing of status change. <br>- Conducted Supervised Fine-Tuning (SFT) with carefully filtered data. <br>- Increased the encoder layers from 3 to 6.                                                                                                                                                                                                              | OK                     |
| **3.1** | 2026/03/05   | - ONNX simplified model for faster TRT engine build and reduced GPU memory. <br>- Same weights as v3.0 (no retraining).                                                                                                                                                                                                                                                                                                                  | OK                     |
| **4.0** | 2026/03/23   | - Added `delay` input for Real-Time Chunking (RTC): reuses first N timesteps from the previous prediction for trajectory continuity. <br>- Added one-hot type encoding for polygons (`intersection_area`) and line strings (`stop_line`, `road_border`). <br>- Increased `NUM_LINE_STRINGS` from 10 to 60. <br>- Added line string resampling (`line_string_max_step_m`). <br>- Added debug visualization for line strings.              | OK                     |

---

## Development & Contribution

- Follow the [Autoware coding guidelines](https://autowarefoundation.github.io/autoware-documentation/main/contributing/).
- Contributions, bug reports, and feature requests are welcome via GitHub issues and pull requests.

---

## References

- [ML Planner (original repo)](https://github.com/ZhengYinan-AIR/Diffusion-Planner)
- [Diffusion planner (our fork of the previous repo, used to train the model)](https://github.com/tier4/Diffusion-Planner)
- ["Diffusion-Based Planning for Autonomous Driving with Flexible Guidance"](https://arxiv.org/abs/2309.00615)

---

## License

This package is released under the Apache 2.0 License.
