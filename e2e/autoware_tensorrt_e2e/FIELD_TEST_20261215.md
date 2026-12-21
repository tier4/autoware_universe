# Field test 2026-12-15: OnePlanner LiDAR and camera models on the Japan taxi (step-by-step)

A step-by-step manual for the person running the test. Every block can be copied as it is.

One build runs every model. To switch models, point `$DATA/OnePlanner` at another model directory and restart
Autoware with that model's `resworld_sensor` (`lidar` or `camera`). Nothing is rebuilt.

## The models

| No.    | Model                                                                                 | `resworld_sensor` | Map input                                              | WebAuto package release id             |
| ------ | ------------------------------------------------------------------------------------- | ----------------- | ------------------------------------------------------ | -------------------------------------- |
| **L1** | OnePlanner 1.4.4.4 (the 11-27 model)                                                  | `lidar`           | HD map                                                 | `5db45bcf-8829-49f7-ba5d-a389c8353091` |
| **L2** | OnePlanner 1.4.4.5                                                                    | `lidar`           | HD map                                                 | `d6c7ed99-33a3-43b8-bf1a-3bb4599d416a` |
| **L3** | OnePlanner 1.4.4.6 (1.4.4.4 fine-tuned to keep clear of static obstacles)             | `lidar`           | HD map                                                 | `2a588da0-51ae-4506-b779-c45f56c05000` |
| **C1** | OnePlanner 2.3.5.1 (cameras)                                                          | `camera`          | HD map                                                 | `d0902538-07d3-48c4-b88a-204bc0b83460` |
| **C2** | OnePlanner 2.3.5.2 (2.3.5.1 fine-tuned to keep clear of static obstacles)             | `camera`          | HD map                                                 | `17771bb7-9cf3-4a37-abb5-1144194a4dbd` |
| **N1** | OnePlanner 2.8.5.1 (cameras, no HD map; fine-tuned to keep clear of static obstacles) | `camera`          | navigation map (`1423.navmap`, in the model directory) | `e46c797f-b6c5-40ca-9bd7-41f5cd687ccc` |
| **N2** | OnePlanner 2.8.5.0 (N1 before the fine-tune)                                          | `camera`          | navigation map                                         | `d22cd60a-7392-492e-adfe-3fb428c23ce1` |

WebAuto: project `prd_jt`, ML package `OnePlanner` (`22d5712f-c615-4135-a50b-ede4ab2764fc`). The release names are
`20261214_resworld__oneplanner-<version>-jpntaxi` (1.4.4.4: `20261125_...`).

- The camera models plan from the five surround cameras (`/sensing/camera/camera{1,5,6,7,8}/image_raw/compressed`).
  Objects come from the same place in both modes: the LiDAR models replace perception's detection stage with their
  detection head, as on 11-27, and in camera mode the node runs that same head from the LiDAR package directory
  `$DATA/oneplanner-1.4.4.4` (the launch default; every 1.4.4.x package carries the same one) on the concatenated
  cloud. The released camera packages are unchanged. `resworld_lidar_detection_model_path:=''` gives back perception's
  own detector instead (step 6).
- N1 and N2 do not read the HD map's lanes. They read the navigation map in their own directory. Localization still
  uses the point-cloud map as usual.
- Every camera release also carries `fallback-camera_bev.float32-attention.onnx`. The node never reads it unless step 7
  is needed.

## 0. Variables used below

Set these in every new terminal (adjust the two paths to the car):

```bash
WS=~/pilot-auto.xx1                 # the car's Autoware workspace (the directory with src/ build/ install/)
DATA=$HOME/autoware_data            # the car's data_path (the launch default); ResWorld reads $DATA/OnePlanner
DL=$HOME/e2e_models_1215            # where the WebAuto downloads go
VI=$WS/install/jpntaxi_description/share/jpntaxi_description/config/vehicle_info.param.yaml
use() { ln -sfn oneplanner-$1 $DATA/OnePlanner && ls -l $DATA/OnePlanner; }   # the model switch: use <version>
```

Check that `DATA` is right: `ls $DATA/OnePlanner` must list `resworld_planner.simplified.onnx`. If it does not, the
car passes another `data_path` in its launch command: use that one.

## 1. Download the models from WebAuto

Run this on the car, or on a PC with the `webauto` CLI logged in (`webauto auth login`), then copy `$DL` to the car.

```bash
P=22d5712f-c615-4135-a50b-ede4ab2764fc
pull() { webauto ml package-release pull --project-id prd_jt --package-id $P --package-release-id $2 --target-dir $DL/$1; }
pull 1.4.4.4 5db45bcf-8829-49f7-ba5d-a389c8353091
pull 1.4.4.5 d6c7ed99-33a3-43b8-bf1a-3bb4599d416a
pull 1.4.4.6 2a588da0-51ae-4506-b779-c45f56c05000
pull 2.3.5.1 d0902538-07d3-48c4-b88a-204bc0b83460
pull 2.3.5.2 17771bb7-9cf3-4a37-abb5-1144194a4dbd
pull 2.8.5.1 e46c797f-b6c5-40ca-9bd7-41f5cd687ccc
pull 2.8.5.0 d22cd60a-7392-492e-adfe-3fb428c23ce1
```

Each release lands in `$DL/<version>/<release id>/OnePlanner/`. The folder is named after the package, so every
release has the same folder name.

## 2. Put the models in place

Each model gets its own directory, `$DATA/oneplanner-<version>`. `$DATA/OnePlanner`, the directory the launch
reads, becomes a symbolic link to the model in use. Each model then keeps its own TensorRT engines, so switching
models never rebuilds them.

```bash
# keep whatever ResWorld version is there now (restore it with the reverse mv, step 9)
[ -d $DATA/OnePlanner ] && [ ! -L $DATA/OnePlanner ] && mv $DATA/OnePlanner $DATA/OnePlanner.before-1215

for v in 1.4.4.4 1.4.4.5 1.4.4.6 2.3.5.1 2.3.5.2 2.8.5.1 2.8.5.0; do cp -r $DL/$v/*/OnePlanner $DATA/oneplanner-$v; done
# the first start of each model writes its TensorRT engines next to the ONNX files
chmod -R u+w $DATA/oneplanner-*
```

Check every file. All lines must say `OK`:

```bash
cd $DATA && sha256sum -c <<'EOF'
4b5e9f4f64c5aa5b156ae10c31ca0d75169ac6e033e15e7d5dbff1703d8dbb92  oneplanner-1.4.4.4/resworld_planner.simplified.onnx
d701f6c37b44af6a04deab43535c0ff7ed81142def56126bd0df4690f4e57e8e  oneplanner-1.4.4.4/bevfusion_lidar_feature.onnx
df55e869bed3ea3387653a3806cd6a0e56f6b78f5e9e5b39c20cd4d6c0b87432  oneplanner-1.4.4.4/ml_package_resworld.param.yaml
50054e7014f9e3a425e51615de788b893771652b4e41df52ac19429c2fb5f4bf  oneplanner-1.4.4.4/deployment_manifest.json
f3abf9ab58e03837b6a705b539ccf920e46f9293bbb7f45c0ac8eaf5f281a9f1  oneplanner-1.4.4.5/resworld_planner.simplified.onnx
d701f6c37b44af6a04deab43535c0ff7ed81142def56126bd0df4690f4e57e8e  oneplanner-1.4.4.5/bevfusion_lidar_feature.onnx
df55e869bed3ea3387653a3806cd6a0e56f6b78f5e9e5b39c20cd4d6c0b87432  oneplanner-1.4.4.5/ml_package_resworld.param.yaml
3bff6538896e9b593cf0f0d7224153d5c442e0273ac3ca1e87e811ce9ba040c4  oneplanner-1.4.4.5/deployment_manifest.json
07424ad38d2e3f6091c09234f85661afe0ef69d5865ed1b13b9bb022dec8948e  oneplanner-1.4.4.6/resworld_planner.simplified.onnx
d701f6c37b44af6a04deab43535c0ff7ed81142def56126bd0df4690f4e57e8e  oneplanner-1.4.4.6/bevfusion_lidar_feature.onnx
df55e869bed3ea3387653a3806cd6a0e56f6b78f5e9e5b39c20cd4d6c0b87432  oneplanner-1.4.4.6/ml_package_resworld.param.yaml
93466d083a59a7487e9619f5fc2d3818e1c703f32a6e2d4cfdac3530f1e91302  oneplanner-1.4.4.6/deployment_manifest.json
342eb8592d329640154a824a46c763d4e23ff13201ed4f6792fc6a771b1c5226  oneplanner-2.3.5.1/resworld_planner.simplified.onnx
d1e5307b6907da1ce333a9ad60362fb2a6634dbf1f495b627e9f1e408ce6bc4e  oneplanner-2.3.5.1/camera_bev.onnx
6ed581a5e55cdba37f9415e4e9ad9b6ad1bf7cd1281a88fc2ac3ce26783997d4  oneplanner-2.3.5.1/ml_package_resworld_camera.param.yaml
97c055abf624042dc03807854584ee3d4903575abedfdade2ad509d9e4afb4d0  oneplanner-2.3.5.1/fallback-camera_bev.float32-attention.onnx
89c1c541ba23f20df2118f1a22fd54f28f8c7f96f03a888c7843812f2108c622  oneplanner-2.3.5.2/resworld_planner.simplified.onnx
f2a6474319dc2042036d76e22d7ba996bb4966425b61a9d75f0c547a76f4aad6  oneplanner-2.3.5.2/camera_bev.onnx
6ed581a5e55cdba37f9415e4e9ad9b6ad1bf7cd1281a88fc2ac3ce26783997d4  oneplanner-2.3.5.2/ml_package_resworld_camera.param.yaml
e2601d898cf68b1e5ea58d065a5c1c87a7a60246586f2896690b651ac015e2dd  oneplanner-2.3.5.2/fallback-camera_bev.float32-attention.onnx
0f4b660f09bc71fb1b069096f905f2ab25883463462ed39fb14d5db03ee60cba  oneplanner-2.8.5.1/resworld_planner.simplified.onnx
9f9185132c09d9d74ce19e7af08c504525950bf1551c33cf6d8e05cfebb083fd  oneplanner-2.8.5.1/camera_bev.onnx
181df8488ef0909e9c0bf77f12a709c9b87dde76e7fdf2ca52653c2f4eb34766  oneplanner-2.8.5.1/ml_package_resworld_camera.param.yaml
8df2d9fb9620d32217138057c0751002453e4d346e8d96e41fac7ea35b280466  oneplanner-2.8.5.1/1423.navmap
86fbea451bd0f6f059ef349a806064259098c908d5ced8ade6c08ce88a4934af  oneplanner-2.8.5.1/fallback-camera_bev.float32-attention.onnx
87b2638cc3ca9373d1db55acb77aa47700041e269fce12d73b9143cfa6fea234  oneplanner-2.8.5.0/resworld_planner.simplified.onnx
4ad896dda954ce8a7e61ae3c56c703d833b6fb58c5f2fada38a0f280f0760b21  oneplanner-2.8.5.0/camera_bev.onnx
181df8488ef0909e9c0bf77f12a709c9b87dde76e7fdf2ca52653c2f4eb34766  oneplanner-2.8.5.0/ml_package_resworld_camera.param.yaml
8df2d9fb9620d32217138057c0751002453e4d346e8d96e41fac7ea35b280466  oneplanner-2.8.5.0/1423.navmap
4ee73fbc47c382e13f8ec396368f7ca5b8ea959188ea81b091eb99b31d199678  oneplanner-2.8.5.0/fallback-camera_bev.float32-attention.onnx
EOF
```

## 3. Switch the code and build (once)

Only two repositories change. Every other repository stays as the car has it (pilot-auto.xx1 `beta/v0.53`).

| Workspace path          | Repository                | Branch                                                               |
| ----------------------- | ------------------------- | -------------------------------------------------------------------- |
| `src/autoware/universe` | tier4/autoware_universe   | `feat/e2e-camera-bev` (PR #3745, on `dev/e2e-resworld-full`)         |
| `src/autoware/launcher` | tier4/autoware_launch.xx1 | `feat/v0.53/resworld-camera` (PR #2210, on `dev/v0.53/e2e-resworld`) |

```bash
cd $WS
# note the current commits, to go back after the test
git -C src/autoware/universe rev-parse HEAD > ~/universe-before-1215.txt
git -C src/autoware/launcher rev-parse HEAD > ~/launcher-before-1215.txt

git -C src/autoware/universe fetch origin feat/e2e-camera-bev
git -C src/autoware/launcher fetch origin feat/v0.53/resworld-camera

# which packages change (see below)
git -C src/autoware/universe diff --name-only HEAD FETCH_HEAD | cut -d/ -f1-2 | sort -u

git -C src/autoware/universe checkout FETCH_HEAD
git -C src/autoware/launcher checkout FETCH_HEAD
```

From the 11-27 test branch (`e2e-release/1127/jpntaxi-unified`) the `diff` line lists `e2e/autoware_tensorrt_e2e`,
`perception/autoware_tensorrt_common`, `planning/autoware_diffusion_planner`, `planning/autoware_ml_planner` (removed:
nothing launches it any more) and `RELEASE.md`. If it lists anything else, the car was on another commit: add those
packages (the last part of each path is the package name) to the build below.

```bash
cd $WS
source /opt/ros/humble/setup.bash
colcon build --symlink-install \
  --packages-select autoware_tensorrt_common autoware_diffusion_planner autoware_tensorrt_e2e tier4_planning_launch autoware_launch \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
```

| Package                      | Repository | Why                                                                                |
| ---------------------------- | ---------- | ---------------------------------------------------------------------------------- |
| `autoware_tensorrt_e2e`      | universe   | the OnePlanner node: camera input, navigation map, LiDAR detection in camera mode  |
| `autoware_tensorrt_common`   | universe   | engine files are written atomically (a stopped build never leaves a broken engine) |
| `autoware_diffusion_planner` | universe   | map conversion options used by the node (the HD-map models' inputs are unchanged)  |
| `tier4_planning_launch`      | launcher   | `resworld.launch.xml`: `resworld_sensor` picks the LiDAR or the camera launch      |
| `autoware_launch`            | launcher   | `resworld_sensor`, `resworld_lidar_detection_model_path`; detection stage off      |

## 4. Build the TensorRT engines (once per model, while parked)

The first start of each model builds its TensorRT engines. This takes a few minutes per model. Later starts take
seconds. Build them all ahead, without starting Autoware:

```bash
cd $WS && source install/setup.bash
for v in 1.4.4.4 1.4.4.5 1.4.4.6; do
  ros2 launch autoware_tensorrt_e2e e2e_planner_resworld.launch.xml data_path:=$DATA/oneplanner-$v \
    vehicle_info_param_path:=$VI build_only:=true
done
for v in 2.3.5.1 2.3.5.2 2.8.5.1 2.8.5.0; do
  ros2 launch autoware_tensorrt_e2e e2e_planner_resworld_camera.launch.xml data_path:=$DATA/oneplanner-$v \
    vehicle_info_param_path:=$VI lidar_detection_model_path:=$DATA/oneplanner-1.4.4.4 build_only:=true
done
ls $DATA/oneplanner-*/*.engine
```

Each run ends with `Build only mode enabled. Exiting after building the engine.` A camera run also prints
`BEV feature extractor in detection-only mode` (the LiDAR detection head, whose engine the LiDAR run above built) and
builds its planner with TF32 on (`Planning stream at the device's highest priority` is printed at a real start, not
here). If a camera model ends with an error
about bfloat16 or `camera_bev` instead, see step 7. If `$VI` does not exist, use the `vehicle_info.param.yaml` that
the car's launch uses.

## 5. Start a model

```bash
use 2.8.5.1          # the model's version: 1.4.4.4 | 1.4.4.5 | 1.4.4.6 | 2.3.5.1 | 2.3.5.2 | 2.8.5.1 | 2.8.5.0
cd $WS && source install/setup.bash
ros2 launch autoware_launch autoware.launch.xml <the car's usual arguments> planning_setting:=resworld resworld_sensor:=camera
```

| Models         | Add to the launch command                                                        |
| -------------- | -------------------------------------------------------------------------------- |
| L1, L2 (L3)    | `resworld_sensor:=lidar` (or leave it out: the default, exactly the 11-27 setup) |
| C1, C2, N1, N2 | `resworld_sensor:=camera`                                                        |

A LiDAR model started with `resworld_sensor:=camera`, or the reverse, does not run: the launch stops on a missing
`ml_package_resworld_camera.param.yaml` (or `ml_package_resworld.param.yaml`). Check the pair against the table.

**If the launch command cannot be edited** (it is started from a fixed script or a GUI), change the argument's default
instead. With `--symlink-install` this needs no rebuild and takes effect at the next start:

```bash
S=camera     # lidar | camera
sed -i --follow-symlinks -E "s|(<arg name=\"resworld_sensor\" default=\")[^\"]*\"|\1$S\"|" \
  $WS/install/autoware_launch/share/autoware_launch/launch/autoware.launch.xml
grep 'name="resworld_sensor" default' $WS/install/autoware_launch/share/autoware_launch/launch/autoware.launch.xml
```

Set it back to `lidar` after the test.

## 6. Checks after every start (before engaging)

```bash
ls -l $DATA/OnePlanner                                               # -> the intended oneplanner-<version>
ros2 topic echo --once /planning/generator/resworld/candidate_trajectories | grep -A1 generator_name
ros2 topic hz /planning/generator/resworld/candidate_trajectories    # ~10 Hz (Ctrl-C to stop)
ros2 topic hz /planning/trajectory_generator/trajectory              # ~10 Hz
ros2 topic hz /planning/turn_indicators_cmd                          # ~10 Hz
N=/planning/trajectory_generator/neural_network_based_planner/tensorrt_e2e
ros2 topic echo $N/debug/processing_time/total_ms --field data       # see the table
ros2 topic echo $N/debug/sensor_latency_ms --field data
ros2 topic hz /perception/object_recognition/detection/bevfusion/objects   # ~10 Hz in both modes
```

|                            | LiDAR (L1-L3)                                                              | Camera (C1, C2, N1, N2)                                        |
| -------------------------- | -------------------------------------------------------------------------- | -------------------------------------------------------------- |
| `generator_name`           | `TensorrtE2eResworld_batch_0`                                              | `TensorrtE2eResworldCamera_batch_0`                            |
| node                       | composed into `/pointcloud_container`                                      | composed into `/pointcloud_container`                          |
| detection                  | `/perception/object_recognition/detection/bevfusion/objects` from the node | the same topic from the node (1.4.4.4's detection head)        |
| `processing_time/total_ms` | well under 100 ms (the planner took ~27 ms on the 11-13 test)              | expected ~50-75 ms (camera BEV + planner); must stay under 100 |
| `sensor_latency_ms`        | ~150 ms                                                                    | ~190-270 ms (the last camera of a set arrives late; expected)  |

In camera mode the planning pass runs on the GPU before the LiDAR detection (a high-priority stream); the
detection fills the gaps and still publishes every cloud. Two fallbacks, each at the next start:

- objects missing or late in camera mode: add `resworld_lidar_detection_model_path:=''` (perception's own detector
  runs again, the camera node in its own process);
- `processing_time/total_ms` above 100 ms in camera mode: the same argument, then, if still above, step 7.

The camera node also reports `camera_bev.bev_graph_gpu_ms` and `camera_bev.absent_views` on its `inference_status`
diagnostics (`ros2 topic echo /diagnostics | grep -A1 camera_bev`). `absent_views` must stay 0. A camera topic that
is not arriving shows up here first.

After a start or a localization jump, the node needs a short BEV history (1-1.5 s) before it plans. If
`Waiting for the first input from 'camera_bev'` (camera) or `... 'bev_feature'` (LiDAR) keeps repeating, the sensor
data is not reaching the node: check `ros2 topic hz /sensing/camera/camera1/image_raw/compressed` (camera) or
`/sensing/lidar/concatenated/pointcloud` (LiDAR).

## 7. If a camera model's engine does not build

The camera BEV graph runs the ViT attention in bfloat16. If TensorRT on the car refuses to build it, or its
`camera_bev.bev_graph_gpu_ms` is above 60 ms, swap in the graph with float32 attention. It is equally accurate and
about twice as slow on the BEV part:

```bash
cd $DATA/oneplanner-<version>
mv camera_bev.onnx camera_bev.bf16-attention.onnx
cp fallback-camera_bev.float32-attention.onnx camera_bev.onnx
```

The node sees the new graph and rebuilds its engine at the next start (an engine is tied to the graph's bytes). To undo
the swap, use the reverse `mv`.

## 8. Switching models (every time)

1. Stop the car and switch to manual driving.
2. Stop Autoware (Ctrl-C in the launch terminal) and wait until it has exited: `ros2 node list` prints nothing.
3. `use <version>`, then start again as in step 5 with that model's `resworld_sensor`.
4. Run the checks of step 6, then engage.
5. Write down the model, the start time and the bag name (table below).

Nothing else changes between models: same build, same post-processing (`trajectory_modifier` ->
`trajectory_optimizer`, unchanged parameter files).

| Model | `resworld_sensor` | Start time | Bag | Notes |
| ----- | ----------------- | ---------- | --- | ----- |
|       |                   |            |     |       |

## Watch points for the drivers

- **国際展示場-front left turn (the 11-27 pole-divider takeover):** in replays of that pass, C2, N1 and L3 keep off the
  divider much better than their base models (plans more than 0.4 m closer to it than the driven path: 17 -> 7,
  21 -> 7, 11 -> 5 of about 91). They are first fine-tunes, so still be ready to take over there.
- **Moving off from standstill:** L2, L3, C2 and N1 plan to move off sooner than their base models while the car
  should stay stopped. Watch them at red lights, stop lines and behind stopped vehicles.
- **N1 and N2 (no HD map)** plan to move while the driver stands far more than the others: 2.2-2.8 m in 2 s on three
  of six replayed drives. Keep a foot ready whenever the car should stay stopped.

## 9. After the test: back to the previous state

```bash
cd $WS
git -C src/autoware/universe checkout $(cat ~/universe-before-1215.txt)
git -C src/autoware/launcher checkout $(cat ~/launcher-before-1215.txt)
colcon build --symlink-install \
  --packages-select autoware_tensorrt_common autoware_diffusion_planner autoware_tensorrt_e2e tier4_planning_launch autoware_launch \
  --cmake-args -DCMAKE_BUILD_TYPE=Release

# the ResWorld files that were there before
rm $DATA/OnePlanner && mv $DATA/OnePlanner.before-1215 $DATA/OnePlanner
```

The model directories `$DATA/oneplanner-*` can stay.

## Verification behind this manual

- The node branch is the remote `dev/e2e-resworld-full` plus the camera commits. It was built in Autoware's CI
  dependencies image (CTest 53/53 on a GPU).
- The LiDAR path is the same as on 11-27. 1.4.4.4 was replayed through the 11-27 node code and through this branch,
  back to back on the same machine. For plans at the same stamp, the median difference at 2 s was 0.001 m (p90 0.002).
- The node was checked against the training code itself. A validation scene the models were trained and scored on was
  replayed through the node, and the training code's own validation ran on exactly the frames the node planned.
  - Inputs: lanes, route and map lines matched to 1–4 cm; camera intrinsics and extrinsics exactly; camera images to
    0.4–0.6 grey levels of training's own resampling; the navigation-map tensors exactly (training's code on the
    node's pose).
  - Plans: the exported graph equals training's model; it only publishes the plan in the heading frame (a 2–7 mrad
    turn, by design). Taking that out, the node's plan differs from training's by 1 cm at 2 s and 4 cm at 6 s
    (medians), the TensorRT rounding of the camera BEV graph.
  - One difference was fixed: the goal and the ego history were turned by the car's roll and pitch, which training
    never does (up to 3 m for a goal 1 km ahead on Odaiba's slopes). With the fix, 1.4.4.4's plans on the 11-13 replay
    moved by 1 mm at 2 s (median).
- Each WebAuto release was pulled back and checked against the published files (sha256).
- Camera mode with the LiDAR detection head was replayed on an 11-13 taxi bag through the car's own sensing chain
  (Hesai packets decoded and concatenated, the node composed into the container), the released 2.8.5.1 directory
  unchanged and 1.4.4.5's extractor. Its objects equal LiDAR mode's on the same 551 clouds (counts 98.9 %, median
  distance 0.000 m, labels 100 %), at 10 Hz. The camera plans ran at 10 Hz and were unchanged by the head. The TF32
  planner moved them by 0.000 m at 2 s (median) and took 8.2 instead of 12.2 ms (H100); 2.3.5.2 loads the same way.
- All models were replayed on the 11-13 taxi bags. The camera models ran at 10 Hz with 52 ms node time on a shared
  H100.
