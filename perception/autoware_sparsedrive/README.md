# autoware_sparsedrive

## Purpose

The `autoware_sparsedrive` package runs the SparseDrive model in Autoware. SparseDrive [3] extends the Sparse4D [2] detection and tracking work with motion prediction, and the model combines it with other architectures into one network.

Inputs:

- Concatenated lidar point cloud with at least the x, y, z and intensity fields.
- Camera images (not supported yet).
- Ego motion between consecutive frames, read from `/tf` as the pose of the lidar frame in `world_frame_id`.

Outputs:

- Detected objects: 3D bounding boxes with a class.
- Tracked objects: the same boxes with a track ID kept across frames.
- Predicted objects: the tracked objects with their predicted trajectories.
- Online map: the map polylines (lane dividers, road boundaries, pedestrian crossings) around the ego, as markers.
- Per-point semantic segmentation, published as three point clouds:
  - the input points with class, probability and entropy
  - the input point cloud type without the points of the classes in `segmentation3d.filter.classes`
  - the input points colored by class, for visualization

## Inner-workings / Algorithms

Every frame runs the enabled encoders and then the enabled heads, all as TensorRT engines on one CUDA stream.

- Lidar encoder: Point Transformer V3 (PTv3) [1].
- Camera encoder: TODO.
- Camera-lidar fusion: TODO.
- Segmentation3d head: the PTv3 decoder [1] with a linear layer.
- Detection3d head: Sparse4D v3 [2].
- Online map head: SparseDrive [3], map polylines with a temporal memory of their own.
- Motion head: SparseDrive [3].

The heads run in the order detection3d, online map, motion, so the motion head reads the queries of the detection head and, when its graph attends to the map, the map context of the online map head. The online map head shares the temporal state of the detection head (`temp_valid`, `time_interval`, `prev2current`), so its memory restarts together with the detection memory, and every memory is committed only when every head of the frame succeeded.

### Architecture check

Any head can be turned off, as long as the enabled components still make up the architecture of the model. The node reads the tensors every enabled graph declares before it builds any engine, and every tensor a graph reads from another component must come from an enabled component whose graph outputs it. The producer of a tensor follows from its name: the lidar encoder produces the stage tensors (`point_feat_<i>`, `point_grid_coord_<i>`, `pooling_cluster_<i>`, `serialized_pooling_<i>_*`), the detection3d head its outputs and its temporal state (`temp_*`, `temp_valid`, `time_interval`, `prev2current`), the online map head `map_*`, the motion head its `queue_*` history. So a model without a map head and a motion head that reads no map run as before, while a motion head attending to the map stops the node with an error such as:

```text
motion head reads map_instance_feature, map_anchor_embed, map_score from the online map head, but online_map.use is false.
```

Optional outputs, such as `instance_feature` of the detection3d head or the map context of the online map head, are bound only when the graph declares them.

### Startup checks

The node stops at startup with an error when:

- `lidar.use` and `camera.use` are both false.
- `detection3d.use`, `online_map.use`, `motion.use` and `segmentation3d.use` are all false.
- `segmentation3d.use` is true without `lidar.use`.
- `motion.use` or `online_map.use` is true without `detection3d.use`.
- A graph reads a tensor whose producer is disabled, a tensor the graph of its producer does not output, or a tensor no component produces (see Architecture check).
- The time intervals of the online map head differ from the detection3d head ones.
- The parameter file of an enabled role is missing or malformed, lacks a parameter, holds a parameter outside its section or one the node config also sets, or neither the graph nor the engine of the role exists.
- The detection head graph reads no input of an enabled modality.
- `camera.use` is true, since no camera model exists yet.

### ML package

An ML package is one directory (`model_path`) with a graph and a parameter file per role. Graph and engine paths are relative to `model_path` and each can be overridden in `sparsedrive.param.yaml`. Engines are built from the graphs when missing.

| Role                | Graph and engine                  | Parameter file                          | Section          |
| ------------------- | --------------------------------- | --------------------------------------- | ---------------- |
| lidar encoder       | `lidar_encoder.onnx`, `.engine`   | `ml_package_lidar_encoder.param.yaml`   | `lidar.encoder`  |
| detection3d head    | `det3d_head.onnx`, `.engine`      | `ml_package_det3d_head.param.yaml`      | `detection3d`    |
| online map head     | `online_map_head.onnx`, `.engine` | `ml_package_online_map_head.param.yaml` | `online_map`     |
| motion head         | `motion_head.onnx`, `.engine`     | `ml_package_motion_head.param.yaml`     | `motion`         |
| segmentation3d head | `seg3d_head.onnx`, `.engine`      | `ml_package_seg3d_head.param.yaml`      | `segmentation3d` |

The launch file passes only `sparsedrive.param.yaml`. The node loads the parameter file of every enabled role from `model_path` and declares its values as read-only node parameters, so they show in `ros2 param list`. A disabled role never opens its file, so the file may be missing. Every parameter of a file lies under the section of its role, and the node config must not set it. The `config/ml_package_<role>.param.yaml` files are an example for a lidar model.

## Inputs / Outputs

### Input

| Name                       | Type                            | Description                                               |
| -------------------------- | ------------------------------- | --------------------------------------------------------- |
| `~/input/lidar/pointcloud` | `sensor_msgs::msg::PointCloud2` | Lidar point cloud (cuda_blackboard `CudaPointCloud2`).    |
| `/tf`                      | `tf2_msgs::msg::TFMessage`      | detection3d: pose of the lidar frame in `world_frame_id`. |

### Output

Outputs exist only for the enabled heads.

| Name                                   | Type                                                | Description                                                                                                                                                                                              |
| -------------------------------------- | --------------------------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `~/output/objects`                     | `autoware_perception_msgs::msg::DetectedObjects`    | detection3d: detected objects after score filtering.                                                                                                                                                     |
| `~/output/tracked_objects`             | `autoware_perception_msgs::msg::TrackedObjects`     | detection3d: the detected objects that hold a track.                                                                                                                                                     |
| `~/output/predicted_objects`           | `autoware_perception_msgs::msg::PredictedObjects`   | motion: the tracked objects with one path per mode.                                                                                                                                                      |
| `~/output/online_map`                  | `visualization_msgs::msg::MarkerArray`              | online map: one line strip per polyline scored at least `online_map.score_threshold`, colored by class, its namespace the class and its text the class and score, in the lidar frame of the input cloud. |
| `~/output/pointcloud/segmentation`     | `sensor_msgs::msg::PointCloud2`                     | segmentation3d: `PointXYZCPE` cloud with class, probability, entropy.                                                                                                                                    |
| `~/output/pointcloud/visualization`    | `sensor_msgs::msg::PointCloud2`                     | segmentation3d: XYZ cloud with RGB field.                                                                                                                                                                |
| `~/output/pointcloud/filtered`         | `sensor_msgs::msg::PointCloud2`                     | segmentation3d with `filter.classes`: the cloud without those classes.                                                                                                                                   |
| `debug/cyclic_time_ms`                 | `autoware_internal_debug_msgs::msg::Float64Stamped` | Cyclic time (ms).                                                                                                                                                                                        |
| `debug/pipeline_latency_ms`            | `autoware_internal_debug_msgs::msg::Float64Stamped` | Pipeline latency time (ms).                                                                                                                                                                              |
| `debug/processing_time/preprocess_ms`  | `autoware_internal_debug_msgs::msg::Float64Stamped` | Lidar preprocessing and detection memory staging (ms).                                                                                                                                                   |
| `debug/processing_time/inference_ms`   | `autoware_internal_debug_msgs::msg::Float64Stamped` | Encoder and head engines (ms).                                                                                                                                                                           |
| `debug/processing_time/postprocess_ms` | `autoware_internal_debug_msgs::msg::Float64Stamped` | Segmentation clouds and box, trajectory and polyline decoding (ms).                                                                                                                                      |
| `debug/processing_time/total_ms`       | `autoware_internal_debug_msgs::msg::Float64Stamped` | Total processing time (ms).                                                                                                                                                                              |

#### Segmentation point cloud format

The `~/output/pointcloud/segmentation` topic uses the naturally aligned `PointXYZCPE` point type.
Its `point_step` is 24 bytes.

| Field         | Data type | Offset | Description                                                                                                                |
| ------------- | --------- | -----: | -------------------------------------------------------------------------------------------------------------------------- |
| `x`           | `FLOAT32` |      0 | X coordinate in meters.                                                                                                    |
| `y`           | `FLOAT32` |      4 | Y coordinate in meters.                                                                                                    |
| `z`           | `FLOAT32` |      8 | Z coordinate in meters.                                                                                                    |
| `class_id`    | `UINT8`   |     12 | Predicted class encoded as `autoware::point_types::PointCloudClassification`, `INVALID` (255) represents an invalid label. |
| `probability` | `FLOAT32` |     16 | Probability of the predicted class.                                                                                        |
| `entropy`     | `FLOAT32` |     20 | Shannon entropy normalized by the logarithm of the number of classes.                                                      |

Bytes 13 through 15 are alignment padding. The output is intentionally not packed so that the
floating-point fields remain naturally aligned on both the CPU and GPU.

Points with an invalid label (`class_id` = `PointCloudClassification::INVALID`, that is 255) have no
class distribution: their `probability` is `0.0` and their `entropy` is `NaN`, which is the default
value of `autoware::point_types::PointXYZCPE::entropy` and means "not available". Consumers must
therefore guard against `NaN` before using the `entropy` field.

## Parameters

### SparseDriveNode node

{{ json_to_markdown("perception/autoware_sparsedrive/schema/sparsedrive.schema.json") }}

### ML package: lidar encoder

{{ json_to_markdown("perception/autoware_sparsedrive/schema/ml_package_lidar_encoder.schema.json") }}

### ML package: detection3d head

{{ json_to_markdown("perception/autoware_sparsedrive/schema/ml_package_det3d_head.schema.json") }}

### ML package: motion head

{{ json_to_markdown("perception/autoware_sparsedrive/schema/ml_package_motion_head.schema.json") }}

### ML package: online map head

{{ json_to_markdown("perception/autoware_sparsedrive/schema/ml_package_online_map_head.schema.json") }}

### ML package: segmentation3d head

{{ json_to_markdown("perception/autoware_sparsedrive/schema/ml_package_seg3d_head.schema.json") }}

### TensorRT plugins

The graphs use custom operators of `autoware_tensorrt_plugins`. The node loads the libraries listed in `plugin_paths` of `sparsedrive.param.yaml` before it builds or deserializes an engine. In autoware_universe the sparse convolution plugins are built into `libautoware_tensorrt_plugins.so` too, so it is the only library to list.

| Role                | Plugins                                                    | Library                                  |
| ------------------- | ---------------------------------------------------------- | ---------------------------------------- |
| lidar encoder       | `GetIndicePairsImplicitGemm`, `ImplicitGemm` (sparse conv) | `libautoware_tensorrt_plugins.so`        |
| lidar encoder       | `SegmentCSR` (pooling)                                     | `libautoware_tensorrt_plugins.so`        |
| detection3d head    | `SparseDeformableAggregation`                              | `libautoware_tensorrt_plugins.so`        |
| online map head     | `SparseDeformableAggregation`                              | `libautoware_tensorrt_plugins.so`        |
| motion head         | none                                                       |                                          |
| segmentation3d head | `GetIndicePairsImplicitGemm`, `ImplicitGemm` (sparse conv) | `libautoware_tensorrt_plugins.so`        |

### The `build_only` option

The node builds the TensorRT engines of the enabled components and shuts down:

```bash
ros2 launch autoware_sparsedrive sparsedrive.launch.xml build_only:=true model_path:=<ML package directory>
```

### Offline predictions for perception_reproducer

perception_reproducer replays no point clouds, so SparseDrive cannot run inside it. `generate_reproducer_bag.py` runs the node over the point clouds of a rosbag instead and writes a bag that perception_reproducer replays without the `tracked_object` option.

For a bag of lidar packets, `--run-sensing` first plays it into the sensing stack of `logging_simulator.launch.xml` (`autoware_launch`) and records the concatenated point clouds:

```bash
ros2 run autoware_sparsedrive generate_reproducer_bag.py <input bag> <output bag> \
  --model-path <ML package directory> --run-sensing --cloud-bag <cloud bag> [--drop-lidar]
```

Once a cloud bag exists, leave out `--run-sensing` to run only SparseDrive over it again:

```bash
ros2 run autoware_sparsedrive generate_reproducer_bag.py <input bag> <output bag> \
  --model-path <ML package directory> --cloud-bag <cloud bag>
```

- `--vehicle-model` and `--sensor-model` (`j6_gen2` and `aip_x2_gen2` by default) pick the sensing stack. It plays the bag at `--sensing-rate` (0.5 by default).
- The script sends one cloud at a time and waits for its output, so no frame drops whatever the inference time.
- The predicted objects move from the frame of the cloud into `map` with the TF of the bags. Without a `map` to `base_link` TF, the ego pose comes from `/localization/kinematic_state`.
- The objects become `/perception/object_recognition/objects`. The objects of the input bag stay under `/perception/object_recognition/objects/original`. `--drop-lidar` leaves the lidar packets and point clouds out.
- Each output is written after its cloud by the measured inference time, or by `--output-delay` seconds.
- The predictions follow the recorded ego, not the simulated one.

## Assumptions / Known limits

- No camera model exists yet, so only lidar models run.
- The objects are published in the frame of the input cloud, not in `map`.

## References/External links

[1] Xiaoyang Wu, Li Jiang, Peng-Shuai Wang, Zhijian Liu, Xihui Liu, Yu Qiao, Wanli Ouyang, Tong He, and Hengshuang Zhao. "Point Transformer V3: Simpler, Faster, Stronger." 2024 Conference on Computer Vision and Pattern Recognition. <!-- cspell:disable-line -->

[2] Xuewu Lin, Zixiang Pei, Tianwei Lin, Lichao Huang, and Zhizhong Su. "Sparse4D v3: Advancing End-to-End 3D Detection and Tracking." 2023. <!-- cspell:disable-line -->

[3] Wenchao Sun, Xuewu Lin, Yining Shi, Chuang Zhang, Haoran Wu, and Sifa Zheng. "SparseDrive: End-to-End Autonomous Driving via Sparse Scene Representation." 2024. <!-- cspell:disable-line -->
