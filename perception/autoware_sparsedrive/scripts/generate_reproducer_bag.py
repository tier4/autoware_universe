#!/usr/bin/env python3
# Copyright 2026 TIER IV, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""Run SparseDrive over a rosbag offline and write a bag for perception_reproducer.

With --run-sensing, the sensing stack of the logging simulator first decodes the lidar packets of
the input bag and the concatenated point clouds are recorded into a cloud bag. The node then reads
the point clouds one frame at a time, so no frame drops whatever the inference time. Its predicted
objects lie in the frame of the point cloud, this script moves them into the world frame with the
TF of the bags, or with the ego odometry when no TF holds the ego pose, and writes them as
/perception/object_recognition/objects, which perception_reproducer replays when it does not run
with the tracked_object option.
"""

import argparse
from dataclasses import dataclass
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time
from typing import List
from typing import Optional
from xml.sax.saxutils import quoteattr

from autoware_perception_msgs.msg import PredictedObjects
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from rclpy.serialization import deserialize_message
from rclpy.serialization import serialize_message
from rclpy.time import Time
from rosbag2_interfaces.srv import Resume
import rosbag2_py
from sensor_msgs.msg import PointCloud2
from tf2_msgs.msg import TFMessage
import tf2_ros
import yaml

OBJECTS_TOPIC = "/perception/object_recognition/objects"
OBJECTS_TYPE = "autoware_perception_msgs/msg/PredictedObjects"
INPUT_TOPIC = "/sparsedrive_offline/input/pointcloud"
OUTPUT_TOPIC = "/sparsedrive_offline/output/predicted_objects"


def storage_id_of(uri: str) -> str:
    path = Path(uri)
    if path.is_file():
        return "mcap" if path.suffix == ".mcap" else "sqlite3"
    metadata = path / "metadata.yaml"
    if metadata.exists():
        with metadata.open() as stream:
            return yaml.safe_load(stream)["rosbag2_bagfile_information"]["storage_identifier"]
    return "mcap" if any(path.glob("*.mcap")) else "sqlite3"


def open_reader(uri: str, topics: Optional[List[str]] = None) -> rosbag2_py.SequentialReader:
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=uri, storage_id=storage_id_of(uri)),
        rosbag2_py.ConverterOptions("cdr", "cdr"),
    )
    if topics is not None:
        reader.set_filter(rosbag2_py.StorageFilter(topics=topics))
    return reader


def renamed_topic(metadata, name: str):
    metadata.name = name
    return metadata


def new_topic(name: str, type_name: str):
    try:  # Jazzy and later number the topics
        return rosbag2_py.TopicMetadata(0, name, type_name, "cdr")
    except TypeError:
        return rosbag2_py.TopicMetadata(name=name, type=type_name, serialization_format="cdr")


def to_nanoseconds(stamp: TimeMsg) -> int:
    return stamp.sec * 1_000_000_000 + stamp.nanosec


# Rigid transform of the predicted objects ------------------------------------------------------


def quaternion_multiply(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return np.array(
        [
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz,
        ]
    )


def rotation_matrix(q: np.ndarray) -> np.ndarray:
    x, y, z, w = q / np.linalg.norm(q)
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


@dataclass
class RigidTransform:
    translation: np.ndarray
    rotation: np.ndarray  # quaternion x, y, z, w
    matrix: np.ndarray

    @classmethod
    def from_msg(cls, transform) -> "RigidTransform":
        t = transform.translation
        r = transform.rotation
        rotation = np.array([r.x, r.y, r.z, r.w])
        return cls(np.array([t.x, t.y, t.z]), rotation, rotation_matrix(rotation))

    def apply_to_pose(self, pose) -> None:
        p = pose.position
        x, y, z = self.matrix @ np.array([p.x, p.y, p.z]) + self.translation
        p.x, p.y, p.z = float(x), float(y), float(z)
        o = pose.orientation
        qx, qy, qz, qw = quaternion_multiply(self.rotation, np.array([o.x, o.y, o.z, o.w]))
        o.x, o.y, o.z, o.w = float(qx), float(qy), float(qz), float(qw)

    def apply_to_covariance(self, covariance) -> list:
        rotation = np.zeros((6, 6))
        rotation[:3, :3] = self.matrix
        rotation[3:, 3:] = self.matrix
        rotated = rotation @ np.array(covariance, dtype=float).reshape(6, 6) @ rotation.T
        return [float(value) for value in rotated.reshape(-1)]


def to_world_frame(msg: PredictedObjects, transform: RigidTransform, world_frame: str) -> None:
    """Move the poses into the world frame; twists stay in the frame of their object."""
    msg.header.frame_id = world_frame
    for obj in msg.objects:
        initial = obj.kinematics.initial_pose_with_covariance
        transform.apply_to_pose(initial.pose)
        initial.covariance = transform.apply_to_covariance(initial.covariance)
        for path in obj.kinematics.predicted_paths:
            for pose in path.path:
                transform.apply_to_pose(pose)


# Offline inference ---------------------------------------------------------------------------


@dataclass
class Result:
    timestamp: int
    data: bytes


class OfflineRunner(Node):
    def __init__(self):
        super().__init__("sparsedrive_offline_runner")
        reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.cloud_pub = self.create_publisher(PointCloud2, INPUT_TOPIC, reliable)
        self.tf_pub = self.create_publisher(TFMessage, "/tf", QoSProfile(depth=1000))
        self.tf_static_pub = self.create_publisher(
            TFMessage,
            "/tf_static",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        # Best effort matches a publisher of either reliability
        self.objects_sub = self.create_subscription(
            PredictedObjects,
            OUTPUT_TOPIC,
            self._on_objects,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        self._condition = threading.Condition()
        self._received = {}

    def _on_objects(self, msg: PredictedObjects) -> None:
        with self._condition:
            self._received[to_nanoseconds(msg.header.stamp)] = msg
            self._condition.notify_all()

    def wait_for_objects(self, stamp: int, timeout: float) -> Optional[PredictedObjects]:
        with self._condition:
            self._condition.wait_for(lambda: stamp in self._received, timeout)
            msg = self._received.pop(stamp, None)
            self._received.clear()
            return msg


def launch_node(args) -> subprocess.Popen:
    launch_args = {
        "model_path": args.model_path,
        "input/pointcloud": INPUT_TOPIC,
        "output/predicted_objects": OUTPUT_TOPIC,
        "use_detection3d": "true",
        "use_motion": "true",
        "use_online_map": "true" if args.use_online_map else "false",
        "use_segmentation3d": "false",
    }
    if args.model_param_path:
        launch_args["model_param_path"] = args.model_param_path
    lines = ["<launch>", f"  <include file={quoteattr(args.launch_file)}>"]
    lines += [
        f"    <arg name={quoteattr(k)} value={quoteattr(v)}/>" for k, v in launch_args.items()
    ]
    lines += ["  </include>", "</launch>"]
    wrapper = tempfile.NamedTemporaryFile("w", suffix=".launch.xml", delete=False)
    wrapper.write("\n".join(lines) + "\n")
    wrapper.close()
    return start_process(["ros2", "launch", wrapper.name])


def start_process(command: List[str]) -> subprocess.Popen:
    return subprocess.Popen(command, start_new_session=True)


def stop_process(process: subprocess.Popen) -> None:
    if process.poll() is not None:
        return
    os.killpg(process.pid, signal.SIGINT)
    try:
        process.wait(timeout=30)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGKILL)
        process.wait()


def wait_until(ready, process: subprocess.Popen, timeout: float, what: str) -> None:
    deadline = time.monotonic() + timeout
    while not ready():
        if process.poll() is not None:
            raise RuntimeError(f"{what} exited before it was ready.")
        if time.monotonic() > deadline:
            raise RuntimeError(f"{what} was not ready in time.")
        time.sleep(0.5)


def wait_for_node(runner: OfflineRunner, process: subprocess.Popen, timeout: float) -> None:
    wait_until(
        lambda: runner.cloud_pub.get_subscription_count() > 0
        and runner.count_publishers(OUTPUT_TOPIC) > 0,
        process,
        timeout,
        "The SparseDrive node",
    )
    # Leave the node time to discover the subscription to its output
    time.sleep(2.0)


# Sensing -------------------------------------------------------------------------------------


def run_sensing(args, runner: OfflineRunner, cloud_bag: str) -> None:
    """Decode the lidar packets of the input bag into a bag of concatenated point clouds."""
    map_path = args.map_path or tempfile.mkdtemp()
    sensing = start_process(
        [
            "ros2",
            "launch",
            "autoware_launch",
            "logging_simulator.launch.xml",
            f"map_path:={map_path}",
            f"vehicle_model:={args.vehicle_model}",
            f"sensor_model:={args.sensor_model}",
            "vehicle:=true",
            "system:=false",
            "map:=false",
            "sensing:=true",
            "localization:=false",
            "perception:=false",
            "planning:=false",
            "control:=false",
            "rviz:=false",
        ]
    )
    recorder = None
    player = None
    try:
        wait_until(
            lambda: runner.count_publishers(args.pointcloud_topic) > 0,
            sensing,
            args.startup_timeout,
            "The sensing stack",
        )
        # Leave the other composable nodes of the pipeline time to load
        time.sleep(args.sensing_settle_time)
        recorder = start_process(
            [
                "ros2",
                "bag",
                "record",
                "--use-sim-time",
                "-s",
                "mcap",
                "-o",
                cloud_bag,
                args.pointcloud_topic,
                "/tf_static",
            ]
        )
        # The recorder subscribes once /clock runs, which the paused player already publishes
        player = start_process(
            [
                "ros2",
                "bag",
                "play",
                args.input,
                "--clock",
                "100",
                "--rate",
                str(args.sensing_rate),
                "--start-paused",
            ]
        )
        wait_until(
            lambda: runner.count_subscribers(args.pointcloud_topic) > 0,
            recorder,
            60.0,
            "The recorder",
        )
        time.sleep(2.0)
        resume = runner.create_client(Resume, "/rosbag2_player/resume")
        if not resume.wait_for_service(timeout_sec=60.0):
            raise RuntimeError("The player offers no resume service.")
        resume.call(Resume.Request())
        if player.wait() != 0:
            raise RuntimeError("The player failed.")
        # The last frames are still in the pipeline
        time.sleep(3.0)
    finally:
        for process in (player, recorder, sensing):
            if process is not None:
                stop_process(process)


# TF ------------------------------------------------------------------------------------------


@dataclass
class TfData:
    buffer: tf2_ros.Buffer
    static: TFMessage
    dynamic: List  # (bag timestamp, TFMessage), sorted


def odometry_to_transform(odometry: Odometry, world_frame: str, base_frame: str):
    transform = TransformStamped()
    transform.header.stamp = odometry.header.stamp
    transform.header.frame_id = odometry.header.frame_id or world_frame
    transform.child_frame_id = odometry.child_frame_id or base_frame
    position = odometry.pose.pose.position
    transform.transform.translation.x = position.x
    transform.transform.translation.y = position.y
    transform.transform.translation.z = position.z
    transform.transform.rotation = odometry.pose.pose.orientation
    return transform


def load_tf(args, bags: List[str], logger) -> TfData:
    buffer = tf2_ros.Buffer(cache_time=Duration(seconds=24 * 3600))
    static = {}
    dynamic = []
    has_ego_pose = False
    for uri in bags:
        reader = open_reader(uri, ["/tf", "/tf_static"])
        while reader.has_next():
            topic, data, bag_timestamp = reader.read_next()
            msg = deserialize_message(data, TFMessage)
            for transform in msg.transforms:
                if topic == "/tf_static":
                    buffer.set_transform_static(transform, "bag")
                    static[(transform.header.frame_id, transform.child_frame_id)] = transform
                else:
                    buffer.set_transform(transform, "bag")
                    has_ego_pose |= (
                        transform.header.frame_id == args.world_frame
                        and transform.child_frame_id == args.base_frame
                    )
            if topic == "/tf":
                dynamic.append((bag_timestamp, msg))

    if not has_ego_pose:
        logger.info(f"No {args.world_frame} to {args.base_frame} TF, using {args.odometry_topic}.")
        reader = open_reader(args.input, [args.odometry_topic])
        while reader.has_next():
            _, data, bag_timestamp = reader.read_next()
            transform = odometry_to_transform(
                deserialize_message(data, Odometry), args.world_frame, args.base_frame
            )
            buffer.set_transform(transform, "odometry")
            dynamic.append((bag_timestamp, TFMessage(transforms=[transform])))

    dynamic.sort(key=lambda item: item[0])
    return TfData(buffer, TFMessage(transforms=list(static.values())), dynamic)


# Inference -----------------------------------------------------------------------------------


def run_inference(args, runner: OfflineRunner, cloud_bag: str, tf: TfData) -> List[Result]:
    runner.tf_static_pub.publish(tf.static)
    lookahead = int(args.tf_lookahead * 1e9)
    results: List[Result] = []
    counts = {"frames": 0, "no_tf": 0, "no_output": 0}
    first_frame = True
    tf_index = 0

    reader = open_reader(cloud_bag, [args.pointcloud_topic])
    while reader.has_next():
        _, data, bag_timestamp = reader.read_next()
        # The TF up to a little after the cloud lets the node interpolate its pose
        while tf_index < len(tf.dynamic) and tf.dynamic[tf_index][0] <= bag_timestamp + lookahead:
            runner.tf_pub.publish(tf.dynamic[tf_index][1])
            tf_index += 1

        cloud = deserialize_message(data, PointCloud2)
        stamp = to_nanoseconds(cloud.header.stamp)
        counts["frames"] += 1
        try:
            transform = tf.buffer.lookup_transform(
                args.world_frame, cloud.header.frame_id, Time(nanoseconds=stamp)
            )
        except tf2_ros.TransformException as exception:
            counts["no_tf"] += 1
            runner.get_logger().warn(f"Skipping a frame without TF: {exception}")
            continue
        start = time.monotonic()
        runner.cloud_pub.publish(cloud)
        timeout = args.first_frame_timeout if first_frame else args.frame_timeout
        msg = runner.wait_for_objects(stamp, timeout)
        latency = time.monotonic() - start
        if msg is None:
            counts["no_output"] += 1
            runner.get_logger().warn(f"No output for the frame at {stamp} ns.")
            continue
        first_frame = False
        to_world_frame(msg, RigidTransform.from_msg(transform.transform), args.world_frame)
        delay = args.output_delay if args.output_delay is not None else latency
        results.append(Result(bag_timestamp + int(delay * 1e9), serialize_message(msg)))
        if counts["frames"] % 100 == 0:
            runner.get_logger().info(f"{counts['frames']} frames processed")

    runner.get_logger().info(
        f"{counts['frames']} frames, {len(results)} outputs, "
        f"{counts['no_tf']} without TF, {counts['no_output']} without output"
    )
    results.sort(key=lambda result: result.timestamp)
    return results


# Output --------------------------------------------------------------------------------------


def is_lidar_type(type_name: str) -> bool:
    return type_name == "sensor_msgs/msg/PointCloud2" or type_name.startswith("nebula_msgs/")


def write_bag(args, results: List[Result]) -> None:
    reader = open_reader(args.input)
    writer = rosbag2_py.SequentialWriter()
    writer.open(
        rosbag2_py.StorageOptions(uri=args.output, storage_id="mcap"),
        rosbag2_py.ConverterOptions("cdr", "cdr"),
    )
    skipped = set()
    for metadata in reader.get_all_topics_and_types():
        if args.drop_lidar and is_lidar_type(metadata.type):
            skipped.add(metadata.name)
        elif metadata.name == OBJECTS_TOPIC:
            writer.create_topic(renamed_topic(metadata, args.original_objects_topic))
        else:
            writer.create_topic(metadata)
    writer.create_topic(new_topic(OBJECTS_TOPIC, OBJECTS_TYPE))

    index = 0
    while reader.has_next():
        topic, data, bag_timestamp = reader.read_next()
        while index < len(results) and results[index].timestamp <= bag_timestamp:
            writer.write(OBJECTS_TOPIC, results[index].data, results[index].timestamp)
            index += 1
        if topic in skipped:
            continue
        writer.write(
            args.original_objects_topic if topic == OBJECTS_TOPIC else topic, data, bag_timestamp
        )
    for result in results[index:]:
        writer.write(OBJECTS_TOPIC, result.data, result.timestamp)
    del writer


def parse_args(argv):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("input", help="Input rosbag (directory or file)")
    parser.add_argument("output", help="Output rosbag directory, written as mcap")
    parser.add_argument("--model-path", required=True, help="Directory of the ML package")
    parser.add_argument("--model-param-path", help="Overrides sparsedrive.param.yaml")
    parser.add_argument(
        "--run-sensing",
        action="store_true",
        help="Decode the lidar packets of the input bag with the sensing stack first",
    )
    parser.add_argument(
        "--cloud-bag",
        help="Bag of the point clouds: written with --run-sensing and kept, read otherwise."
        " The input bag if unset",
    )
    parser.add_argument("--vehicle-model", default="j6_gen2", help="With --run-sensing")
    parser.add_argument("--sensor-model", default="aip_x2_gen2", help="With --run-sensing")
    parser.add_argument(
        "--sensing-rate", type=float, default=0.5, help="Play rate of the input with --run-sensing"
    )
    parser.add_argument("--map-path", help=argparse.SUPPRESS)
    parser.add_argument(
        "--pointcloud-topic", default="/sensing/lidar/concatenated/pointcloud", help="Input cloud"
    )
    parser.add_argument("--world-frame", default="map", help="Frame of the written objects")
    parser.add_argument(
        "--odometry-topic",
        default="/localization/kinematic_state",
        help="Ego pose when no TF of the bags holds it",
    )
    parser.add_argument("--use-online-map", action="store_true", help="Run the online map head")
    parser.add_argument(
        "--output-delay",
        type=float,
        help="Seconds from the cloud to its objects in the bag, the measured inference time if"
        " unset",
    )
    parser.add_argument(
        "--original-objects-topic",
        default=OBJECTS_TOPIC + "/original",
        help="Topic the objects of the input bag are kept under",
    )
    parser.add_argument(
        "--drop-lidar",
        action="store_true",
        help="Leave the lidar packets and point clouds out of the output",
    )
    parser.add_argument("--base-frame", default="base_link", help=argparse.SUPPRESS)
    parser.add_argument("--tf-lookahead", type=float, default=0.2, help=argparse.SUPPRESS)
    parser.add_argument("--frame-timeout", type=float, default=10.0, help=argparse.SUPPRESS)
    parser.add_argument("--first-frame-timeout", type=float, default=120.0, help=argparse.SUPPRESS)
    parser.add_argument("--startup-timeout", type=float, default=3600.0, help=argparse.SUPPRESS)
    parser.add_argument("--sensing-settle-time", type=float, default=5.0, help=argparse.SUPPRESS)
    parser.add_argument("--launch-file", help=argparse.SUPPRESS)
    return parser.parse_args(argv)


def main(argv=None) -> int:
    args = parse_args(argv)
    for path in (args.output, args.cloud_bag if args.run_sensing else None):
        if path and Path(path).exists():
            print(f"{path} exists already.", file=sys.stderr)
            return 1
    if args.launch_file is None:
        from ament_index_python.packages import get_package_share_directory

        share = get_package_share_directory("autoware_sparsedrive")
        args.launch_file = os.path.join(share, "launch", "sparsedrive.launch.xml")

    scratch = None
    cloud_bag = args.cloud_bag or args.input
    if args.run_sensing and not args.cloud_bag:
        scratch = tempfile.mkdtemp(prefix="sparsedrive_offline_")
        cloud_bag = os.path.join(scratch, "clouds")

    rclpy.init()
    runner = OfflineRunner()
    executor = SingleThreadedExecutor()
    executor.add_node(runner)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()
    try:
        if args.run_sensing:
            run_sensing(args, runner, cloud_bag)
        bags = [args.input] if cloud_bag == args.input else [args.input, cloud_bag]
        tf = load_tf(args, bags, runner.get_logger())
        process = launch_node(args)
        try:
            wait_for_node(runner, process, args.startup_timeout)
            results = run_inference(args, runner, cloud_bag, tf)
        finally:
            stop_process(process)
    finally:
        executor.shutdown()
        runner.destroy_node()
        rclpy.try_shutdown()
        if scratch:
            shutil.rmtree(scratch, ignore_errors=True)
    if not results:
        print("SparseDrive gave no output, no bag was written.", file=sys.stderr)
        return 1
    write_bag(args, results)
    print(f"Wrote {len(results)} predicted object messages to {args.output}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
