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

The node reads the point clouds of the input bag one frame at a time, so no frame drops whatever
the inference time. Its predicted objects lie in the frame of the point cloud, this script moves
them into the world frame with the TF of the bag and writes them as
/perception/object_recognition/objects, which perception_reproducer replays when it does not run
with the tracked_object option.
"""

import argparse
from dataclasses import dataclass
import os
from pathlib import Path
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
    return subprocess.Popen(["ros2", "launch", wrapper.name], start_new_session=True)


def stop_node(process: subprocess.Popen) -> None:
    if process.poll() is not None:
        return
    os.killpg(process.pid, signal.SIGINT)
    try:
        process.wait(timeout=30)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGKILL)
        process.wait()


def wait_for_node(runner: OfflineRunner, process: subprocess.Popen, timeout: float) -> None:
    deadline = time.monotonic() + timeout
    while (
        runner.cloud_pub.get_subscription_count() == 0 or runner.count_publishers(OUTPUT_TOPIC) == 0
    ):
        if process.poll() is not None:
            raise RuntimeError("The SparseDrive node exited before it was ready.")
        if time.monotonic() > deadline:
            raise RuntimeError("The SparseDrive node was not ready in time.")
        time.sleep(0.5)
    # Leave the node time to discover the subscription to its output
    time.sleep(2.0)


def load_tf(uri: str):
    buffer = tf2_ros.Buffer(cache_time=Duration(seconds=24 * 3600))
    static = {}
    reader = open_reader(uri, ["/tf", "/tf_static"])
    while reader.has_next():
        topic, data, _ = reader.read_next()
        for transform in deserialize_message(data, TFMessage).transforms:
            if topic == "/tf_static":
                buffer.set_transform_static(transform, "bag")
                static[(transform.header.frame_id, transform.child_frame_id)] = transform
            else:
                buffer.set_transform(transform, "bag")
    return buffer, TFMessage(transforms=list(static.values()))


def run_inference(args, runner: OfflineRunner, buffer, static_tf: TFMessage) -> List[Result]:
    runner.tf_static_pub.publish(static_tf)
    lookahead = int(args.tf_lookahead * 1e9)
    results: List[Result] = []
    pending = []  # (bag timestamp, serialized cloud), sent once the TF after them is out
    counts = {"frames": 0, "no_tf": 0, "no_output": 0}
    first_frame = True

    def send(bag_timestamp: int, data: bytes) -> None:
        nonlocal first_frame
        cloud = deserialize_message(data, PointCloud2)
        stamp = to_nanoseconds(cloud.header.stamp)
        counts["frames"] += 1
        try:
            transform = buffer.lookup_transform(
                args.world_frame, cloud.header.frame_id, Time(nanoseconds=stamp)
            )
        except tf2_ros.TransformException as exception:
            counts["no_tf"] += 1
            runner.get_logger().warn(f"Skipping a frame without TF: {exception}")
            return
        start = time.monotonic()
        runner.cloud_pub.publish(cloud)
        timeout = args.first_frame_timeout if first_frame else args.frame_timeout
        msg = runner.wait_for_objects(stamp, timeout)
        latency = time.monotonic() - start
        if msg is None:
            counts["no_output"] += 1
            runner.get_logger().warn(f"No output for the frame at {stamp} ns.")
            return
        first_frame = False
        to_world_frame(msg, RigidTransform.from_msg(transform.transform), args.world_frame)
        delay = args.output_delay if args.output_delay is not None else latency
        results.append(Result(bag_timestamp + int(delay * 1e9), serialize_message(msg)))
        if counts["frames"] % 100 == 0:
            runner.get_logger().info(f"{counts['frames']} frames processed")

    reader = open_reader(args.input, ["/tf", args.pointcloud_topic])
    while reader.has_next():
        topic, data, bag_timestamp = reader.read_next()
        while pending and pending[0][0] + lookahead <= bag_timestamp:
            send(*pending.pop(0))
        if topic == args.pointcloud_topic:
            pending.append((bag_timestamp, data))
        else:
            runner.tf_pub.publish(deserialize_message(data, TFMessage))
    for item in pending:
        send(*item)

    runner.get_logger().info(
        f"{counts['frames']} frames, {len(results)} outputs, "
        f"{counts['no_tf']} without TF, {counts['no_output']} without output"
    )
    results.sort(key=lambda result: result.timestamp)
    return results


def write_bag(args, results: List[Result]) -> None:
    reader = open_reader(args.input)
    writer = rosbag2_py.SequentialWriter()
    writer.open(
        rosbag2_py.StorageOptions(uri=args.output, storage_id="mcap"),
        rosbag2_py.ConverterOptions("cdr", "cdr"),
    )
    skipped = set()
    for metadata in reader.get_all_topics_and_types():
        if args.drop_pointclouds and metadata.type == "sensor_msgs/msg/PointCloud2":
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
        "--pointcloud-topic", default="/sensing/lidar/concatenated/pointcloud", help="Input cloud"
    )
    parser.add_argument("--world-frame", default="map", help="Frame of the written objects")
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
        "--drop-pointclouds", action="store_true", help="Leave the point clouds out of the output"
    )
    parser.add_argument("--tf-lookahead", type=float, default=0.2, help=argparse.SUPPRESS)
    parser.add_argument("--frame-timeout", type=float, default=10.0, help=argparse.SUPPRESS)
    parser.add_argument("--first-frame-timeout", type=float, default=120.0, help=argparse.SUPPRESS)
    parser.add_argument("--startup-timeout", type=float, default=3600.0, help=argparse.SUPPRESS)
    parser.add_argument("--launch-file", help=argparse.SUPPRESS)
    return parser.parse_args(argv)


def main(argv=None) -> int:
    args = parse_args(argv)
    if Path(args.output).exists():
        print(f"{args.output} exists already.", file=sys.stderr)
        return 1
    if args.launch_file is None:
        from ament_index_python.packages import get_package_share_directory

        share = get_package_share_directory("autoware_sparsedrive")
        args.launch_file = os.path.join(share, "launch", "sparsedrive.launch.xml")

    buffer, static_tf = load_tf(args.input)
    rclpy.init()
    runner = OfflineRunner()
    executor = SingleThreadedExecutor()
    executor.add_node(runner)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()
    process = launch_node(args)
    try:
        wait_for_node(runner, process, args.startup_timeout)
        results = run_inference(args, runner, buffer, static_tf)
    finally:
        stop_node(process)
        executor.shutdown()
        runner.destroy_node()
        rclpy.try_shutdown()
    if not results:
        print("SparseDrive gave no output, no bag was written.", file=sys.stderr)
        return 1
    write_bag(args, results)
    print(f"Wrote {len(results)} predicted object messages to {args.output}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
