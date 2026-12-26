#!/usr/bin/env python3
"""Synthetic ICP fixture and wrong-map rejection test.

The fixture loads the Task 01 field PCD, transforms a subset into lidar_link
with a known ground-truth field<-lidar pose, perturbs the initial guess, and
checks that the ICP node recovers the target within 2 cm / 1 degree.  With
--expect-invalid it points the node at a wrong map + the field metadata and
asserts that no pose/valid cloud is emitted.
"""
import argparse
import json
import math
import subprocess
import sys
import tempfile
import time
from pathlib import Path

from ament_index_python.packages import get_package_prefix
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from geometry_msgs.msg import TransformStamped
from diagnostic_msgs.msg import DiagnosticArray

sys.path.insert(0, str(Path(__file__).resolve().parent))
from validate_reference import read_pcd  # noqa: E402


def rpy_matrix(pose):
    roll, pitch, yaw = pose[3], pose[4], pose[5]
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def pose_matrix(pose):
    matrix = np.eye(4)
    matrix[:3, :3] = rpy_matrix(pose)
    matrix[:3, 3] = pose[:3]
    return matrix


def rotation_error_deg(a, b):
    relative = a[:3, :3].T @ b[:3, :3]
    cosine = np.clip((np.trace(relative) - 1.0) / 2.0, -1.0, 1.0)
    return math.degrees(math.acos(cosine))


def make_cloud(points, stamp, frame_id="lidar_link"):
    fields = [
        PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        PointField(name="intensity", offset=12, datatype=PointField.FLOAT32, count=1),
    ]
    values = np.column_stack([points, np.zeros(len(points), dtype=np.float64)]).astype("<f4")
    msg = PointCloud2()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.height = 1
    msg.width = len(points)
    msg.fields = fields
    msg.is_bigendian = False
    msg.point_step = 16
    msg.row_step = 16 * len(points)
    msg.data = values.tobytes()
    msg.is_dense = True
    return msg


class Probe(Node):
    def __init__(self, namespace):
        super().__init__("icp_fixture_probe")
        qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE)
        self.pub = self.create_publisher(PointCloud2, f"{namespace}/valid", qos)
        self.poses = []
        self.diagnostics = []
        self.clouds = 0
        self.create_subscription(PointCloud2, f"{namespace}/icp", self.on_cloud, qos)
        self.create_subscription(TransformStamped, f"{namespace}/pose", self.on_pose, qos)
        self.create_subscription(DiagnosticArray, f"{namespace}/diagnostics", self.on_diag, qos)

    def on_cloud(self, msg):
        self.clouds += 1

    def on_pose(self, msg):
        self.poses.append(msg)

    def on_diag(self, msg):
        for status in msg.status:
            values = {item.key: item.value for item in status.values}
            level = status.level
            if isinstance(level, (bytes, bytearray)):
                level = int.from_bytes(level, "little")
            self.diagnostics.append({
                "level": int(level),
                "name": status.name,
                "message": status.message,
                "values": values,
            })


def write_params(path, args, namespace):
    perturbed = args.initial_pose
    params = {
        "icp": {
            "ros__parameters": {
                "input_topic": f"{namespace}/valid",
                "output_topic": f"{namespace}/icp",
                "target_topic": f"{namespace}/target",
                "pose_topic": f"{namespace}/pose",
                "diagnostics_topic": f"{namespace}/diagnostics",
                "target_file": str(args.map.resolve()),
                "target_metadata": str(args.metadata.resolve()),
                "map_frame": "field",
                "expected_source_frame": "lidar_link",
                "initial_pose": [float(v) for v in perturbed],
                "use_tf_initial_guess": False,
                "require_tf": False,
                "use_previous_pose": False,
                "max_iterations": 80,
                "max_correspondence_distance": 0.5,
                "target_leaf_size": 0.1,
                "source_leaf_size": 0.1,
                "fitness_threshold": 0.1,
                "min_source_points": 20,
                "coverage_distance": 0.3,
                "min_coverage": 0.2,
                "max_translation_jump": 1.0,
                "max_rotation_jump_deg": 20.0,
                "max_pose_age": 0.0,
                "enable_fallback": False,
                "fallback_max_frames": 0,
                "publish_pose": True,
                "require_target_metadata": True,
                "verify_target_hash": True,
            }
        }
    }
    path.write_text(json.dumps(params, indent=2) + "\n")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--map", type=Path, required=True)
    parser.add_argument("--metadata", type=Path, required=True)
    parser.add_argument("--truth-pose", type=float, nargs=6,
                        default=[0.032, -16.940298, 1.4556,
                                 math.pi, 0.0, math.pi / 2])
    parser.add_argument("--initial-pose", type=float, nargs=6, default=None)
    parser.add_argument("--points", type=int, default=4000)
    parser.add_argument("--noise", type=float, default=0.005)
    parser.add_argument("--frames", type=int, default=5)
    parser.add_argument("--namespace", default="/fixture")
    parser.add_argument("--expect-invalid", action="store_true")
    parser.add_argument("--expect-reject", action="store_true",
                        help="valid map but perturbed initial pose; require no valid output")
    parser.add_argument("--time-jump", action="store_true",
                        help="send the second frame one second backwards")
    parser.add_argument("--frame-id", default="lidar_link")
    parser.add_argument("--empty-cloud", action="store_true")
    parser.add_argument("--expect-empty", action="store_true")
    parser.add_argument("--expect-frame-mismatch", action="store_true")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--node-log", type=Path, required=True)
    args = parser.parse_args()
    if args.initial_pose is None:
        args.initial_pose = [
            args.truth_pose[0] + 0.20, args.truth_pose[1] - 0.15,
            args.truth_pose[2] + 0.05, args.truth_pose[3], args.truth_pose[4],
            args.truth_pose[5] + math.radians(2.0),
        ]

    _, xyz, finite, _, _ = read_pcd(args.map)
    xyz = xyz[finite]
    if len(xyz) > args.points:
        xyz = xyz[:: max(1, len(xyz) // args.points)][:args.points]
    truth = pose_matrix(args.truth_pose)
    inverse = np.linalg.inv(truth)
    lidar = (inverse[:3, :3] @ xyz.T).T + inverse[:3, 3]
    rng = np.random.default_rng(20261206)
    lidar += rng.normal(0.0, args.noise, lidar.shape)
    if args.empty_cloud:
        lidar = np.empty((0, 3), dtype=np.float64)

    rclpy.init(args=[])
    probe = Probe(args.namespace)
    with tempfile.NamedTemporaryFile(suffix=".yaml", delete=False) as params:
        params_path = Path(params.name)
    write_params(params_path, args, args.namespace)
    node_log = args.node_log.resolve()
    node_log.parent.mkdir(parents=True, exist_ok=True)
    log_handle = node_log.open("w")
    process = subprocess.Popen(
        [str(Path(get_package_prefix("registration")) / "lib/registration/icp_node"), "--ros-args",
         "--params-file", str(params_path)],
        stdout=log_handle, stderr=subprocess.STDOUT,
        env=None)
    passed = False
    try:
        time.sleep(2.0)
        deadline = time.monotonic() + 5.0
        while probe.pub.get_subscription_count() == 0 and time.monotonic() < deadline:
            rclpy.spin_once(probe, timeout_sec=0.1)
        for frame_index in range(args.frames):
            stamp = probe.get_clock().now().to_msg()
            if args.time_jump and frame_index == 1:
                stamp.sec = max(0, stamp.sec - 1)
            probe.pub.publish(make_cloud(lidar, stamp, args.frame_id))
            end = time.monotonic() + 0.6
            while time.monotonic() < end:
                rclpy.spin_once(probe, timeout_sec=0.05)
        end = time.monotonic() + 2.0
        while time.monotonic() < end:
            rclpy.spin_once(probe, timeout_sec=0.05)
    finally:
        process.terminate()
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
        log_handle.close()
        params_path.unlink(missing_ok=True)

    last_pose = None
    if probe.poses:
        msg = probe.poses[-1]
        last_pose = np.eye(4)
        q = msg.transform.rotation
        x, y, z, w = q.x, q.y, q.z, q.w
        last_pose[:3, :3] = np.array([
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ])
        last_pose[:3, 3] = [msg.transform.translation.x,
                            msg.transform.translation.y,
                            msg.transform.translation.z]
    translation_error = None
    rotation_error = None
    if last_pose is not None:
        translation_error = float(np.linalg.norm(last_pose[:3, 3] - truth[:3, 3]))
        rotation_error = rotation_error_deg(last_pose, truth)

    ok_diagnostics = [d for d in probe.diagnostics if d["message"] == "OK"]
    error_messages = [d["message"] for d in probe.diagnostics if d["level"] >= 2]
    last_ok = ok_diagnostics[-1]["values"] if ok_diagnostics else {}
    all_messages = [diag["message"] for diag in probe.diagnostics]
    if args.expect_empty:
        mode = "empty_cloud"
        passed = not probe.poses and not probe.clouds and any("EMPTY_CLOUD" in m for m in all_messages)
    elif args.expect_frame_mismatch:
        mode = "frame_mismatch"
        passed = not probe.poses and not probe.clouds and any("FRAME_MISMATCH" in m for m in all_messages)
    elif args.time_jump:
        mode = "time_jump"
        passed = any("TIME_JUMP" in message for message in error_messages)
    elif args.expect_invalid:
        mode = "wrong_map"
        passed = not probe.poses and not probe.clouds and any("TARGET_INVALID" in m for m in error_messages)
    elif args.expect_reject:
        mode = "bad_initial"
        passed = not probe.poses and not probe.clouds and bool(error_messages)
    else:
        mode = "numeric_fixture"
        passed = (
            len(probe.poses) == probe.clouds == args.frames and translation_error is not None and
            translation_error <= 0.02 and rotation_error is not None and
            rotation_error <= 1.0)

    result = {
        "mode": mode,
        "map": str(args.map.resolve()),
        "metadata": str(args.metadata.resolve()),
        "truth_pose": args.truth_pose,
        "initial_pose": args.initial_pose,
        "points": int(len(lidar)),
        "noise_m": args.noise,
        "frames_published": args.frames,
        "clouds_received": probe.clouds,
        "poses_received": len(probe.poses),
        "diagnostics_count": len(probe.diagnostics),
        "diagnostic_messages": [d["message"] for d in probe.diagnostics],
        "last_ok_values": last_ok,
        "translation_error_m": translation_error,
        "rotation_error_deg": rotation_error,
        "passed": passed,
        "node_log": str(node_log),
    }
    text = json.dumps(result, indent=2)
    print(text)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(text + "\n")
    probe.destroy_node()
    rclpy.try_shutdown()
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
