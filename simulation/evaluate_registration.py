#!/usr/bin/env python3
"""Measure the Task 02 ICP/background/SOR/cluster chain in Gazebo.

For a target world it reports the fraction of frames where the target is
visible in the foreground and a cluster centroid is near the target.  For the
empty field it reports foreground/target-region residual.  ICP and background
diagnostics are summarized alongside.
"""
import argparse
import json
import math
import time
import sys
from collections import Counter
from pathlib import Path

import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2


from radar_interfaces.msg import ClusterArray

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from cloud_fields import cloud_xyz


def stamp_key(stamp):
    return (int(stamp.sec), int(stamp.nanosec))


def level_value(level):
    if isinstance(level, (bytes, bytearray)):
        return int.from_bytes(level, "little")
    return int(level)


class RegistrationProbe(Node):
    def __init__(self, args):
        super().__init__("registration_probe",
                         parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.args = args
        self.frames = {}
        self.icp_diagnostics = []
        self.background_diagnostics = []
        self.clock_count = 0
        self.started = None
        qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Clock, "/clock", self.on_clock, qos)
        self.create_subscription(PointCloud2, "/registration/icp", self.on_icp, qos)
        self.create_subscription(PointCloud2, "/registration/foreground", self.on_foreground, qos)
        self.create_subscription(ClusterArray, "/segment/cluster_array", self.on_clusters, qos)
        self.create_subscription(DiagnosticArray, "/registration/diagnostics", self.on_icp_diag, qos)
        self.create_subscription(
            DiagnosticArray, "/registration/background_diagnostics", self.on_bg_diag, qos)

    def entry(self, stamp):
        key = stamp_key(stamp)
        return self.frames.setdefault(key, {
            "stamp": key[0] + key[1] * 1e-9,
            "foreground_points": None,
            "target_points": None,
            "clusters": None,
            "target_matches": None,
            "frame_id": None,
        })

    def on_clock(self, msg):
        self.clock_count += 1

    def on_icp(self, msg):
        self.entry(msg.header.stamp)["icp_frame_id"] = msg.header.frame_id

    def on_foreground(self, msg):
        entry = self.entry(msg.header.stamp)
        xyz = cloud_xyz(msg)
        xyz = xyz[np.isfinite(xyz).all(axis=1)]
        entry["frame_id"] = msg.header.frame_id
        entry["foreground_points"] = int(len(xyz))
        if len(xyz):
            dx = xyz[:, 0] - self.args.target_x
            dy = xyz[:, 1] - self.args.target_y
            near = (dx * dx + dy * dy <= self.args.target_radius ** 2) & \
                   (xyz[:, 2] >= -0.2) & (xyz[:, 2] <= 1.2)
            entry["target_points"] = int(near.sum())
        else:
            entry["target_points"] = 0
        if self.started is None:
            self.started = time.monotonic()

    def on_clusters(self, msg):
        entry = self.entry(msg.header.stamp)
        centroids = []
        matches = 0
        for cluster in msg.clusters:
            centroid = cluster.centroid
            centroids.append([centroid.x, centroid.y, centroid.z])
            dx = centroid.x - self.args.target_x
            dy = centroid.y - self.args.target_y
            if (dx * dx + dy * dy <= self.args.match_radius ** 2 and
                    -0.2 <= centroid.z <= 1.5):
                matches += 1
        entry["clusters"] = len(centroids)
        entry["target_matches"] = matches
        entry["centroids"] = centroids
        if self.started is None:
            self.started = time.monotonic()

    @staticmethod
    def add_diagnostics(target, msg):
        for status in msg.status:
            target.append({
                "level": level_value(status.level),
                "message": status.message,
                "values": {item.key: item.value for item in status.values},
            })

    def on_icp_diag(self, msg):
        self.add_diagnostics(self.icp_diagnostics, msg)

    def on_bg_diag(self, msg):
        self.add_diagnostics(self.background_diagnostics, msg)

    def summarize(self):
        entries = [entry for entry in self.frames.values()
                   if entry["foreground_points"] is not None]
        entries.sort(key=lambda entry: entry["stamp"])
        visible = [entry for entry in entries
                   if (entry["target_points"] or 0) >= self.args.min_target_points]
        matched = [entry for entry in visible if (entry["target_matches"] or 0) > 0]
        target_region = [entry["target_points"] or 0 for entry in entries]
        foreground = [entry["foreground_points"] for entry in entries]
        clusters = [entry["clusters"] for entry in entries if entry["clusters"] is not None]
        icp_ok = [diag for diag in self.icp_diagnostics if diag["message"] == "OK"]
        fitness = [float(diag["values"]["fitness"]) for diag in icp_ok
                   if "fitness" in diag["values"]]
        coverage = [float(diag["values"]["coverage"]) for diag in icp_ok
                    if "coverage" in diag["values"]]
        bg_ok = [diag for diag in self.background_diagnostics if diag["message"] == "OK"]
        ratios = [float(diag["values"]["foreground_ratio"]) for diag in bg_ok
                  if "foreground_ratio" in diag["values"]]
        match_rate = len(matched) / len(visible) if visible else None
        return {
            "target": {
                "x": self.args.target_x, "y": self.args.target_y,
                "radius_m": self.args.target_radius,
                "match_radius_m": self.args.match_radius,
            },
            "frames_with_foreground": len(entries),
            "visible_frames": len(visible),
            "target_matched_frames": len(matched),
            "target_match_rate": match_rate,
            "target_match_rate_ge_0_95": match_rate is not None and match_rate >= 0.95,
            "foreground_points": {
                "mean": float(np.mean(foreground)) if foreground else None,
                "max": int(max(foreground)) if foreground else None,
                "total": int(sum(foreground)),
            },
            "target_region_points": {
                "mean": float(np.mean(target_region)) if target_region else None,
                "max": int(max(target_region)) if target_region else None,
                "total": int(sum(target_region)),
                "frames_with_any": int(sum(1 for value in target_region if value > 0)),
            },
            "clusters_per_frame": {
                "mean": float(np.mean(clusters)) if clusters else None,
                "max": int(max(clusters)) if clusters else None,
                "frames": len(clusters),
            },
            "icp": {
                "status_counts": dict(Counter(diag["message"] for diag in self.icp_diagnostics)),
                "ok_frames": len(icp_ok),
                "mean_fitness": float(np.mean(fitness)) if fitness else None,
                "max_fitness": float(max(fitness)) if fitness else None,
                "mean_coverage": float(np.mean(coverage)) if coverage else None,
                "min_coverage": float(min(coverage)) if coverage else None,
            },
            "background": {
                "status_counts": dict(
                    Counter(diag["message"] for diag in self.background_diagnostics)),
                "ok_frames": len(bg_ok),
                "mean_foreground_ratio": float(np.mean(ratios)) if ratios else None,
            },
            "frames": entries,
        }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--duration", type=float, default=30.0)
    parser.add_argument("--start-timeout", type=float, default=90.0)
    parser.add_argument("--target-x", type=float, default=-3.0)
    parser.add_argument("--target-y", type=float, default=0.0)
    parser.add_argument("--target-radius", type=float, default=0.75)
    parser.add_argument("--match-radius", type=float, default=0.6)
    parser.add_argument("--min-target-points", type=int, default=5)
    parser.add_argument("--expect-target", action="store_true")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    rclpy.init(args=[])
    node = RegistrationProbe(args)
    deadline = time.monotonic() + args.start_timeout
    while rclpy.ok() and node.started is None and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    if node.started is None:
        node.get_logger().error("no foreground/cluster frame received before timeout")
        result = {"error": "start timeout", "clock_messages": node.clock_count}
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(result, indent=2) + "\n")
        node.destroy_node()
        rclpy.try_shutdown()
        return 1
    while rclpy.ok() and time.monotonic() - node.started < args.duration:
        rclpy.spin_once(node, timeout_sec=0.1)
    result = node.summarize()
    result["clock_messages"] = node.clock_count
    result["expect_target"] = args.expect_target
    result["passes"] = (
        result["target_match_rate_ge_0_95"] if args.expect_target
        else result["target_region_points"]["max"] == 0)
    text = json.dumps(result, indent=2)
    print(text)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(text + "\n")
    node.destroy_node()
    rclpy.try_shutdown()
    return 0 if result["passes"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
