#!/usr/bin/env python3
"""Export a target-free Gazebo LiDAR capture as a field-frame reference PCD.

The node transforms every cloud from its sensor frame into ``field`` with TF2 at
the cloud stamp, voxel-downsamples it, and writes a binary PCD plus a sidecar
manifest.  It fails explicitly on missing TF, empty clouds, time jumps, unit /
frame mismatches, forbidden dynamic targets, and voxel-count overruns.
"""
import argparse
import hashlib
import json
import math
import os
import sys
import time
import xml.etree.ElementTree as ET
from collections import deque
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from tf2_ros import Buffer, TransformListener

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "scripts"))
from cloud_fields import cloud_xyz
from record_pcd import build_array, build_fields, write_pcd  # noqa: E402


def sha256(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def quaternion_matrix(x, y, z, w):
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm == 0:
        raise RuntimeError("TF quaternion has zero norm")
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def voxel_keys(points, voxel):
    return np.floor(points / voxel).astype(np.int64)


def empty_cell_clusters(occupied, x_edges, y_edges):
    """4-neighbour clusters of empty grid cells, as bounding rectangles."""
    empty = ~occupied
    rows, cols = empty.shape
    seen = np.zeros_like(empty, dtype=bool)
    clusters = []
    for row in range(rows):
        for col in range(cols):
            if not empty[row, col] or seen[row, col]:
                continue
            queue = deque([(row, col)])
            seen[row, col] = True
            cells = []
            while queue:
                r, c = queue.popleft()
                cells.append((r, c))
                for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                    rr, cc = r + dr, c + dc
                    if 0 <= rr < rows and 0 <= cc < cols and empty[rr, cc] and not seen[rr, cc]:
                        seen[rr, cc] = True
                        queue.append((rr, cc))
            if len(cells) < 4:
                continue
            rs = [cell[0] for cell in cells]
            cs = [cell[1] for cell in cells]
            clusters.append({
                "cells": len(cells),
                "x_min_m": round(float(x_edges[min(rs)]), 4),
                "x_max_m": round(float(x_edges[max(rs) + 1]), 4),
                "y_min_m": round(float(y_edges[min(cs)]), 4),
                "y_max_m": round(float(y_edges[max(cs) + 1]), 4),
            })
    clusters.sort(key=lambda item: -item["cells"])
    return clusters


class ReferenceExporter(Node):
    def __init__(self, args):
        super().__init__("reference_pcd_exporter",
                         parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.args = args
        self.layout = json.loads(args.layout.read_text())
        if self.layout.get("map_frame") != args.target_frame:
            raise RuntimeError(
                f"scenario map_frame={self.layout.get('map_frame')} does not match "
                f"--target-frame={args.target_frame}")
        if self.layout.get("length_unit") != "m":
            raise RuntimeError("scenario length_unit must be 'm'")
        dynamic = self.layout.get("targets", {}).get("static_reference_dynamic_targets", [])
        if args.forbid_targets and dynamic:
            raise RuntimeError(f"static reference forbids dynamic targets, got {dynamic}")
        world = args.world or args.layout.parent / self.layout["world_files"]["static"]
        self.active_world = world.resolve()
        if not self.active_world.is_file():
            raise RuntimeError(f"active SDF world not found: {self.active_world}")
        self.dynamic_ids = sorted(set(dynamic) | {
            model.get("name").removeprefix("test_target_")
            for model in ET.parse(self.active_world).iter("model")
            if model.get("name", "").startswith(("test_target_", "rmua19_"))
        })
        if args.forbid_targets and self.dynamic_ids:
            raise RuntimeError(
                f"active world {self.active_world} contains test targets; "
                "use the target-free field_static.sdf")

        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        qos = QoSProfile(depth=10, history=HistoryPolicy.KEEP_LAST,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.subscription = self.create_subscription(
            PointCloud2, args.topic, self.on_cloud, qos)
        self.voxels = {}
        self.frames = 0
        self.input_points = 0
        self.finite_points = 0
        self.roi_points = 0
        self.empty_frames = 0
        self.first_sim = None
        self.last_sim = None
        self.first_wall = None
        self.last_wall = None
        self.first_transform = None
        self.max_translation_delta = 0.0
        self.max_rotation_delta = 0.0
        self.transform_failures = 0
        self.last_ns = None
        self.done = False
        self.failure = None
        self.started_wall = time.monotonic()
        self.first_tf_failure_wall = None

    def fail(self, message):
        self.failure = message
        self.done = True
        self.get_logger().error(message)

    def lookup(self, source_frame, stamp):
        return self.buffer.lookup_transform(
            self.args.target_frame, source_frame, Time.from_msg(stamp),
            timeout=Duration(seconds=0.0))

    def on_cloud(self, msg):
        if self.done:
            return
        if not msg.header.frame_id:
            self.fail("point cloud has an empty header.frame_id")
            return
        stamp_ns = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if stamp_ns <= 0 or (self.last_ns is not None and stamp_ns < self.last_ns):
            self.fail(f"invalid or backwards time: {self.last_ns} -> {stamp_ns}")
            return
        if self.last_ns == stamp_ns:
            return
        if self.first_transform and msg.header.frame_id != self.first_transform["source_frame"]:
            self.fail("source frame changed during capture")
            return
        stamp = stamp_ns * 1e-9
        try:
            transform = self.lookup(msg.header.frame_id, msg.header.stamp)
        except Exception as exc:  # noqa: BLE001
            self.transform_failures += 1
            now = time.monotonic()
            if self.first_tf_failure_wall is None:
                self.first_tf_failure_wall = now
            if now - self.first_tf_failure_wall >= self.args.tf_timeout:
                self.fail(
                    f"no TF {self.args.target_frame} <- {msg.header.frame_id} after "
                    f"{self.args.tf_timeout:.1f}s: {exc}")
            return
        self.first_tf_failure_wall = None
        self.frames += 1
        if self.first_sim is None:
            self.first_sim = stamp
            self.first_wall = time.monotonic()
        self.last_ns = stamp_ns
        self.last_sim = stamp
        self.last_wall = time.monotonic()
        self.input_points += int(msg.width) * int(msg.height)

        translation = transform.transform.translation
        rotation = transform.transform.rotation
        t = np.array([translation.x, translation.y, translation.z], dtype=np.float64)
        r = quaternion_matrix(rotation.x, rotation.y, rotation.z, rotation.w)
        if self.first_transform is None:
            self.first_transform = {
                "source_frame": msg.header.frame_id,
                "target_frame": self.args.target_frame,
                "matrix": np.vstack([np.column_stack([r, t]), [0.0, 0.0, 0.0, 1.0]]).tolist(),
            }
        else:
            previous = np.array(self.first_transform["matrix"])
            self.max_translation_delta = max(
                self.max_translation_delta,
                float(np.max(np.abs(previous[:3, 3] - t))))
            self.max_rotation_delta = max(
                self.max_rotation_delta,
                float(np.max(np.abs(previous[:3, :3] - r))))

        try:
            points = cloud_xyz(msg)
        except Exception as exc:  # noqa: BLE001
            self.fail(str(exc))
            return
        finite = np.isfinite(points).all(axis=1)
        points = points[finite]
        self.finite_points += int(len(points))
        if not len(points):
            self.empty_frames += 1
            if self.empty_frames >= self.args.max_empty_frames:
                self.fail(f"{self.empty_frames} consecutive frames had no finite points")
            return
        field = points @ r.T + t
        half_x = float(self.layout["field"]["half_extent_m"]["x"]) + self.args.roi_margin
        half_y = float(self.layout["field"]["half_extent_m"]["y"]) + self.args.roi_margin
        roi = ((np.abs(field[:, 0]) <= half_x) &
               (np.abs(field[:, 1]) <= half_y) &
               (field[:, 2] >= self.args.roi_z_min) &
               (field[:, 2] <= self.args.roi_z_max))
        field = field[roi]
        self.roi_points += int(len(field))
        if not len(field):
            self.empty_frames += 1
            if self.empty_frames >= self.args.max_empty_frames:
                self.fail(f"{self.empty_frames} consecutive frames had no ROI points")
            return
        self.empty_frames = 0
        keys = voxel_keys(field, self.args.voxel)
        unique, index = np.unique(keys, axis=0, return_index=True)
        for key, point in zip(unique, field[index]):
            tuple_key = (int(key[0]), int(key[1]), int(key[2]))
            if tuple_key not in self.voxels:
                self.voxels[tuple_key] = (float(point[0]), float(point[1]), float(point[2]))
                if len(self.voxels) > self.args.max_voxels:
                    self.fail(f"voxel count exceeded {self.args.max_voxels}")
                    return
        if self.args.max_frames > 0 and self.frames >= self.args.max_frames:
            self.done = True

    def finish(self):
        if self.failure:
            raise RuntimeError(self.failure)
        if not self.voxels:
            raise RuntimeError("no non-empty point cloud was accumulated")
        keys = sorted(self.voxels)
        points = np.array([self.voxels[key] for key in keys], dtype=np.float64)
        output = self.args.output.resolve()
        output.parent.mkdir(parents=True, exist_ok=True)
        fields = build_fields(include_intensity=True, extra_names=[])
        arrays = {
            "x": points[:, 0].astype(np.float32),
            "y": points[:, 1].astype(np.float32),
            "z": points[:, 2].astype(np.float32),
            "intensity": np.zeros(len(points), dtype=np.float32),
        }
        write_pcd(output, build_array(arrays, fields), fields, binary=True)
        pcd_hash = sha256(output)

        field = self.layout["field"]
        half_x = float(field["half_extent_m"]["x"])
        half_y = float(field["half_extent_m"]["y"])
        cell = self.args.coverage_cell
        x_edges = np.arange(-half_x, half_x + cell, cell)
        y_edges = np.arange(-half_y, half_y + cell, cell)
        hist, _, _ = np.histogram2d(points[:, 0], points[:, 1],
                                    bins=(x_edges, y_edges))
        occupied = hist > 0
        coverage_fraction = float(occupied.sum()) / float(occupied.size)
        clusters = empty_cell_clusters(occupied, x_edges, y_edges)
        floor = points[np.abs(points[:, 2]) <= self.args.floor_band]
        floor_hist, _, _ = np.histogram2d(floor[:, 0], floor[:, 1],
                                          bins=(x_edges, y_edges))
        floor_fraction = float((floor_hist > 0).sum()) / float(floor_hist.size)

        now = datetime.now(timezone.utc).isoformat()
        manifest = {
            "schema": "rmuc2026.reference_manifest/v1",
            "created_utc": now,
            "map_frame": self.args.target_frame,
            "length_unit": "m",
            "pcd": {
                "path": os.path.relpath(output, self.args.manifest.resolve().parent),
                "sha256": pcd_hash,
                "points": int(len(points)),
                "fields": ["x", "y", "z", "intensity"],
                "data": "binary",
            },
            "scenario": {
                "name": self.layout.get("name"),
                "layout": str(self.args.layout.resolve()),
                "mesh": self.layout.get("mesh"),
                "world": str(self.active_world),
                "radar_station": self.layout.get("radar_station"),
                "world_from_field": self.layout.get("world_from_field"),
            },
            "acquisition": {
                "topic": self.args.topic,
                "frames": self.frames,
                "input_points": self.input_points,
                "finite_points": self.finite_points,
                "finite_ratio": round(self.finite_points / self.input_points, 6)
                if self.input_points else None,
                "roi_points": self.roi_points,
                "roi_ratio": round(self.roi_points / self.finite_points, 6)
                if self.finite_points else None,
                "roi": {
                    "half_extent_x_m": round(float(self.layout["field"]["half_extent_m"]["x"])
                                             + self.args.roi_margin, 6),
                    "half_extent_y_m": round(float(self.layout["field"]["half_extent_m"]["y"])
                                             + self.args.roi_margin, 6),
                    "z_min_m": self.args.roi_z_min,
                    "z_max_m": self.args.roi_z_max,
                },
                "sim_start": round(self.first_sim, 9) if self.first_sim else None,
                "sim_end": round(self.last_sim, 9) if self.last_sim else None,
                "sim_duration_s": round(self.last_sim - self.first_sim, 6)
                if self.first_sim is not None else None,
                "wall_duration_s": round(self.last_wall - self.first_wall, 3)
                if self.first_wall is not None else None,
                "voxel_m": self.args.voxel,
                "coverage_voxels": int(len(points)),
                "source_frame": self.first_transform["source_frame"]
                if self.first_transform else None,
                "target_frame": self.args.target_frame,
            },
            "transforms": {
                "T_field_from_lidar": self.first_transform["matrix"]
                if self.first_transform else None,
                "max_translation_delta_m": self.max_translation_delta,
                "max_rotation_delta": self.max_rotation_delta,
                "tf_failures_skipped": self.transform_failures,
            },
            "control_points": self.layout.get("control_points"),
            "coverage": {
                "grid_cell_m": cell,
                "grid_shape": [int(occupied.shape[0]), int(occupied.shape[1])],
                "occupied_cells": int(occupied.sum()),
                "total_cells": int(occupied.size),
                "coverage_fraction": round(coverage_fraction, 6),
                "floor_band_m": self.args.floor_band,
                "floor_coverage_fraction": round(floor_fraction, 6),
                "blind_spot_clusters": clusters,
                "note": "Grid covers the measured 28 x 15 m floor; empty cells include "
                        "areas outside the sensor FOV and areas occluded by structures.",
            },
            "dynamic_target_ids": self.dynamic_ids,
            "failures": [],
        }
        manifest_path = self.args.manifest.resolve()
        manifest_path.parent.mkdir(parents=True, exist_ok=True)
        manifest_path.write_text(json.dumps(manifest, indent=2, ensure_ascii=False) + "\n")
        self.get_logger().info(
            f"wrote {len(points)} voxel points -> {output}; "
            f"coverage={coverage_fraction:.3f}, floor={floor_fraction:.3f}, "
            f"frames={self.frames}")
        return manifest


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--topic", default="/livox/lidar/points")
    parser.add_argument("--target-frame", default="field")
    parser.add_argument("--layout", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--manifest", type=Path, required=True)
    parser.add_argument("--world", type=Path, default=None,
                        help="active SDF world; checked for test targets when --forbid-targets")
    parser.add_argument("--duration", type=float, default=20.0,
                        help="wall-clock capture duration in seconds")
    parser.add_argument("--max-frames", type=int, default=0)
    parser.add_argument("--voxel", type=float, default=0.10)
    parser.add_argument("--coverage-cell", type=float, default=0.25)
    parser.add_argument("--roi-margin", type=float, default=1.5,
                        help="margin around the measured field half-extents, metres")
    parser.add_argument("--roi-z-min", type=float, default=-0.6)
    parser.add_argument("--roi-z-max", type=float, default=3.0)
    parser.add_argument("--floor-band", type=float, default=0.05)
    parser.add_argument("--tf-timeout", type=float, default=15.0)
    parser.add_argument("--max-empty-frames", type=int, default=30)
    parser.add_argument("--max-voxels", type=int, default=5_000_000)
    parser.add_argument("--forbid-targets", action="store_true",
                        help="fail if the scenario declares dynamic targets")
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    if not all(math.isfinite(x) and x > 0 for x in (args.voxel, args.coverage_cell, args.duration)):
        raise SystemExit("voxel, coverage-cell and duration must be finite and positive")
    if args.output.resolve() == args.manifest.resolve() or args.output.exists() or args.manifest.exists():
        raise SystemExit("use two distinct, new paths for the PCD and manifest")
    rclpy.init(args=[])
    node = None
    try:
        node = ReferenceExporter(args)
        deadline = node.started_wall + args.duration
        while rclpy.ok() and not node.done and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        manifest = node.finish()
        print(json.dumps({
            "pcd": manifest["pcd"]["path"],
            "points": manifest["pcd"]["points"],
            "frames": manifest["acquisition"]["frames"],
            "coverage_fraction": manifest["coverage"]["coverage_fraction"],
            "floor_coverage_fraction": manifest["coverage"]["floor_coverage_fraction"],
        }, indent=2))
        return 0
    except Exception as exc:  # noqa: BLE001
        if node is not None:
            node.get_logger().error(f"export failed: {exc}")
        print(f"export failed: {exc}", file=sys.stderr)
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
