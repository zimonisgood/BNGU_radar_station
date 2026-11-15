#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
cluster_recorder.py — 把 /segment/cluster_array 按帧录成 JSONL。

用途:
  用真实 bag 跑一遍 ICP -> 背景过滤 -> 聚类，把每帧的簇质心/bbox
  保存下来；之后用 cluster_replay.py 稳定回放，调试 tracking，
  不用每次重跑 ICP。

用法:
  ./scripts/cluster_recorder.sh -o cluster_recordings/robot_moving.jsonl
  ./scripts/cluster_recorder.sh -o /tmp/test.jsonl --max-frames 20
"""

import argparse
import json
import sys
import time
from datetime import datetime
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from radar_interfaces.msg import ClusterArray


def default_output():
    return (
        "cluster_recordings/"
        f"clusters_{datetime.now().strftime('%Y%m%d_%H%M%S')}.jsonl"
    )


def message_to_dict(msg: ClusterArray) -> dict:
    return {
        "stamp": {
            "sec": int(msg.header.stamp.sec),
            "nanosec": int(msg.header.stamp.nanosec),
        },
        "frame_id": msg.header.frame_id,
        "clusters": [
            {
                "id": int(c.id),
                "centroid": [c.centroid.x, c.centroid.y, c.centroid.z],
                "min": [c.min_pt.x, c.min_pt.y, c.min_pt.z],
                "max": [c.max_pt.x, c.max_pt.y, c.max_pt.z],
                "dimensions": [
                    c.dimensions.x, c.dimensions.y, c.dimensions.z],
                "point_count": int(c.point_count),
                "confidence": float(c.confidence),
                "covariance": [float(v) for v in c.covariance],
            }
            for c in msg.clusters
        ],
    }


class ClusterRecorder(Node):
    def __init__(self, args):
        super().__init__(args.node_name)
        self.args = args
        self.output = Path(args.output).expanduser()
        self.output.parent.mkdir(parents=True, exist_ok=True)
        self.file = self.output.open("w", encoding="utf-8")
        self.frames = 0
        self.total_clusters = 0
        self.stop_requested = False
        self.start_monotonic = time.monotonic()

        qos = QoSProfile(depth=10)
        qos.history = HistoryPolicy.KEEP_LAST
        qos.reliability = ReliabilityPolicy.RELIABLE
        self.sub = self.create_subscription(
            ClusterArray, args.topic, self.callback, qos)

        self.get_logger().info(
            f"录制 ClusterArray: topic={args.topic} output={self.output}")
        if args.duration > 0:
            self.get_logger().info(f"时长限制: {args.duration:.1f} s")
        if args.max_frames > 0:
            self.get_logger().info(f"帧数限制: {args.max_frames}")

    def callback(self, msg: ClusterArray):
        if self.stop_requested:
            return
        record = message_to_dict(msg)
        self.file.write(json.dumps(record, ensure_ascii=False) + "\n")
        self.file.flush()
        self.frames += 1
        self.total_clusters += len(msg.clusters)
        if self.frames == 1 or self.frames % 20 == 0:
            self.get_logger().info(
                f"已录制 {self.frames} 帧, 累计 {self.total_clusters} 个簇")
        if self.args.max_frames > 0 and self.frames >= self.args.max_frames:
            self.stop_requested = True

    def finalize(self):
        self.file.close()
        meta = {
            "topic": self.args.topic,
            "frame_count": self.frames,
            "total_clusters": self.total_clusters,
            "output": str(self.output.resolve()),
            "finished_at": datetime.now().isoformat(timespec="seconds"),
        }
        meta_path = self.output.with_name(self.output.stem + "_meta.json")
        with meta_path.open("w", encoding="utf-8") as f:
            json.dump(meta, f, indent=2, ensure_ascii=False)
        self.get_logger().info(
            f"录制结束: {self.frames} 帧, {self.total_clusters} 个簇 -> "
            f"{self.output.resolve()}")
        self.get_logger().info(f"元数据: {meta_path.resolve()}")


def parse_args(argv=None):
    parser = argparse.ArgumentParser(
        description="录制 /segment/cluster_array 到 JSONL",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    parser.add_argument("--topic", default="/segment/cluster_array",
                        help="ClusterArray 话题")
    parser.add_argument("-o", "--output", default=None,
                        help="输出 JSONL；默认 cluster_recordings/clusters_<时间>.jsonl")
    parser.add_argument("--duration", type=float, default=0.0,
                        help="录制时长（秒）；0=Ctrl+C 结束")
    parser.add_argument("--max-frames", type=int, default=0,
                        help="最多录制多少帧；0=不限制")
    parser.add_argument("--node-name", default="cluster_recorder",
                        help="ROS 节点名")
    args = parser.parse_args(argv)
    if args.output is None:
        args.output = default_output()
    if args.duration < 0:
        parser.error("--duration 不能为负数")
    if args.max_frames < 0:
        parser.error("--max-frames 不能为负数")
    return args


def main(argv=None):
    args = parse_args(argv)
    rclpy.init()
    node = ClusterRecorder(args)
    try:
        while rclpy.ok() and not node.stop_requested:
            rclpy.spin_once(node, timeout_sec=0.1)
            if (args.duration > 0 and
                    time.monotonic() - node.start_monotonic >= args.duration):
                node.stop_requested = True
    except KeyboardInterrupt:
        node.get_logger().info("收到 Ctrl+C，正在收尾...")
    finally:
        node.finalize()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
