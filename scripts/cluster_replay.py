#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
cluster_replay.py — 回放 cluster_recorder.py 录制的 JSONL。

用途:
  tracking 开发时不需要每次跑 ICP + 背景过滤 + 聚类，
  直接按 10 Hz 回放已有的 ClusterArray。

用法:
  ./scripts/cluster_replay.sh --input cluster_recordings/robot_moving.jsonl
  ./scripts/cluster_replay.sh --input /tmp/test.jsonl --rate 10
  ./scripts/cluster_replay.sh --input ... --loop
"""

import argparse
import array
import json
import sys
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from radar_interfaces.msg import Cluster, ClusterArray


def load_records(path: Path):
    records = []
    with path.open("r", encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            records.append(json.loads(line))
    return records


def record_to_msg(rec, add_ns=0, use_current_stamp=False, node=None):
    msg = ClusterArray()
    if use_current_stamp and node is not None:
        stamp = node.get_clock().now().to_msg()
    else:
        stamp = msg.header.stamp
        stamp.sec = int(rec["stamp"]["sec"]) + add_ns // 1_000_000_000
        stamp.nanosec = int(rec["stamp"]["nanosec"]) + add_ns % 1_000_000_000
        if stamp.nanosec >= 1_000_000_000:
            stamp.sec += 1
            stamp.nanosec -= 1_000_000_000
    msg.header.stamp = stamp
    msg.header.frame_id = rec.get("frame_id", "")

    for c in rec.get("clusters", []):
        cluster = Cluster()
        cluster.header = msg.header
        cluster.id = int(c["id"])
        cluster.centroid.x, cluster.centroid.y, cluster.centroid.z = c["centroid"]
        cluster.min_pt.x, cluster.min_pt.y, cluster.min_pt.z = c["min"]
        cluster.max_pt.x, cluster.max_pt.y, cluster.max_pt.z = c["max"]
        cluster.dimensions.x, cluster.dimensions.y, cluster.dimensions.z = c["dimensions"]
        cluster.point_count = int(c["point_count"])
        cluster.confidence = float(c["confidence"])
        cluster.covariance = array.array("f", [float(v) for v in c["covariance"]])
        msg.clusters.append(cluster)
    return msg


def parse_args(argv=None):
    parser = argparse.ArgumentParser(
        description="回放 ClusterArray JSONL",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    parser.add_argument("--input", required=True,
                        help="cluster_recorder.py 生成的 JSONL")
    parser.add_argument("--topic", default="/segment/cluster_array",
                        help="发布话题")
    parser.add_argument("--rate", type=float, default=10.0,
                        help="回放频率（Hz）")
    parser.add_argument("--loop", action="store_true",
                        help="循环回放")
    parser.add_argument("--max-frames", type=int, default=0,
                        help="最多发布多少帧；0=不限制")
    parser.add_argument("--start-delay", type=float, default=1.0,
                        help="开始前等待时间（秒），留给订阅者发现")
    parser.add_argument("--use-current-stamp", action="store_true",
                        help="用当前时间作为 header.stamp，而不是录制时间")
    parser.add_argument("--node-name", default="cluster_replay",
                        help="ROS 节点名")
    args = parser.parse_args(argv)
    if args.rate <= 0:
        parser.error("--rate 必须大于 0")
    if args.max_frames < 0:
        parser.error("--max-frames 不能为负数")
    return args


def main(argv=None):
    args = parse_args(argv)
    path = Path(args.input).expanduser()
    if not path.is_file():
        print(f"输入文件不存在: {path}", file=sys.stderr)
        return 1
    records = load_records(path)
    if not records:
        print(f"输入文件没有帧: {path}", file=sys.stderr)
        return 1

    # 循环回放时给时间戳加偏移，避免 dt 为负/为零
    first_ns = records[0]["stamp"]["sec"] * 1_000_000_000 + records[0]["stamp"]["nanosec"]
    last_ns = records[-1]["stamp"]["sec"] * 1_000_000_000 + records[-1]["stamp"]["nanosec"]
    period_ns = int(1_000_000_000 / args.rate)
    loop_offset_ns = max(last_ns - first_ns + period_ns, period_ns)

    rclpy.init()
    node = Node(args.node_name)
    qos = QoSProfile(depth=10)
    qos.history = HistoryPolicy.KEEP_LAST
    qos.reliability = ReliabilityPolicy.RELIABLE
    publisher = node.create_publisher(ClusterArray, args.topic, qos)

    node.get_logger().info(
        f"回放 {len(records)} 帧: {path} -> {args.topic} @ {args.rate:.1f} Hz")
    if args.start_delay > 0:
        time.sleep(args.start_delay)

    sent = 0
    loop_idx = 0
    period = 1.0 / args.rate
    try:
        while rclpy.ok():
            for rec in records:
                if args.max_frames > 0 and sent >= args.max_frames:
                    break
                add_ns = loop_idx * loop_offset_ns if args.loop else 0
                msg = record_to_msg(
                    rec, add_ns=add_ns,
                    use_current_stamp=args.use_current_stamp, node=node)
                publisher.publish(msg)
                sent += 1
                if sent == 1 or sent % 20 == 0:
                    node.get_logger().info(
                        f"已发布 {sent} 帧, 本帧 {len(msg.clusters)} 个簇")
                time.sleep(period)
            if not args.loop or (args.max_frames > 0 and sent >= args.max_frames):
                break
            loop_idx += 1
    except KeyboardInterrupt:
        node.get_logger().info("收到 Ctrl+C，停止回放")
    finally:
        node.get_logger().info(f"回放结束: {sent} 帧")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
