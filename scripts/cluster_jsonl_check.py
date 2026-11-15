#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
cluster_jsonl_check.py — 检查 cluster_recorder.py 录制的 JSONL 是否可用。

默认按阶段 0 冻结的机器人区域检查：
  x: 1.8 – 3.3
  y: -0.8 – 0.8
  z: 0.3 – 0.9      (livox_frame)

用法:
  /usr/bin/python3 scripts/cluster_jsonl_check.py \
      --input cluster_recordings/robot_moving.jsonl

  # 自定义机器人区域
  /usr/bin/python3 scripts/cluster_jsonl_check.py \
      --input cluster_recordings/robot_moving.jsonl \
      --robot-x-min 1.8 --robot-x-max 3.3 \
      --robot-y-min -0.8 --robot-y-max 0.8 \
      --robot-z-min 0.3 --robot-z-max 0.9
"""

import argparse
import json
import sys
from pathlib import Path


def parse_args(argv=None):
    parser = argparse.ArgumentParser(
        description="检查 ClusterArray JSONL",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    parser.add_argument("--input", required=True, help="JSONL 文件")
    parser.add_argument("--robot-x-min", type=float, default=1.8)
    parser.add_argument("--robot-x-max", type=float, default=3.3)
    parser.add_argument("--robot-y-min", type=float, default=-0.8)
    parser.add_argument("--robot-y-max", type=float, default=0.8)
    parser.add_argument("--robot-z-min", type=float, default=0.3)
    parser.add_argument("--robot-z-max", type=float, default=0.9)
    return parser.parse_args(argv)


def in_robot_box(c, args):
    x, y, z = c["centroid"]
    return (args.robot_x_min <= x <= args.robot_x_max and
            args.robot_y_min <= y <= args.robot_y_max and
            args.robot_z_min <= z <= args.robot_z_max)


def main(argv=None):
    args = parse_args(argv)
    path = Path(args.input).expanduser()
    if not path.is_file():
        print(f"文件不存在: {path}", file=sys.stderr)
        return 1

    records = []
    with path.open("r", encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if line:
                records.append(json.loads(line))
    if not records:
        print("JSONL 没有帧", file=sys.stderr)
        return 1

    cluster_counts = [len(r.get("clusters", [])) for r in records]
    total_clusters = sum(cluster_counts)
    zero_frames = sum(1 for n in cluster_counts if n == 0)

    candidates = []
    for r in records:
        cand = [c for c in r.get("clusters", []) if in_robot_box(c, args)]
        if cand:
            best = max(cand, key=lambda c: c.get("point_count", 0))
            candidates.append((r["stamp"], best))

    stamps = [
        r["stamp"]["sec"] + r["stamp"]["nanosec"] / 1e9
        for r in records
    ]

    print(f"文件: {path.resolve()}")
    print(f"帧数: {len(records)}")
    print(f"时间戳: {min(stamps):.2f} .. {max(stamps):.2f}")
    print(f"总簇数: {total_clusters}")
    print(
        "每帧簇数 min/mean/max: "
        f"{min(cluster_counts)}/"
        f"{sum(cluster_counts) / len(cluster_counts):.2f}/"
        f"{max(cluster_counts)}"
    )
    print(f"空簇帧: {zero_frames}")
    print(
        f"机器人区域候选帧: {len(candidates)}/{len(records)} "
        f"({100.0 * len(candidates) / len(records):.1f}%)"
    )
    if candidates:
        pts = [c.get("point_count", 0) for _, c in candidates]
        print(
            "候选簇点数 min/mean/max: "
            f"{min(pts)}/{sum(pts) / len(pts):.1f}/{max(pts)}"
        )
        first_stamp, first = candidates[0]
        last_stamp, last = candidates[-1]
        print(
            "首个候选: "
            f"t={first_stamp['sec']}.{first_stamp['nanosec']:09d} "
            f"center={first['centroid']} points={first['point_count']}"
        )
        print(
            "最后候选: "
            f"t={last_stamp['sec']}.{last_stamp['nanosec']:09d} "
            f"center={last['centroid']} points={last['point_count']}"
        )
    return 0


if __name__ == "__main__":
    sys.exit(main())
