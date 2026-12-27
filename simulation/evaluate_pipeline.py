#!/usr/bin/env python3
"""对齐 Gazebo R3 真值与各路位置，导出观测误差和 PnP 状态。"""
import argparse
from bisect import bisect_left
from collections import Counter, defaultdict
import json
import math
from pathlib import Path
import time

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from diagnostic_msgs.msg import DiagnosticArray
from nav_msgs.msg import Odometry
from radar_interfaces.msg import CameraDetectionArray, ResolvedTargetArray, TrackArray


def stamp(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--duration', type=float, default=120)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists():
        parser.error('输出文件已存在，请使用新路径')
    rclpy.init()
    node = rclpy.create_node('pipeline_evaluation')
    truth, pending, observations = [], [], []
    counts, statuses = Counter(), Counter()
    def ground(msg):
        if msg.header.frame_id == 'field':
            p = msg.pose.pose.position
            truth.append((stamp(msg.header), p.x, p.y))
    def tracks(msg):
        counts['lidar_frames'] += 1
        pending.append(('lidar', stamp(msg.header), [
            (t.id, t.pose.pose.position.x, t.pose.pose.position.y)
            for t in msg.tracks if t.status in ('STATIONARY', 'DYNAMIC')]))
    def camera(msg):
        counts['camera_frames'] += 1
        pending.append(('camera', stamp(msg.header), [
            (d.robot_id, d.field_position.x, d.field_position.y)
            for d in msg.detections if d.team == 'R' and d.robot_id == 3 and d.has_field_position]))
    def fused(msg):
        counts['fusion_frames'] += 1
        pending.append(('fused', stamp(msg.header), [
            (t.target.track_id, t.target.pose.pose.position.x, t.target.pose.pose.position.y)
            for t in msg.targets if t.team == 'R' and t.robot_id == 3 and t.identity_valid and t.target.valid]))
    def pnp(msg):
        for s in msg.status:
            statuses[s.message] += 1
    node.create_subscription(Odometry, '/simulation/R3/odometry', ground, qos_profile_sensor_data)
    node.create_subscription(TrackArray, '/tracking/tracks', tracks, qos_profile_sensor_data)
    node.create_subscription(CameraDetectionArray, '/camera/detections', camera, qos_profile_sensor_data)
    node.create_subscription(ResolvedTargetArray, '/target/fused_array', fused, qos_profile_sensor_data)
    node.create_subscription(DiagnosticArray, '/camera/pnp_diagnostics', pnp, qos_profile_sensor_data)
    end = time.monotonic() + args.duration
    try:
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.1)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    truth.sort()
    times = [t[0] for t in truth]
    for source, timestamp, positions in pending:
        i = bisect_left(times, timestamp)
        if not 0 < i < len(truth):
            continue
        a, b = truth[i-1], truth[i]
        if b[0]-a[0] > .15:
            continue
        ratio = (timestamp-a[0])/(b[0]-a[0]) if b[0]>a[0] else 0
        x, y = a[1]+ratio*(b[1]-a[1]), a[2]+ratio*(b[2]-a[2])
        if not positions:
            continue
        identity, px, py = min(positions, key=lambda p: math.hypot(p[1]-x, p[2]-y))
        error = math.hypot(px-x, py-y)
        # 雷达只有轨迹ID，通过1米距离门限作评分关联，另记录门外样本。
        if source == 'lidar' and error > 1:
            counts['lidar_unmatched_frames'] += 1
            continue
        observations.append(dict(source=source, stamp=timestamp, identity=identity,
                                 x=px, y=py, truth_x=x, truth_y=y, error_m=error))
    metrics = {}
    for source in ('lidar', 'camera', 'fused'):
        values = [o['error_m'] for o in observations if o['source']==source]
        metrics[source] = dict(samples=len(values), rmse_m=float(np.sqrt(np.mean(np.square(values)))) if values else None,
                               p95_m=float(np.percentile(values,95)) if values else None,
                               max_m=max(values) if values else None)
    report = dict(duration_wall_s=args.duration, truth_frames=len(truth),
                  counts=dict(counts), pnp_statuses=dict(statuses), metrics=metrics,
                  scoring='R3 field XY, interpolated truth <=150ms gap; lidar nearest within 1m; stationary/dynamic only',
                  observations=observations)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open('x') as out:
        json.dump(report,out,indent=2)
    print(json.dumps({k:v for k,v in report.items() if k!='observations'},indent=2))
    if not truth:
        raise SystemExit('没有收到动态 R3 的 Gazebo 真值')


if __name__ == '__main__':
    main()
