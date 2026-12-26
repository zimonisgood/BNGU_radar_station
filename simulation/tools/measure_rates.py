#!/usr/bin/env python3
"""Measure sim RTF and LiDAR/RGB rates for a running field simulation."""
import argparse
import json
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, PointCloud2


def stamp_seconds(stamp):
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


class Probe(Node):
    def __init__(self, duration):
        super().__init__("field_rate_probe",
                         parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.duration = duration
        self.started = None
        self.clock = []
        self.clouds = []
        self.images = []
        qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Clock, "/clock", self.on_clock, qos)
        self.create_subscription(PointCloud2, "/livox/lidar/points", self.on_cloud, qos)
        self.create_subscription(Image, "/camera/image_raw", self.on_image, qos)

    def on_clock(self, msg):
        now = time.monotonic()
        if self.started is None:
            self.started = now
        self.clock.append((stamp_seconds(msg.clock), now, 0))

    def on_cloud(self, msg):
        self.clouds.append((stamp_seconds(msg.header.stamp), time.monotonic(),
                            int(msg.width) * int(msg.height)))

    def on_image(self, msg):
        self.images.append((stamp_seconds(msg.header.stamp), time.monotonic(), 0))

    @staticmethod
    def rate(entries):
        if len(entries) < 2:
            return None, None
        sim = entries[-1][0] - entries[0][0]
        wall = entries[-1][1] - entries[0][1]
        return (round((len(entries) - 1) / wall, 3) if wall > 0 else None,
                round((len(entries) - 1) / sim, 3) if sim > 0 else None)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--duration", type=float, default=15.0)
    parser.add_argument("--output")
    args = parser.parse_args()
    rclpy.init(args=[])
    node = Probe(args.duration)
    while rclpy.ok() and (node.started is None or
                          time.monotonic() - node.started < args.duration):
        rclpy.spin_once(node, timeout_sec=0.1)
    clock_sim = node.clock[-1][0] - node.clock[0][0] if len(node.clock) > 1 else None
    clock_wall = node.clock[-1][1] - node.clock[0][1] if len(node.clock) > 1 else None
    cloud_wall, cloud_sim = node.rate(node.clouds)
    image_wall, image_sim = node.rate(node.images)
    result = {
        "duration_wall_s": round(clock_wall, 3) if clock_wall else None,
        "clock_messages": len(node.clock),
        "sim_span_s": round(clock_sim, 3) if clock_sim else None,
        "rtf": round(clock_sim / clock_wall, 4) if clock_sim and clock_wall else None,
        "points": {
            "messages": len(node.clouds),
            "wall_hz": cloud_wall,
            "sim_hz": cloud_sim,
            "points_range": [min(e[2] for e in node.clouds),
                             max(e[2] for e in node.clouds)] if node.clouds else None,
        },
        "rgb": {
            "messages": len(node.images),
            "wall_hz": image_wall,
            "sim_hz": image_sim,
        },
    }
    text = json.dumps(result, indent=2)
    print(text)
    if args.output:
        from pathlib import Path
        Path(args.output).write_text(text + "\n")
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
