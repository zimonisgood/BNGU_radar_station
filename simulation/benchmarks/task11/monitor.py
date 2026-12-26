"""Record Task11 ROS samples. Large message payloads remain serialized."""
import argparse
import json
import os
import struct
import time
from collections import defaultdict
from pathlib import Path

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from radar_interfaces.msg import CameraDetectionArray, ClusterArray, ResolvedTargetArray, TrackArray
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, PointCloud2
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

TOPICS = {
    '/livox/lidar/points': PointCloud2,
    '/livox/lidar': PointCloud2,
    '/station/camera/pinhole': Image,
    '/task03/clusters': ClusterArray,
    '/segment/cluster_array': ClusterArray,
    '/preprocess/roi': PointCloud2,
    '/preprocess/valid': PointCloud2,
    '/registration/icp': PointCloud2,
    '/registration/foreground': PointCloud2,
    '/preprocess/output': PointCloud2,
    '/camera/image_raw': Image,
    '/camera/detections': CameraDetectionArray,
    '/tracking/tracks': TrackArray,
    '/target/fused_array': ResolvedTargetArray,
    '/target/selected_array': ResolvedTargetArray,
}


def stamp(message):
    return message.sec * 1_000_000_000 + message.nanosec


class Observer(Node):
    def __init__(self):
        super().__init__('task11_observer')
        self.clock = 0
        self.clocks = []
        self.events = defaultdict(list)
        self.outputs = []
        self.diagnostics = defaultdict(list)
        self.create_subscription(Clock, '/clock', self.on_clock, qos_profile_sensor_data)
        for topic, kind in TOPICS.items():
            if os.getenv('TASK11_FULL_PROBE') == '0' and topic in (
                    '/livox/lidar', '/station/camera/pinhole', '/task03/clusters',
                    '/segment/cluster_array'):
                continue
            raw = kind in (PointCloud2, Image)
            self.create_subscription(kind, topic, self.handler(topic, raw),
                                     qos_profile_sensor_data, raw=raw)
        self.create_subscription(DiagnosticStatus, '/camera/diagnostics',
                                 self.handler_diagnostic('camera'), qos_profile_sensor_data)
        for topic in ('/registration/diagnostics', '/registration/background_diagnostics',
                      '/fusion/association'):
            self.create_subscription(DiagnosticArray, topic, self.handler_diagnostic(topic),
                                     qos_profile_sensor_data)

    def on_clock(self, message):
        self.clock = stamp(message.clock)
        self.clocks.append([time.monotonic_ns(), self.clock])

    def handler(self, topic, raw):
        def receive(message):
            wall = time.monotonic_ns()
            if raw:
                # XCDR1 encapsulation ID, followed by Header.stamp sec/nanosec.
                encoding = message[:2]
                if encoding not in (b'\x00\x00', b'\x00\x01'):
                    raise RuntimeError(f'Unexpected CDR encoding for {topic}: {encoding!r}')
                sec, nanosec = struct.unpack_from('<iI' if encoding[1] else '>iI', message, 4)
                stamp_ns = sec * 1_000_000_000 + nanosec
            else:
                stamp_ns = stamp(message.header.stamp)
            self.events[topic].append([wall, self.clock, stamp_ns])
            if topic == '/target/selected_array':
                for item in message.targets:
                    target = item.target
                    self.outputs.append(dict(
                        wall=wall, clock=self.clock, array_stamp=stamp_ns,
                        measurement_stamp=stamp(target.header.stamp),
                        identity_stamp=stamp(item.identity_stamp),
                        source=target.source, track=target.track_id, valid=target.valid,
                        identity_valid=item.identity_valid, id=item.robot_id,
                        measurement_age=item.measurement_age))
        return receive

    def handler_diagnostic(self, topic):
        def receive(message):
            statuses = message.status if isinstance(message, DiagnosticArray) else [message]
            self.diagnostics[topic].append([time.monotonic_ns(), self.clock, [
                dict(name=status.name, message=status.message,
                     values={value.key:value.value for value in status.values})
                for status in statuses]])
        return receive


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('output', type=Path)
    parser.add_argument('stop', type=Path)
    args = parser.parse_args()
    rclpy.init()
    node = Observer()
    try:
        while rclpy.ok() and not args.stop.exists():
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        args.output.write_text(json.dumps(dict(
            clock=node.clocks, events=node.events, outputs=node.outputs,
            diagnostics=node.diagnostics), separators=(',', ':'))+'\n')
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
