"""检查西侧双车场景的雷达、相机车号与融合结果，可在独立终端运行。"""
import argparse
from collections import Counter, defaultdict
import math
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from radar_interfaces.msg import (
    CameraDetectionArray, ClusterArray, ResolvedTargetArray, TargetPosition, TrackArray,
)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--duration", type=float, default=20)
    args = parser.parse_args()
    topics = {
        "/livox/lidar": PointCloud2,
        "/registration/icp": PointCloud2,
        "/segment/cluster_array": ClusterArray,
        "/tracking/tracks": TrackArray,
        "/camera/detections": CameraDetectionArray,
        "/target/fused_array": ResolvedTargetArray,
        "/target/selected": TargetPosition,
        "/target/selected_array": ResolvedTargetArray,
    }
    stamps = defaultdict(set)
    errors = Counter()

    def receive(topic, msg):
        header = msg.header
        stamp = header.stamp.sec * 10**9 + header.stamp.nanosec
        if stamp <= 0:
            return
        expected = {"/livox/lidar": "lidar_link",
                    "/camera/detections": "camera_optical_frame"}.get(topic, "field")
        if header.frame_id != expected:
            errors[(topic, header.frame_id)] += 1
            return
        stamps[topic].add(stamp)
        def near(point, number):
            return math.hypot(point.x + 2, point.y - {3: -2, 4: 2}[number]) < 0.6

        if topic == "/target/selected" and msg.valid:
            if any(near(msg.pose.pose.position, number) for number in (3, 4)):
                stamps["selected"].add(stamp)
        if topic == "/tracking/tracks":
            for number in (3, 4):
                if any(t.status == "STATIONARY" and near(t.pose.pose.position, number)
                       for t in msg.tracks):
                    stamps[f"track{number}"].add(stamp)
        if topic == "/camera/detections":
            for d in msg.detections:
                if (d.team == "R" and d.robot_id in (3, 4) and d.has_field_position
                        and near(d.field_position, d.robot_id)):
                    stamps[f"camera{d.robot_id}"].add(stamp)
        if topic == "/target/fused_array":
            ids = {t.robot_id for t in msg.targets if t.identity_valid and t.team == "R"
                   and t.robot_id in (3, 4) and t.target.valid
                   and near(t.target.pose.pose.position, t.robot_id)}
            if ids == {3, 4}:
                stamps["both"].add(stamp)

    rclpy.init()
    node = rclpy.create_node("pipeline_probe")
    try:
        for topic, kind in topics.items():
            node.create_subscription(kind, topic, lambda msg, t=topic: receive(t, msg),
                                     qos_profile_sensor_data)
        deadline = time.monotonic() + args.duration
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    aligned = set.intersection(*(stamps[t] for t in (
        "/livox/lidar", "/registration/icp", "/segment/cluster_array", "track3", "track4")))
    print(f"相机定位 R3 共 {len(stamps['camera3'])} 帧，R4 共 {len(stamps['camera4'])} 帧")
    print(f"雷达同时跟踪两车 {len(aligned)} 帧，融合同时匹配两车 {len(stamps['both'])} 帧")
    missing = [t for t in topics if not stamps[t]]
    if missing:
        print("没有收到有效数据：", *missing)
    if errors:
        print("坐标系错误：", dict(errors))
    if (errors or missing or len(aligned) < 3 or len(stamps["selected"]) < 3
            or not all(stamps[key] for key in ("camera3", "camera4", "both"))):
        raise SystemExit("双车检查未通过，请查看上面的帧数和报错。")


if __name__ == "__main__":
    main()
