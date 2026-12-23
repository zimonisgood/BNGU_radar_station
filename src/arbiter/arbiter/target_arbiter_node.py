#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
target_arbiter_node.py — LiDAR / 相机 / 融合目标仲裁。

正常模式:
  /target/fused 优先（LiDAR + 相机融合后的结果）

降级:
  fused 不可用 -> /target/position (LiDAR)
  LiDAR 不可用 -> /target/camera
  全部不可用   -> /target/selected 发布 valid=false, status=NONE

输出:
  /target/selected        radar_interfaces/msg/TargetPosition
  /target/arbiter_status  std_msgs/msg/String (JSON 调试信息)
"""

import array
import json
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseWithCovariance, TwistWithCovariance
from radar_interfaces.msg import ResolvedTargetArray, TargetPosition, TrackArray

from .multi_target import MultiTarget
from std_msgs.msg import String


PRIORITY = {
    "fused": 3,
    "lidar": 2,
    "camera": 1,
}


class TargetArbiter(Node):
    def __init__(self):
        super().__init__("target_arbiter")
        self.p = {
            "lidar_topic": self.declare_parameter(
                "lidar_topic", "/target/position").value,
            "camera_topic": self.declare_parameter(
                "camera_topic", "/target/camera").value,
            "fused_topic": self.declare_parameter(
                "fused_topic", "/target/fused").value,
            "output_topic": self.declare_parameter(
                "output_topic", "/target/selected").value,
            "status_topic": self.declare_parameter(
                "status_topic", "/target/arbiter_status").value,
            "lidar_timeout": self.declare_parameter(
                "lidar_timeout", 0.4).value,
            "camera_timeout": self.declare_parameter(
                "camera_timeout", 0.4).value,
            "fused_timeout": self.declare_parameter(
                "fused_timeout", 0.4).value,
            "switch_hold": self.declare_parameter(
                "switch_hold", 0.3).value,
            "publish_rate": self.declare_parameter(
                "publish_rate", 10.0).value,
        }

        self.expected_frame = self.declare_parameter("expected_frame", "").value
        self.max_future_age = self.declare_parameter("max_future_age", 0.05).value
        self.min_confidence = self.declare_parameter("min_confidence", 0.0).value
        self.sim_time = self.get_parameter("use_sim_time").value
        self.last_ros_time = self.get_clock().now().nanoseconds
        self.last_stamp = dict.fromkeys(PRIORITY, 0)
        self.switch_reason = "starting"
        self.latest = {
            "fused": None,
            "lidar": None,
            "camera": None,
        }
        self.receive_time = {
            "fused": 0.0,
            "lidar": 0.0,
            "camera": 0.0,
        }
        self.current_source = None
        self.higher_source = None
        self.higher_since = 0.0
        self.last_frame_id = "livox_frame"
        self.multi = MultiTarget(
            self.expected_frame or self.declare_parameter("array_frame", "field").value,
            self.timeout_of("lidar"), self.timeout_of("fused"),
            self.declare_parameter("identity_timeout", 1.0).value)

        qos = QoSProfile(depth=10)
        qos.history = HistoryPolicy.KEEP_LAST
        qos.reliability = ReliabilityPolicy.RELIABLE

        self.pub = self.create_publisher(
            TargetPosition, self.p["output_topic"], qos)
        self.array_pub = self.create_publisher(
            ResolvedTargetArray, "/target/selected_array", qos)
        self.create_subscription(
            TrackArray, "/tracking/tracks", lambda m: self.on_multi("radar", m), qos)
        self.create_subscription(
            ResolvedTargetArray, "/target/fused_array", lambda m: self.on_multi("fusion", m), qos)
        self.status_pub = self.create_publisher(
            String, self.p["status_topic"], qos)

        self.create_subscription(
            TargetPosition, self.p["lidar_topic"],
            lambda m: self.on_target("lidar", m), qos)
        self.create_subscription(
            TargetPosition, self.p["camera_topic"],
            lambda m: self.on_target("camera", m), qos)
        self.create_subscription(
            TargetPosition, self.p["fused_topic"],
            lambda m: self.on_target("fused", m), qos)

        rate = max(float(self.p["publish_rate"]), 1.0)
        self.create_timer(1.0 / rate, self.tick)

        self.get_logger().info(
            "仲裁器已启动: fused=%s lidar=%s camera=%s -> %s" % (
                self.p["fused_topic"], self.p["lidar_topic"],
                self.p["camera_topic"], self.p["output_topic"]))
        self.get_logger().info(
            "timeout: fused=%.2fs lidar=%.2fs camera=%.2fs hold=%.2fs" % (
                self.p["fused_timeout"], self.p["lidar_timeout"],
                self.p["camera_timeout"], self.p["switch_hold"]))

    # ------------------------------------------------------------------
    def update_clock(self):
        ros_now = self.get_clock().now().nanoseconds
        if ros_now < self.last_ros_time:
            self.multi.reset()
            for source in PRIORITY:
                self.latest[source] = None
                self.last_stamp[source] = 0
            self.switch_to(None, "clock_reset")
        self.last_ros_time = ros_now
        return ros_now

    @staticmethod
    def measure_stamp(msg):
        return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec

    def on_multi(self, source, msg):
        self.multi.push(source, msg, self.update_clock())

    def on_target(self, source, msg):
        now = self.update_clock()
        if self.expected_frame:
            stamp = self.measure_stamp(msg)
            if msg.header.frame_id != self.expected_frame:
                return
            if stamp <= self.last_stamp[source] or stamp - now > self.max_future_age * 1e9:
                return
            self.last_stamp[source] = stamp
        self.latest[source] = msg
        self.receive_time[source] = time.monotonic()
        if msg.header.frame_id:
            self.last_frame_id = msg.header.frame_id

    def unavailable_reason(self, source, wall_now):
        msg = self.latest[source]
        if msg is None:
            return "no_input"
        if not msg.valid:
            return "source_invalid"
        if not self.sim_time and wall_now - self.receive_time[source] > self.timeout_of(source):
            return "receive_timeout"
        if not self.expected_frame:
            return None
        age = (self.last_ros_time - self.measure_stamp(msg)) * 1e-9
        if age < -self.max_future_age or age > self.timeout_of(source):
            return "measurement_timeout"
        pose = msg.pose.pose
        twist = msg.twist.twist
        vectors = (pose.position, twist.linear, twist.angular)
        values = [value for vec in vectors for value in (vec.x, vec.y, vec.z)]
        values += [pose.orientation.x, pose.orientation.y, pose.orientation.z,
                   pose.orientation.w, msg.confidence]
        for covariance in (msg.pose.covariance, msg.twist.covariance):
            if any(covariance[index] < 0 for index in (0, 7, 14, 21, 28, 35)):
                return "invalid_covariance"
            values.extend(covariance)
        if not all(math.isfinite(value) for value in values):
            return "non_finite"
        if not self.min_confidence <= msg.confidence <= 1.0:
            return "confidence"
        return None

    def timeout_of(self, source):
        return float(self.p["%s_timeout" % source])

    def available(self, source, now):
        return self.unavailable_reason(source, now) is None

    def choose_candidate(self, now):
        for source in ("fused", "lidar", "camera"):
            if self.available(source, now):
                return source
        return None

    def switch_to(self, source, reason):
        previous = self.current_source
        self.current_source = source
        self.switch_reason = reason
        self.higher_source = None
        self.higher_since = 0.0
        if previous != source:
            self.get_logger().info(
                "仲裁切换: %s -> %s (%s)" % (
                    previous if previous else "none",
                    source if source else "none", reason))

    def update_selection(self, now):
        candidate = self.choose_candidate(now)

        if self.current_source is None:
            if candidate is not None:
                self.switch_to(candidate, "first_available")
            return

        current_ok = self.available(self.current_source, now)
        if not current_ok:
            self.switch_to(candidate, self.unavailable_reason(self.current_source, now))
            return

        if candidate is None or candidate == self.current_source:
            self.higher_source = None
            self.higher_since = 0.0
            return

        candidate_priority = PRIORITY.get(candidate, 0)
        current_priority = PRIORITY.get(self.current_source, 0)
        if candidate_priority > current_priority:
            if self.higher_source != candidate:
                self.higher_source = candidate
                self.higher_since = self.last_ros_time * 1e-9 if self.sim_time else now
            elif (self.last_ros_time * 1e-9 if self.sim_time else now) - self.higher_since >= float(
                    self.p["switch_hold"]):
                self.switch_to(candidate, "higher_priority_stable")
        else:
            # 低优先级源不能抢占当前有效源
            self.higher_source = None
            self.higher_since = 0.0

    # ------------------------------------------------------------------
    def make_invalid(self):
        out = TargetPosition()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = self.expected_frame or self.last_frame_id
        out.valid = False
        out.status = "NONE"
        out.source = "none"
        out.track_id = 0
        out.confidence = 0.0
        out.pose = PoseWithCovariance()
        out.pose.pose.orientation.w = 1.0
        out.pose.covariance = array.array("d", [0.0] * 36)
        out.twist = TwistWithCovariance()
        out.twist.covariance = array.array("d", [0.0] * 36)
        return out

    def make_selected(self, source, msg):
        out = TargetPosition()
        out.header = msg.header
        out.track_id = msg.track_id
        out.pose = msg.pose
        out.twist = msg.twist
        out.confidence = msg.confidence
        out.valid = msg.valid
        out.status = msg.status
        out.source = source
        return out

    def publish_status(self, now, selected_source):
        ages = {}
        available = {}
        for source in ("fused", "lidar", "camera"):
            msg = self.latest[source]
            ages[source] = (
                None if msg is None
                else round(now - self.receive_time[source], 3))
            available[source] = self.available(source, now)
        payload = {
            "selected": selected_source if selected_source else "none",
            "available": available,
            "ages": ages,
            "measurement_ages": {
                source: (None if msg is None else
                         round((self.last_ros_time - self.measure_stamp(msg)) * 1e-9, 3))
                for source, msg in self.latest.items()
            },
            "unavailable_reason": {
                source: self.unavailable_reason(source, now) for source in PRIORITY
            },
            "switch_reason": self.switch_reason,
        }
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self.status_pub.publish(msg)

    def tick(self):
        self.update_clock()
        self.array_pub.publish(self.multi.select(self.get_clock().now().to_msg()))
        now = time.monotonic()
        self.update_selection(now)

        source = self.current_source
        if source is None or not self.available(source, now):
            out = self.make_invalid()
            self.pub.publish(out)
            self.publish_status(now, None)
            return

        out = self.make_selected(source, self.latest[source])
        self.pub.publish(out)
        self.publish_status(now, source)


def main(args=None):
    rclpy.init(args=args)
    node = TargetArbiter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
