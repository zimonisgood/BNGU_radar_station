"""Validate candidate slots before defining any season-specific transport."""

from collections import Counter
import json
import math

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from radar_interfaces.msg import ResolvedTargetArray
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


def age(now, stamp):
    return (now - stamp.sec * 1_000_000_000 - stamp.nanosec) * 1e-9


def validate_slots(message, now, frame, max_age, bounds):
    if message is None or not 0 <= age(now, message.header.stamp) <= max_age:
        return {}, {"array_unavailable": 1}
    if message.header.frame_id != frame:
        return {}, {"array_frame": 1}
    slots = {}
    rejected = Counter()
    counts = Counter((item.team, item.robot_id) for item in message.targets if item.identity_valid)
    tracks = Counter(item.target.track_id for item in message.targets)
    for item in message.targets:
        target = item.target
        point = target.pose.pose.position
        key = (item.team, item.robot_id)
        if not item.identity_valid or item.team not in ("R", "B") or not 1 <= item.robot_id <= 7:
            rejected["unknown_identity"] += 1
        elif counts[key] != 1:
            rejected["duplicate_identity"] += 1
        elif tracks[target.track_id] != 1:
            rejected["duplicate_track"] += 1
        elif not (0 <= item.identity_confidence <= 1 and 0 <= target.confidence <= 1):
            rejected["invalid_confidence"] += 1
        elif (not target.valid or not target.track_id or target.header.frame_id != frame
              or not 0 <= age(now, target.header.stamp) <= max_age
              or not 0 <= age(now, item.identity_stamp) <= max_age):
            rejected["invalid_or_stale_target"] += 1
        elif (not math.isfinite(point.x) or not math.isfinite(point.y)
              or (bounds and not (bounds[0] <= point.x <= bounds[1]
                                 and bounds[2] <= point.y <= bounds[3]))):
            rejected["out_of_range"] += 1
        else:
            slots[f"{item.team}{item.robot_id}"] = {"track_id": target.track_id,
                                                  "x_m": point.x, "y_m": point.y}
    return slots, dict(rejected)


class RefereeBridge(Node):
    def __init__(self):
        super().__init__("referee_bridge")
        if not self.declare_parameter("dry_run", True).value:
            raise ValueError("Hardware transport requires a confirmed deployment protocol")
        self.frame = self.declare_parameter("expected_frame", "field").value
        self.max_age = self.declare_parameter("max_age", 0.6).value
        limits = self.declare_parameter("bounds", [0.0, 0.0, 0.0, 0.0]).value
        if not math.isfinite(self.max_age) or self.max_age <= 0:
            raise ValueError("max_age must be positive and finite")
        if len(limits) != 4 or not all(math.isfinite(x) for x in limits):
            raise ValueError("bounds must contain four finite numbers")
        if any(limits) and not (limits[0] < limits[1] and limits[2] < limits[3]):
            raise ValueError("bounds lower limits must precede upper limits")
        self.bounds = limits if any(limits) else None
        self.latest = None
        self.last_clock = None
        self.pub = self.create_publisher(DiagnosticArray, "/referee/dry_run", 10)
        self.create_subscription(ResolvedTargetArray, "/target/selected_array", self.receive, 10)
        self.create_timer(0.2, self.tick)

    def clock(self):
        now = self.get_clock().now().nanoseconds
        if self.last_clock is not None and now < self.last_clock:
            self.latest = None
        self.last_clock = now
        return now

    def receive(self, message):
        now = self.clock()
        message_age = age(now, message.header.stamp)
        if (message.header.frame_id == self.frame and 0 <= message_age <= self.max_age
                and (self.latest is None or message_age < age(now, self.latest.header.stamp))):
            self.latest = message

    def tick(self):
        now = self.clock()
        slots, rejected = validate_slots(
            self.latest, now, self.frame, self.max_age, self.bounds)
        report = DiagnosticArray()
        report.header.stamp = self.get_clock().now().to_msg()
        report.header.frame_id = self.frame
        report.status = [DiagnosticStatus(
            level=DiagnosticStatus.WARN, name="referee_bridge", message="PROTOCOL_UNCONFIRMED",
            values=[
                KeyValue(key="mode", value="dry_run"),
                KeyValue(key="bounds_configured", value=str(self.bounds is not None)),
                KeyValue(key="slots", value=json.dumps(slots, sort_keys=True)),
                KeyValue(key="rejected", value=json.dumps(rejected, sort_keys=True)),
            ])]
        self.pub.publish(report)


def main(args=None):
    rclpy.init(args=args)
    node = RefereeBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
