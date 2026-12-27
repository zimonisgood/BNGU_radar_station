"""Validate resolved targets and report RMUC 2027 minimap coordinates."""

from collections import Counter
import json
import math
import time

import serial

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from radar_interfaces.msg import ResolvedTargetArray
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from .protocol import encode_frame, project_slots


def age(now, stamp):
    return (now - stamp.sec * 1_000_000_000 - stamp.nanosec) * 1e-9


def validate_slots(message, now, frame, max_age, bounds, identity_timeout=None):
    if identity_timeout is None:
        identity_timeout = max_age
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
              or not 0 <= age(now, item.identity_stamp) <= identity_timeout):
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
        self.dry_run = self.declare_parameter("dry_run", True).value
        self.team = self.declare_parameter("own_team", "").value
        self.port = self.declare_parameter("serial_port", "").value
        self.transform = self.declare_parameter("map_transform", [14.0, 7.5, 0.0]).value
        if len(self.transform) != 3 or not all(map(math.isfinite, self.transform)):
            raise ValueError("map_transform requires finite [x_m, y_m, yaw_deg]")
        if self.dry_run and not self.team:
            self.team = "R"
        if self.team not in ("R", "B") or (not self.dry_run and not self.port):
            raise ValueError("Set own_team to R or B and specify serial_port for live use")
        self.link = None
        self.seq = 0
        self.next_tick = 0.0
        self.retry_at = 0.0
        self.error = ""
        self.frame = self.declare_parameter("expected_frame", "field").value
        self.max_age = self.declare_parameter("max_age", 0.6).value
        self.identity_timeout = self.declare_parameter("identity_timeout", 1.0).value
        if not math.isfinite(self.identity_timeout) or self.identity_timeout <= 0:
            raise ValueError("identity_timeout must be positive and finite")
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
        topic = "/referee/dry_run" if self.dry_run else "/referee/status"
        self.pub = self.create_publisher(DiagnosticArray, topic, 10)
        self.create_subscription(ResolvedTargetArray, "/target/selected_array", self.receive, 10)
        self.received_at = 0.0
        # Live serial uses wall time, independent of /clock speed.
        clock = self.get_clock() if self.dry_run else Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(0.2, self.tick, clock=clock)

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
            self.received_at = time.monotonic()

    def close_link(self):
        if self.link is not None:
            try:
                self.link.close()
            except OSError as exc:
                self.get_logger().warning(str(exc))
            self.link = None

    def destroy_node(self):
        self.close_link()
        return super().destroy_node()

    def transmit(self, packet):
        if time.monotonic() < self.retry_at:
            return False
        try:
            if self.link is None:
                self.link = serial.Serial(self.port, 115200, timeout=0, write_timeout=0.05,
                                          exclusive=True)
            if self.link.write(packet) != len(packet):
                raise serial.SerialException("short write")
            self.error = ""
            return True
        except OSError as exc:
            self.error = str(exc)
            self.get_logger().error(self.error)
            self.close_link()
            self.retry_at = time.monotonic() + 1.0
            return False

    def tick(self):
        if not self.dry_run and time.monotonic() < self.next_tick:
            return
        if not self.dry_run and time.monotonic() - self.received_at > self.max_age:
            self.latest = None
        now = self.clock()
        slots, rejected = validate_slots(
            self.latest, now, self.frame, self.max_age, self.bounds, self.identity_timeout)
        positions, skipped = project_slots(slots, self.transform)
        packet = encode_frame(positions, self.team, self.seq) if positions else b""
        state = "NO_TARGET"
        if packet:
            if self.dry_run or self.transmit(packet):
                state = "PREVIEW" if self.dry_run else "WRITTEN"
                self.seq = (self.seq + 1) % 256
            else:
                state = "SERIAL_ERROR"
        # Space writes even when ROS time jumps or opening the port takes time.
        if not self.dry_run:
            self.next_tick = time.monotonic() + 0.2
            self.timer.reset()
        report = DiagnosticArray()
        report.header.stamp = self.get_clock().now().to_msg()
        report.header.frame_id = self.frame
        report.status = [DiagnosticStatus(
            level=(DiagnosticStatus.ERROR if state == "SERIAL_ERROR" else
                   DiagnosticStatus.OK if packet else DiagnosticStatus.WARN),
            name="referee_bridge", message=state,
            values=[
                KeyValue(key="mode", value="dry_run" if self.dry_run else "serial"),
                KeyValue(key="own_team", value=self.team),
                KeyValue(key="positions_cm", value=json.dumps(positions, sort_keys=True)),
                KeyValue(key="skipped", value=json.dumps(skipped, sort_keys=True)),
                KeyValue(key="frame_hex", value=packet.hex()),
                KeyValue(key="serial_error", value=self.error),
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
