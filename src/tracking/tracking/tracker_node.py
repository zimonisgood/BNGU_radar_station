#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
tracker_node.py — 聚类目标跟踪（卡尔曼 + 状态机）。

输入:
  /segment/cluster_array (radar_interfaces/msg/ClusterArray)

输出:
  /tracking/tracks      (radar_interfaces/msg/TrackArray)
  /target/position      (radar_interfaces/msg/TargetPosition)

状态机:
  TENTATIVE -> STATIONARY / DYNAMIC
  DYNAMIC   <-> STATIONARY
  any confirmed -> COASTING -> LOST -> 恢复或删除

设计目标:
  - 机器人一开始静止，不因为“静止”被永久删除；
  - 机器人短时漏检/遮挡，用预测位置顶住；
  - 长时间丢失后保留 ID 一段时间，便于 re-ID；
  - 从未运动过的静态候选默认不占主目标，但保留在 /tracking/tracks。
"""

import array
import json
import math
import time
from collections import Counter

import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType, JumpThreshold
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseWithCovariance, TwistWithCovariance
from std_msgs.msg import String

if __package__:
    from .association import assign
else:
    from association import assign
from radar_interfaces.msg import (
    ClusterArray,
    TargetPosition,
    Track as TrackMsg,
    TrackArray,
)


class State:
    TENTATIVE = "TENTATIVE"
    STATIONARY = "STATIONARY"
    DYNAMIC = "DYNAMIC"
    COASTING = "COASTING"
    LOST = "LOST"


def state_priority(state):
    return {
        State.DYNAMIC: 3,
        State.COASTING: 2,
        State.STATIONARY: 1,
    }.get(state, 0)


class Track:
    _next_id = 1

    def __init__(self, cluster, stamp, params):
        self.id = Track._next_id
        Track._next_id += 1

        self.x = np.array([
            float(cluster.centroid.x),
            float(cluster.centroid.y),
            float(cluster.centroid.z),
            0.0, 0.0, 0.0,
        ], dtype=float)
        self.P = np.diag([0.2, 0.2, 0.2, 0.5, 0.5, 0.5])

        self.state = State.TENTATIVE
        self.hits = 1
        self.misses = 0
        self.moved_before = False
        self.motion_hits = 0

        self.created_stamp = stamp
        self.last_stamp = stamp
        self.last_measurement_stamp = stamp
        self.static_since = stamp
        self.lost_since = None
        self.coast_since = None

        self.birth_measurement = np.array([
            float(cluster.centroid.x),
            float(cluster.centroid.y),
            float(cluster.centroid.z),
        ])
        self.last_measurement = self.birth_measurement.copy()
        self.point_count = int(cluster.point_count)
        self.dimensions = np.array([
            float(cluster.dimensions.x),
            float(cluster.dimensions.y),
            float(cluster.dimensions.z),
        ])
        self.deleted = False

    # ------------------------------------------------------------------
    def predict(self, stamp, params):
        dt = stamp - self.last_stamp
        if not math.isfinite(dt) or dt <= 0.0:
            return

        F = np.eye(6)
        F[0, 3] = dt
        F[1, 4] = dt
        F[2, 5] = dt

        q = float(params["process_noise"])
        Q = np.zeros((6, 6))
        for i in range(3):
            Q[i, i] = q * dt ** 4 / 4.0
            Q[i, i + 3] = q * dt ** 3 / 2.0
            Q[i + 3, i] = q * dt ** 3 / 2.0
            Q[i + 3, i + 3] = q * dt ** 2

        self.x = F @ self.x
        self.P = F @ self.P @ F.T + Q
        self.last_stamp = stamp

    def _to_dynamic(self, stamp):
        self.state = State.DYNAMIC
        self.moved_before = True
        self.static_since = None
        self.lost_since = None
        self.coast_since = None
        self.motion_hits = 0

    def update(self, cluster, stamp, params):
        z = np.array([
            float(cluster.centroid.x),
            float(cluster.centroid.y),
            float(cluster.centroid.z),
        ])
        disp = float(np.linalg.norm(z - self.last_measurement))

        cov = list(cluster.covariance)
        min_noise = float(params["measurement_noise"])
        R = np.diag([
            max(float(cov[0]), min_noise),
            max(float(cov[4]), min_noise),
            max(float(cov[8]), min_noise),
        ])
        H = np.zeros((3, 6))
        H[:3, :3] = np.eye(3)

        S = H @ self.P @ H.T + R
        K = np.linalg.solve(S, H @ self.P).T
        self.x = self.x + K @ (z - H @ self.x)
        reduction = np.eye(6) - K @ H
        self.P = reduction @ self.P @ reduction.T + K @ R @ K.T
        self.P = (self.P + self.P.T) * 0.5

        self.hits += 1
        self.misses = 0
        self.last_measurement = z
        self.last_measurement_stamp = stamp
        self.point_count = int(cluster.point_count)
        self.dimensions = np.array([
            float(cluster.dimensions.x),
            float(cluster.dimensions.y),
            float(cluster.dimensions.z),
        ])

        speed = float(np.linalg.norm(self.x[3:6]))
        birth_disp = float(np.linalg.norm(z - self.birth_measurement))
        motion_now = (
            speed >= float(params["dynamic_enter_speed"]) or
            disp >= float(params["dynamic_enter_distance"])
        )
        motion_birth = birth_disp >= float(params["dynamic_enter_distance"])

        if motion_now:
            self.motion_hits += 1
        else:
            self.motion_hits = 0

        if self.state == State.TENTATIVE:
            if self.hits >= int(params["confirm_hits"]):
                confirm = int(params["dynamic_confirm_frames"])
                if self.motion_hits >= confirm or motion_birth:
                    self._to_dynamic(stamp)
                else:
                    self.state = State.STATIONARY
                    self.static_since = stamp
        elif self.state == State.STATIONARY:
            if self.motion_hits >= int(params["dynamic_confirm_frames"]):
                self._to_dynamic(stamp)
        elif self.state == State.DYNAMIC:
            if (not motion_now and
                    speed < float(params["static_enter_speed"])):
                if self.static_since is None:
                    self.static_since = stamp
                elif stamp - self.static_since >= float(
                        params["static_enter_time"]):
                    self.state = State.STATIONARY
                    self.motion_hits = 0
            else:
                self.static_since = None
        elif self.state in (State.COASTING, State.LOST):
            self.lost_since = None
            self.coast_since = None
            if self.moved_before or motion_now:
                self._to_dynamic(stamp)
            else:
                self.state = State.STATIONARY
                self.static_since = stamp
                self.motion_hits = 0

    def miss(self, stamp, params):
        self.misses += 1
        if self.state == State.TENTATIVE:
            if self.misses > int(params["tentative_max_misses"]):
                self.deleted = True
        elif self.state in (State.DYNAMIC, State.STATIONARY):
            self.state = State.COASTING
            self.coast_since = stamp
        elif self.state == State.COASTING:
            if self.misses > int(params["max_coast_frames"]):
                self.state = State.LOST
                self.lost_since = stamp
        elif self.state == State.LOST:
            if (self.lost_since is not None and
                    stamp - self.lost_since > float(params["lost_keep_time"])):
                self.deleted = True

    # ------------------------------------------------------------------
    def association_gate(self, params):
        """正常 track 用固定 gate；LOST 后用放大/协方差自适应 gate。"""
        gate = float(params["gate_distance"])
        if self.state != State.LOST:
            return gate

        scaled = gate * float(params["lost_gate_scale"])
        sigma = 0.0
        try:
            eigvals = np.linalg.eigvalsh(self.P[:3, :3])
            sigma = math.sqrt(max(float(eigvals[-1]), 0.0))
        except np.linalg.LinAlgError:
            sigma = 0.0
        covariance_gate = gate + float(params["lost_gate_sigma"]) * sigma
        gate = max(scaled, covariance_gate)
        return min(gate, float(params["lost_gate_max"]))

    # ------------------------------------------------------------------
    def publishable(self, params):
        if self.state == State.DYNAMIC:
            return True
        if self.state in (State.STATIONARY, State.COASTING):
            return (self.moved_before or
                    bool(params["publish_stationary_targets"]))
        return False

    def confidence(self):
        if self.state == State.TENTATIVE:
            return 0.3
        if self.state == State.DYNAMIC:
            return min(1.0, 0.5 + 0.1 * self.hits)
        if self.state == State.STATIONARY:
            return 0.5 if self.moved_before else 0.3
        if self.state == State.COASTING:
            return max(0.1, 0.8 - 0.05 * self.misses)
        return 0.0


def make_pose(track):
    pose = PoseWithCovariance()
    pose.pose.position.x = float(track.x[0])
    pose.pose.position.y = float(track.x[1])
    pose.pose.position.z = float(track.x[2])
    pose.pose.orientation.w = 1.0
    cov = [0.0] * 36
    for i in range(3):
        for j in range(3):
            cov[i * 6 + j] = float(track.P[i, j])
    pose.covariance = array.array("d", cov)
    return pose


def make_twist(track):
    twist = TwistWithCovariance()
    twist.twist.linear.x = float(track.x[3])
    twist.twist.linear.y = float(track.x[4])
    twist.twist.linear.z = float(track.x[5])
    cov = [0.0] * 36
    for i in range(3):
        for j in range(3):
            cov[i * 6 + j] = float(track.P[3 + i, 3 + j])
    twist.covariance = array.array("d", cov)
    return twist


class TrackerNode(Node):
    def __init__(self):
        super().__init__("tracker_node")

        self.p = {
            "input_topic": self.declare_parameter(
                "input_topic", "/segment/cluster_array").value,
            "tracks_topic": self.declare_parameter(
                "tracks_topic", "/tracking/tracks").value,
            "target_topic": self.declare_parameter(
                "target_topic", "/target/position").value,
            "gate_distance": self.declare_parameter(
                "gate_distance", 0.8).value,
            "lost_gate_scale": self.declare_parameter(
                "lost_gate_scale", 2.0).value,
            "lost_gate_sigma": self.declare_parameter(
                "lost_gate_sigma", 2.0).value,
            "lost_gate_max": self.declare_parameter(
                "lost_gate_max", 2.5).value,
            "confirm_hits": self.declare_parameter(
                "confirm_hits", 3).value,
            "tentative_max_misses": self.declare_parameter(
                "tentative_max_misses", 2).value,
            "max_coast_frames": self.declare_parameter(
                "max_coast_frames", 10).value,
            "lost_keep_time": self.declare_parameter(
                "lost_keep_time", 5.0).value,
            "dynamic_enter_speed": self.declare_parameter(
                "dynamic_enter_speed", 0.2).value,
            "dynamic_enter_distance": self.declare_parameter(
                "dynamic_enter_distance", 0.15).value,
            "dynamic_confirm_frames": self.declare_parameter(
                "dynamic_confirm_frames", 2).value,
            "static_enter_speed": self.declare_parameter(
                "static_enter_speed", 0.1).value,
            "static_enter_time": self.declare_parameter(
                "static_enter_time", 2.0).value,
            "publish_stationary_targets": self.declare_parameter(
                "publish_stationary_targets", False).value,
            "process_noise": self.declare_parameter(
                "process_noise", 0.5).value,
            "measurement_noise": self.declare_parameter(
                "measurement_noise", 0.02).value,
            "max_tracks": self.declare_parameter(
                "max_tracks", 20).value,
            # 只把机器人活动区域内的簇送入 tracker。
            # 阶段 0 实测机器人区域:
            #   x 1.8..3.3, y -0.8..0.8, z 0.3..0.9 (livox_frame)
            "target_roi_enabled": self.declare_parameter(
                "target_roi_enabled", True).value,
            "target_x_min": self.declare_parameter(
                "target_x_min", 1.8).value,
            "target_x_max": self.declare_parameter(
                "target_x_max", 3.3).value,
            "target_y_min": self.declare_parameter(
                "target_y_min", -0.8).value,
            "target_y_max": self.declare_parameter(
                "target_y_max", 0.8).value,
            "target_z_min": self.declare_parameter(
                "target_z_min", 0.3).value,
            "target_z_max": self.declare_parameter(
                "target_z_max", 0.9).value,
        }
        self.expected_frame = self.declare_parameter("expected_frame", "").value
        self.association_method = self.declare_parameter("association_method", "greedy").value
        self.unmatched_cost = self.declare_parameter("unmatched_cost", 1.0).value
        self.input_timeout = self.declare_parameter("input_timeout", 0.6).value
        self.max_measurement_age = self.declare_parameter("max_measurement_age", 0.0).value
        self.max_future_offset = self.declare_parameter("max_future_offset", 0.05).value
        if self.association_method not in ("greedy", "hungarian"):
            raise ValueError("association_method must be greedy or hungarian")
        if not math.isfinite(self.unmatched_cost) or self.unmatched_cost <= 0.0:
            raise ValueError("unmatched_cost must be positive and finite")
        self.use_sim_time = self.get_parameter("use_sim_time").value
        self.last_header = None
        self.last_receive = None
        self.input_lost = False
        self.last_input_stamp_ns = None
        self.tracks = []
        self.state_log = {}

        qos = QoSProfile(depth=10)
        qos.history = HistoryPolicy.KEEP_LAST
        qos.reliability = ReliabilityPolicy.RELIABLE

        self.tracks_pub = self.create_publisher(
            TrackArray, self.p["tracks_topic"], qos)
        self.target_pub = self.create_publisher(
            TargetPosition, self.p["target_topic"], qos)
        self.diagnostics_pub = self.create_publisher(String, "/tracking/events", qos)
        self.jump_handle = self.get_clock().create_jump_callback(
            JumpThreshold(min_forward=None, min_backward=Duration(nanoseconds=-1),
                          on_clock_change=True),
            post_callback=self.on_clock_jump)
        if self.input_timeout > 0:
            watchdog_clock = (self.get_clock() if self.use_sim_time
                              else Clock(clock_type=ClockType.STEADY_TIME))
            self.watchdog_timer = self.create_timer(
                min(0.1, self.input_timeout / 2.0), self.watchdog, clock=watchdog_clock)
        self.sub = self.create_subscription(
            ClusterArray, self.p["input_topic"], self.cluster_callback, qos)

        self.get_logger().info(
            "tracker 已启动: 输入=%s tracks=%s target=%s" % (
                self.p["input_topic"], self.p["tracks_topic"],
                self.p["target_topic"]))
        self.get_logger().info(
            "参数: gate=%.2fm confirm=%d coast=%d static=%.1fs "
            "publish_stationary=%s" % (
                self.p["gate_distance"], self.p["confirm_hits"],
                self.p["max_coast_frames"], self.p["static_enter_time"],
                self.p["publish_stationary_targets"]))

    # ------------------------------------------------------------------
    def cluster_callback(self, msg):
        if self.expected_frame and msg.header.frame_id != self.expected_frame:
            self.reject("FRAME_MISMATCH")
            return
        stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if stamp_ns <= 0 or (self.last_input_stamp_ns is not None and
                             stamp_ns <= self.last_input_stamp_ns):
            self.reject("INVALID_OR_NONINCREASING_STAMP")
            return
        if self.max_measurement_age > 0:
            age = (self.get_clock().now().nanoseconds - stamp_ns) * 1e-9
            if age > self.max_measurement_age or age < -self.max_future_offset:
                self.reject("STALE_OR_FUTURE_STAMP")
                return

        stamp = stamp_ns * 1e-9
        if self.input_lost:
            self.event("INPUT_RESTORED")
        self.input_lost = False
        self.last_input_stamp_ns = stamp_ns
        self.last_header = msg.header
        self.last_receive = self.receive_clock()
        keep_time = float(self.p["lost_keep_time"])
        self.tracks = [
            track for track in self.tracks
            if track.lost_since is None or stamp - track.lost_since <= keep_time
        ]
        for track in self.tracks:
            track.predict(stamp, self.p)

        clusters = [
            cluster for cluster in msg.clusters
            if all(math.isfinite(value) for value in (
                cluster.centroid.x, cluster.centroid.y, cluster.centroid.z,
                cluster.dimensions.x, cluster.dimensions.y, cluster.dimensions.z,
                cluster.covariance[0], cluster.covariance[4], cluster.covariance[8]))
        ]
        if self.p["target_roi_enabled"]:
            clusters = [
                c for c in clusters
                if self.in_target_roi(
                    c.centroid.x, c.centroid.y, c.centroid.z)
            ]

        self.associate(clusters, stamp)
        self.tracks = [t for t in self.tracks if not t.deleted]

        if len(self.tracks) > int(self.p["max_tracks"]):
            self.tracks.sort(
                key=lambda t: (state_priority(t.state), t.hits), reverse=True)
            del self.tracks[int(self.p["max_tracks"]):]

        self.publish(msg.header, stamp)
        self.log_state_changes()
        self.log_summary()

    def in_target_roi(self, x, y, z):
        p = self.p
        return (p["target_x_min"] <= x <= p["target_x_max"] and
                p["target_y_min"] <= y <= p["target_y_max"] and
                p["target_z_min"] <= z <= p["target_z_max"])

    def receive_clock(self):
        if self.use_sim_time:
            return self.get_clock().now().nanoseconds * 1e-9
        return time.monotonic()

    def event(self, reason, track_id=None):
        msg = String()
        msg.data = json.dumps(dict(reason=reason, track_id=track_id,
                                  stamp_ns=self.get_clock().now().nanoseconds))
        self.diagnostics_pub.publish(msg)

    def reject(self, reason):
        self.get_logger().warning(reason, throttle_duration_sec=2.0)

    def on_clock_jump(self, _jump):
        previous = self.last_header
        self.tracks.clear()
        self.state_log.clear()
        self.last_input_stamp_ns = None
        self.last_header = None
        self.last_receive = None
        self.input_lost = False
        if previous is not None:
            self.event("CLOCK_RESET")
            self.publish_invalid_position(previous)

    def publish_invalid_position(self, previous):
        header = type(previous)()
        header.frame_id = previous.frame_id
        header.stamp = self.get_clock().now().to_msg()
        self.publish(header, self.get_clock().now().nanoseconds * 1e-9, force_invalid=True)

    def watchdog(self):
        if self.input_lost or self.last_receive is None:
            return
        if self.receive_clock() - self.last_receive <= self.input_timeout:
            return
        self.input_lost = True
        self.tracks = [track for track in self.tracks if track.state != State.TENTATIVE]
        for track in self.tracks:
            if track.state != State.LOST:
                track.state = State.LOST
                track.lost_since = track.last_measurement_stamp
        self.event("INPUT_TIMEOUT")
        self.publish_invalid_position(self.last_header)

    def associate(self, clusters, stamp):
        costs = np.full((len(self.tracks), len(clusters)), np.inf)
        for ti, track in enumerate(self.tracks):
            gate = track.association_gate(self.p)
            for ci, cluster in enumerate(clusters):
                delta = np.array([cluster.centroid.x, cluster.centroid.y, cluster.centroid.z]) - track.x[:3]
                distance = float(np.linalg.norm(delta))
                if gate <= 0 or distance > gate:
                    continue
                if self.association_method == "greedy":
                    costs[ti, ci] = distance
                    continue
                # Short-term vertical centroid changes are less informative than planar motion.
                planar_cost = (delta[0] ** 2 + delta[1] ** 2 + 0.25 * delta[2] ** 2) / gate ** 2
                costs[ti, ci] = 0.9 * planar_cost + (0.08 if track.state == State.TENTATIVE else 0.0)

        # Greedy retains the original metric ordering and Euclidean gate.
        unmatched = self.unmatched_cost if self.association_method == "hungarian" else np.finfo(float).max
        pairs = assign(costs, self.association_method, unmatched)
        used_tracks = {ti for ti, _ in pairs}
        used_clusters = {ci for _, ci in pairs}
        for ti, ci in pairs:
            track = self.tracks[ti]
            recovering = track.state in (State.COASTING, State.LOST)
            track.update(clusters[ci], stamp, self.p)
            if recovering:
                self.event("REACQUIRED", track.id)

        for ti, track in enumerate(self.tracks):
            if ti not in used_tracks and not track.deleted:
                track.miss(stamp, self.p)

        for ci, cluster in enumerate(clusters):
            if ci not in used_clusters:
                track = Track(cluster, stamp, self.p)
                self.tracks.append(track)
                self.get_logger().info(
                    "新 track %d: center=(%.2f, %.2f, %.2f) points=%d" % (
                        track.id, cluster.centroid.x,
                        cluster.centroid.y, cluster.centroid.z,
                        cluster.point_count))
                self.state_log[track.id] = State.TENTATIVE

    # ------------------------------------------------------------------
    def select_primary(self):
        candidates = [
            t for t in self.tracks
            if t.publishable(self.p) and
            self.in_target_roi(t.x[0], t.x[1], t.x[2])
        ]
        if not candidates:
            return None
        candidates.sort(
            key=lambda t: (state_priority(t.state), t.confidence(), t.hits),
            reverse=True)
        return candidates[0]

    def publish(self, header, stamp, force_invalid=False):
        track_array = TrackArray()
        track_array.header = header

        for track in self.tracks:
            item = TrackMsg()
            item.header = header
            item.id = int(track.id)
            item.status = track.state
            item.pose = make_pose(track)
            item.twist = make_twist(track)
            item.confidence = float(track.confidence())
            item.hits = int(track.hits)
            item.misses = int(track.misses)
            item.moved_before = bool(track.moved_before)
            item.point_count = int(track.point_count)
            item.dimensions.x = float(track.dimensions[0])
            item.dimensions.y = float(track.dimensions[1])
            item.dimensions.z = float(track.dimensions[2])
            track_array.tracks.append(item)
        self.tracks_pub.publish(track_array)

        target = TargetPosition()
        target.header = header
        primary = None if force_invalid else self.select_primary()
        if primary is None:
            target.valid = False
            target.status = "NONE"
            target.source = "none"
            target.track_id = 0
            target.confidence = 0.0
            target.pose = PoseWithCovariance()
            target.pose.covariance = array.array("d", [0.0] * 36)
            target.pose.pose.orientation.w = 1.0
            target.twist = TwistWithCovariance()
            target.twist.covariance = array.array("d", [0.0] * 36)
        else:
            target.valid = True
            target.status = primary.state
            target.source = "lidar"
            target.track_id = int(primary.id)
            target.pose = make_pose(primary)
            target.twist = make_twist(primary)
            target.confidence = float(primary.confidence())
        self.target_pub.publish(target)

    # ------------------------------------------------------------------
    def log_state_changes(self):
        active_ids = {track.id for track in self.tracks}
        self.state_log = {key: value for key, value in self.state_log.items() if key in active_ids}
        for track in self.tracks:
            previous = self.state_log.get(track.id)
            if previous != track.state:
                self.get_logger().info(
                    "track %d: %s -> %s center=(%.2f, %.2f, %.2f) "
                    "moved_before=%s" % (
                        track.id, previous, track.state,
                        track.x[0], track.x[1], track.x[2],
                        track.moved_before))
                self.state_log[track.id] = track.state

    def log_summary(self):
        counts = Counter(t.state for t in self.tracks)
        primary = self.select_primary()
        target_text = (
            f"id={primary.id} {primary.state}" if primary else "none")
        self.get_logger().info(
            "tracks=%d TENTATIVE=%d STATIONARY=%d DYNAMIC=%d "
            "COASTING=%d LOST=%d target=%s" % (
                len(self.tracks),
                counts.get(State.TENTATIVE, 0),
                counts.get(State.STATIONARY, 0),
                counts.get(State.DYNAMIC, 0),
                counts.get(State.COASTING, 0),
                counts.get(State.LOST, 0),
                target_text),
            throttle_duration_sec=2.0)


def main(args=None):
    rclpy.init(args=args)
    node = TrackerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
