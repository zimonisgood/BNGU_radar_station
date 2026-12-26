#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
track_viz_node.py — 把 TrackArray / TargetPosition 转成 RViz MarkerArray。

发布:
  /tracking/markers (visualization_msgs/MarkerArray)

颜色:
  TENTATIVE 蓝, STATIONARY 黄, DYNAMIC 红,
  COASTING 橙, LOST 灰, 主目标绿色大球。
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from builtin_interfaces.msg import Duration
from visualization_msgs.msg import Marker, MarkerArray
from radar_interfaces.msg import TargetPosition, TrackArray


STATE_COLORS = {
    "TENTATIVE": (0.2, 0.5, 1.0),
    "STATIONARY": (1.0, 1.0, 0.0),
    "DYNAMIC": (1.0, 0.1, 0.1),
    "COASTING": (1.0, 0.5, 0.0),
    "LOST": (0.5, 0.5, 0.5),
}


class TrackVizNode(Node):
    def __init__(self):
        super().__init__("track_viz_node")
        self.tracks_topic = self.declare_parameter(
            "tracks_topic", "/tracking/tracks").value
        self.target_topic = self.declare_parameter(
            "target_topic", "/target/position").value
        self.markers_topic = self.declare_parameter(
            "markers_topic", "/tracking/markers").value
        self.stale_timeout = self.declare_parameter(
            "stale_timeout", 1.0).value
        self.label_scale = self.declare_parameter(
            "label_scale", 0.25).value
        self.label_z_offset = self.declare_parameter(
            "label_z_offset", 0.55).value
        self.target_label_z_offset = self.declare_parameter(
            "target_label_z_offset", 0.75).value
        self.label_stack_step = self.declare_parameter(
            "label_stack_step", 0.12).value

        qos = QoSProfile(depth=10)
        qos.history = HistoryPolicy.KEEP_LAST
        qos.reliability = ReliabilityPolicy.RELIABLE

        self.last_tracks = None
        self.last_target = None
        self.last_tracks_time = 0.0
        self.last_target_time = 0.0

        self.pub = self.create_publisher(
            MarkerArray, self.markers_topic, qos)
        self.create_subscription(
            TrackArray, self.tracks_topic, self.tracks_cb, qos)
        self.create_subscription(
            TargetPosition, self.target_topic, self.target_cb, qos)
        self.create_timer(0.1, self.publish_markers)

        self.get_logger().info(
            f"track viz: {self.tracks_topic} + {self.target_topic} -> "
            f"{self.markers_topic}")

    def tracks_cb(self, msg):
        self.last_tracks = msg
        self.last_tracks_time = self.get_clock().now().nanoseconds * 1e-9

    def target_cb(self, msg):
        self.last_target = msg
        self.last_target_time = self.get_clock().now().nanoseconds * 1e-9

    @staticmethod
    def _color(marker, rgb):
        marker.color.r = float(rgb[0])
        marker.color.g = float(rgb[1])
        marker.color.b = float(rgb[2])
        marker.color.a = 0.85

    def _sphere(self, header, ns, marker_id, pose, rgb, scale):
        marker = Marker()
        marker.header = header
        marker.ns = ns
        marker.id = int(marker_id)
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose = pose
        marker.scale.x = float(scale)
        marker.scale.y = float(scale)
        marker.scale.z = float(scale)
        marker.lifetime = Duration(sec=0, nanosec=300_000_000)
        self._color(marker, rgb)
        return marker

    def _text(self, header, ns, marker_id, pose, text,
              z_offset=0.55, rgb=(1.0, 1.0, 1.0)):
        marker = Marker()
        marker.header = header
        marker.ns = ns
        marker.id = int(marker_id)
        marker.type = Marker.TEXT_VIEW_FACING
        marker.action = Marker.ADD
        marker.pose.position.x = pose.position.x
        marker.pose.position.y = pose.position.y
        marker.pose.position.z = pose.position.z + float(z_offset)
        marker.pose.orientation.w = 1.0
        marker.scale.z = float(self.label_scale)
        marker.color.r = float(rgb[0])
        marker.color.g = float(rgb[1])
        marker.color.b = float(rgb[2])
        marker.color.a = 1.0
        marker.text = text
        marker.lifetime = Duration(sec=0, nanosec=300_000_000)
        return marker

    def publish_markers(self):
        if self.last_tracks is None:
            return

        now = self.get_clock().now().nanoseconds * 1e-9
        header = self.last_tracks.header
        array = MarkerArray()

        clear = Marker()
        clear.header = header
        clear.action = Marker.DELETEALL
        array.markers.append(clear)

        # 数据断了超过 stale_timeout，只保留清理标记
        if not 0 <= now - self.last_tracks_time <= self.stale_timeout:
            self.pub.publish(array)
            return

        target_fresh = (
            self.last_target is not None and
            self.last_target.valid and
            self.last_target.status != "NONE" and
            self.last_target.header.frame_id == header.frame_id and
            0 <= now - self.last_target_time <= self.stale_timeout
        )
        primary_id = self.last_target.track_id if target_fresh else None

        for track in self.last_tracks.tracks:
            pose = track.pose.pose
            is_target = (primary_id is not None and track.id == primary_id)
            if is_target:
                rgb = (0.1, 1.0, 0.2)
                sphere_scale = 0.55
                text = f"TARGET {track.id} {track.status}"
                z_offset = float(self.target_label_z_offset)
                text_rgb = (0.1, 1.0, 0.2)
            else:
                rgb = STATE_COLORS.get(track.status, (1.0, 1.0, 1.0))
                sphere_scale = 0.35
                text = f"{track.id} {track.status}"
                z_offset = (
                    float(self.label_z_offset) +
                    float(self.label_stack_step) * (track.id % 3))
                text_rgb = (1.0, 1.0, 1.0)

            array.markers.append(self._sphere(
                header, "tracks", track.id, pose, rgb, sphere_scale))
            array.markers.append(self._text(
                header, "track_labels", track.id, pose, text,
                z_offset=z_offset, rgb=text_rgb))

        self.pub.publish(array)


def main(args=None):
    rclpy.init(args=args)
    node = TrackVizNode()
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
