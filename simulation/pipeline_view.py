#!/usr/bin/env python3
"""把雷达、融合和仲裁消息转换成 Foxglove/RViz 标记，不反馈到算法。"""
import math

import rclpy
from rclpy.node import Node
from builtin_interfaces.msg import Duration
from nav_msgs.msg import Odometry
from visualization_msgs.msg import Marker, MarkerArray
from radar_interfaces.msg import ResolvedTargetArray, TargetPosition, TrackArray


class PipelineView(Node):
    def __init__(self):
        super().__init__('pipeline_view')
        self.timeout = self.declare_parameter('timeout', 1.0).value
        self.cache = {}
        self.marker_publishers = {name: self.create_publisher(MarkerArray, f'/visualization/{name}', 1)
                           for name in ('lidar', 'fused', 'selected', 'truth')}
        self.create_subscription(TrackArray, '/tracking/tracks',
                                 lambda m: self.receive('lidar', m), 10)
        self.create_subscription(ResolvedTargetArray, '/target/fused_array',
                                 lambda m: self.receive('fused', m), 10)
        self.create_subscription(TargetPosition, '/target/selected',
                                 lambda m: self.receive('selected', m), 10)
        # 此话题由 Gazebo 模型位姿生成，独立于轮速里程计和感知结果。
        self.create_subscription(Odometry, '/simulation/R3/odometry',
                                 lambda m: self.receive('truth', m), 10)
        self.create_timer(0.1, self.publish)

    def receive(self, source, msg):
        self.cache[source] = msg

    @staticmethod
    def objects(source, msg):
        if source == 'truth':
            yield 3, msg.pose.pose, 'Gazebo R3 truth', False
        elif source == 'lidar':
            for t in msg.tracks:
                if t.status != 'LOST':
                    yield t.id, t.pose.pose, f'LiDAR #{t.id} {t.status}', t.status == 'COASTING'
        elif source == 'fused':
            for t in msg.targets:
                if t.target.valid:
                    identity = f'{t.team}{t.robot_id}' if t.identity_valid else '?'
                    yield t.target.track_id, t.target.pose.pose, f'Fused {identity} #{t.target.track_id} {t.target.status}', t.target.status == 'COASTING'
        elif msg.valid:
            yield msg.track_id, msg.pose.pose, f'Selected #{msg.track_id} {msg.source} {msg.status}', msg.status == 'COASTING'

    def publish(self):
        now = self.get_clock().now()
        for source, publisher in self.marker_publishers.items():
            clear = Marker(action=Marker.DELETEALL)
            array = MarkerArray(markers=[clear])
            msg = self.cache.get(source)
            if msg is not None:
                stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
                age = now.nanoseconds * 1e-9 - stamp
                if msg.header.frame_id and 0 <= age <= self.timeout:
                    for identity, pose, label, prediction in self.objects(source, msg):
                        p = pose.position
                        if not all(math.isfinite(v) for v in (p.x, p.y, p.z)):
                            continue
                        color = {'lidar': (0.1, 0.9, 1.0), 'fused': (1.0, 0.55, 0.05),
                                 'selected': (0.1, 1.0, 0.3), 'truth': (1.0, 1.0, 1.0)}[source]
                        for text in (False, True):
                            marker = Marker()
                            marker.header = msg.header
                            marker.ns = source + ('_label' if text else '_position')
                            marker.id = int(identity)
                            marker.type = Marker.TEXT_VIEW_FACING if text else Marker.SPHERE
                            marker.pose.position.x, marker.pose.position.y = p.x, p.y
                            marker.pose.position.z = p.z + ({'lidar': .7, 'fused': 1.2, 'selected': 1.7, 'truth': 2.2}[source] if text else 0)
                            marker.pose.orientation.w = 1.0
                            marker.scale.x = marker.scale.y = .32 if source != 'selected' else .48
                            marker.scale.z = .22 if text else marker.scale.x
                            marker.color.r, marker.color.g, marker.color.b = color
                            marker.color.a = .45 if prediction else 1.0
                            marker.lifetime = Duration(nanosec=300_000_000)
                            marker.text = f'{label}\n({p.x:.3f}, {p.y:.3f}, {p.z:.3f}) m'
                            array.markers.append(marker)
            publisher.publish(array)


def main():
    rclpy.init()
    node = PipelineView()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
