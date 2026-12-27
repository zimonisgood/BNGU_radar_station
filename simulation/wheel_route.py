"""Follow field waypoints using wheel velocity commands and measured Gazebo model poses."""
from bisect import bisect_right
import json
import math
import os
import time
from pathlib import Path

from gz.msgs10.model_pb2 import Model
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.twist_pb2 import Twist
from gz.transport13 import Node as TransportNode
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from std_msgs.msg import String


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class WheelRoute(Node):
    def __init__(self):
        super().__init__('wheel_route')
        self.transport = TransportNode()
        self.command = self.transport.advertise('/simulation/R3/cmd_vel', Twist)
        self.truth = self.create_publisher(Odometry, '/simulation/R3/odometry', 10)
        self.status = self.create_publisher(String, '/simulation/route_status', 10)
        self.max_linear = float(self.declare_parameter('max_linear', 0.5).value)
        self.lookahead = float(self.declare_parameter('lookahead', 0.4).value)
        self.stop_radius = float(self.declare_parameter('stop_radius', 0.12).value)
        route_path = self.declare_parameter(
            'route_file', str(Path(__file__).parent / 'routes/east_spawn_route.json')).value
        route = json.loads(Path(route_path).read_text())
        self.waypoints = [tuple(point) for point in route['waypoints']]
        self.arc = [0.0]
        for previous, point in zip(self.waypoints, self.waypoints[1:]):
            self.arc.append(self.arc[-1] + math.dist(previous, point))
        self.stops = sorted(
            (dict(index=int(item['waypoint']), arc=self.arc[int(item['waypoint'])],
                  hold_s=float(item['hold_s'])) for item in route.get('stops', [])),
            key=lambda item: item['index'])
        for stop in self.stops:
            if not 0 <= stop['index'] < len(self.waypoints):
                raise ValueError(f'route stop waypoint out of range: {stop["index"]}')
        self.pose = None
        self.yaw = 0.0
        self.last_stamp = None
        self.received_wall = 0.0
        self.progress = 0.0
        self.stop_ptr = 0
        self.index = 0
        self.mode = 'drive'
        self.hold_until = 0.0
        self.progress_time = None
        self.progress_xy = None
        self.wheel_speeds = {}
        self.record = (Path(__file__).resolve().parents[1] /
                       f'build/wheel-route-{os.environ.get("ROS_DOMAIN_ID", "0")}-'
                       f'{time.time_ns()}.jsonl').open('x')
        self.transport.subscribe(
            Model, '/world/radar_station_assembly/model/rmua19_red3/joint_state',
            self.receive_joints)
        self.transport.subscribe(Pose_V, '/model/rmua19_red3/pose', self.receive)
        self.create_timer(.05, self.control)

    def receive(self, message):
        for pose in message.pose:
            if pose.name != 'rmua19_red3':
                continue
            stamp = pose.header.stamp.sec + pose.header.stamp.nsec * 1e-9
            if self.last_stamp is not None and stamp < self.last_stamp:
                self.progress, self.stop_ptr = 0.0, 0
                self.index, self.mode = 0, 'drive'
                self.progress_time = None
            self.last_stamp = stamp
            self.received_wall = time.monotonic()
            self.pose = pose
            q = pose.orientation
            self.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                                  1 - 2 * (q.y * q.y + q.z * q.z))
            msg = Odometry()
            if pose.header.stamp.sec or pose.header.stamp.nsec:
                msg.header.stamp.sec = pose.header.stamp.sec
                msg.header.stamp.nanosec = pose.header.stamp.nsec
            msg.header.frame_id = 'field'
            msg.child_frame_id = 'rmua19_red3'
            for axis in ('x', 'y', 'z'):
                setattr(msg.pose.pose.position, axis, getattr(pose.position, axis))
            for axis in ('x', 'y', 'z', 'w'):
                setattr(msg.pose.pose.orientation, axis, getattr(q, axis))
            self.truth.publish(msg)

    def receive_joints(self, message):
        self.wheel_speeds = {
            joint.name: joint.axis1.velocity for joint in message.joint
            if 'wheel_joint' in joint.name}

    def active_stop(self):
        return self.stops[self.stop_ptr] if self.stop_ptr < len(self.stops) else None

    def point_at(self, arc):
        if arc >= self.arc[-1]:
            return self.waypoints[-1]
        index = max(0, min(len(self.waypoints) - 2, bisect_right(self.arc, arc) - 1))
        span = self.arc[index + 1] - self.arc[index]
        ratio = (arc - self.arc[index]) / span if span > 0 else 0.0
        a, b = self.waypoints[index], self.waypoints[index + 1]
        return a[0] + ratio * (b[0] - a[0]), a[1] + ratio * (b[1] - a[1])

    def project(self, x, y, limit):
        """Advance arc-length progress to the closest forward path point."""
        best_distance, best_arc, best_index = math.inf, self.progress, self.index
        last_segment = len(self.waypoints) - 2
        start = min(self.index, last_segment)
        for index in range(start, min(last_segment, start + 16) + 1):
            if self.arc[index] > limit + 1e-9:
                break
            a, b = self.waypoints[index], self.waypoints[index + 1]
            vx, vy = b[0] - a[0], b[1] - a[1]
            length_sq = vx * vx + vy * vy
            if length_sq <= 0:
                continue
            ratio = max(0.0, min(1.0, ((x - a[0]) * vx + (y - a[1]) * vy) / length_sq))
            span = self.arc[index + 1] - self.arc[index]
            arc = self.arc[index] + ratio * span
            if arc > limit:
                ratio = (limit - self.arc[index]) / span if span > 0 else 0.0
                arc = limit
            distance = math.hypot(x - (a[0] + ratio * vx), y - (a[1] + ratio * vy))
            if distance < best_distance:
                best_distance, best_arc, best_index = distance, max(self.progress, arc), index
        self.progress = max(self.progress, best_arc)
        self.index = best_index

    def control(self):
        command = Twist()
        now_wall = time.monotonic()
        if self.pose is not None and now_wall - self.received_wall < .5:
            stamp = self.pose.header.stamp.sec + self.pose.header.stamp.nsec * 1e-9
            p = self.pose.position
            stop = self.active_stop()
            limit = stop['arc'] if stop else self.arc[-1]
            if self.mode == 'hold':
                if stamp >= self.hold_until:
                    self.stop_ptr += 1
                    if stop and stop['index'] == len(self.waypoints) - 1:
                        self.mode = 'done'
                    else:
                        self.mode = 'drive'
                        self.progress_time = None
                        self.progress_xy = None
                        stop = self.active_stop()
                        limit = stop['arc'] if stop else self.arc[-1]
            if self.mode == 'drive':
                self.project(p.x, p.y, limit)
                if stop:
                    self.index = stop['index'] if self.progress >= stop['arc'] - 1e-6 \
                        else min(self.index, stop['index'] - 1)
                else:
                    self.index = max(0, min(len(self.waypoints) - 1,
                                            bisect_right(self.arc, self.progress) - 1))
                if stop and (math.hypot(self.waypoints[stop['index']][0] - p.x,
                                        self.waypoints[stop['index']][1] - p.y)
                             <= self.stop_radius):
                    self.mode = 'hold'
                    self.hold_until = stamp + stop['hold_s']
                    self.index = stop['index']
                    self.progress_time = None
                    self.progress_xy = None
                elif not stop and math.hypot(self.waypoints[-1][0] - p.x,
                                             self.waypoints[-1][1] - p.y) <= self.stop_radius:
                    self.mode = 'done'
                else:
                    tx, ty = self.point_at(min(self.progress + self.lookahead, limit))
                    error = wrap(math.atan2(ty - p.y, tx - p.x) - self.yaw)
                    if stop:
                        remaining = max(0.0, stop['arc'] - self.progress)
                        speed = min(self.max_linear, max(0.08, 1.5 * remaining))
                    else:
                        speed = self.max_linear
                    if abs(error) > 1.0:
                        command.linear.x = 0.0
                        command.angular.z = max(-1.0, min(1.0, 2.0 * error))
                    else:
                        command.angular.z = max(-1.0, min(1.0, 1.8 * error))
                        command.linear.x = speed * max(0.0, math.cos(error))
                    if command.linear.x > .15:
                        if self.progress_xy is None or math.hypot(
                                p.x - self.progress_xy[0], p.y - self.progress_xy[1]) > .05:
                            self.progress_xy = (p.x, p.y)
                            self.progress_time = now_wall
                        elif self.progress_time is not None and \
                                now_wall - self.progress_time > 3.0:
                            self.mode = 'stalled'
                            command = Twist()
                            self.get_logger().error(
                                f'stalled at ({p.x:.3f}, {p.y:.3f}) waypoint {self.index}')
                    else:
                        self.progress_time = None
            if self.mode in ('hold', 'done', 'stalled'):
                command = Twist()
            self.record.write(json.dumps(dict(
                stamp=stamp, x=p.x, y=p.y, z=p.z, yaw=self.yaw, waypoint=self.index,
                progress=self.progress, mode=self.mode, linear=command.linear.x,
                angular=command.angular.z, wheels=self.wheel_speeds)) + '\n')
            self.record.flush()
            self.status.publish(String(
                data=f'R3 waypoint {self.index}/{len(self.waypoints) - 1} '
                     f'mode={self.mode} x={p.x:.3f} y={p.y:.3f}'))
        self.command.publish(command)


def main():
    rclpy.init()
    node = WheelRoute()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.command.publish(Twist())
        node.record.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
