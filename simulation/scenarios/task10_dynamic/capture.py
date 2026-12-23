"""Run a dynamic Gazebo scene and record independent truth and live ROS outputs."""
from concurrent.futures import ThreadPoolExecutor
import json
import os
import sys
import subprocess
import threading
import time
from pathlib import Path

from gz.transport13 import Node as GazeboNode
from gz.msgs10.pose_v_pb2 import Pose_V
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from radar_interfaces.msg import TrackArray, ResolvedTargetArray, CameraDetectionArray

ROOT = Path(__file__).resolve().parent
WORLD = '/world/radar_station_assembly'
ASSETS = {'R3': os.environ.get('TASK10_R3_SDF', str(Path.home()/'Documents/Codex/task04-tensorrt/r3/robot.sdf')),
          'R4': os.environ.get('TASK10_R4_SDF', str(Path.home()/'Documents/Codex/task08-validate/r4.sdf'))}
MODELS = {'rmua19_red3': 'R3', 'rmua19_red4': 'R4'}
START = 4.0
ALT_OCCLUSION = os.environ.get("TASK10_ALT_OCCLUSION") == "1"


def route(scene, relative):
    t = max(0.0, relative - START)
    if scene == 'crossing':
        return [(10.5, max(3.45, 5.2 - 0.50*t)),
                (min(11.0, 9.8 + 0.70*t), 3.9)]
    if scene == 'occlusion':
        if ALT_OCCLUSION:
            return [(10.5, 5.2 - .55*min(t, 1.10, max(0, 3.1-t))), (9.8, 3.9)]
        return [(10.5, max(3.55, 5.2 - 0.55*t)), (9.8, 3.9)]
    return [(10.5, 5.2 + 1.4 * min(t, 2.5, max(0, 6.2-t))), (9.8, 3.9)]


def call(service, kind, request):
    result = subprocess.run(
        ['gz', 'service', '-s', WORLD + service, '--reqtype', 'gz.msgs.'+kind,
         '--reptype', 'gz.msgs.Boolean', '--timeout', '3500', '--req', request],
        capture_output=True, text=True, timeout=6)
    if result.returncode or 'data: true' not in result.stdout:
        raise RuntimeError(f'{service}: {result.stdout}{result.stderr}')


def model_pose(x, y):
    return (f'position: {{x: {x:.6f} y: {y:.6f} z: 0.08}} '
            'orientation: {z: 0.975 w: 0.222}')


def stamp(value):
    return value.sec + value.nanosec * 1e-9


class Collection(Node):
    def __init__(self):
        super().__init__('task10_dynamic_truth')
        self.clock = 0.0
        self.start = None
        self.truth = {label: [] for label in ASSETS}
        self.data = {n: [] for n in ('selected', 'fused', 'tracks', 'camera')}
        self.lock = threading.Lock()
        self.gz = GazeboNode()
        self.gz.subscribe(Pose_V, WORLD+'/pose/info', self.on_truth)
        self.create_subscription(Clock, '/clock', self.on_clock, qos_profile_sensor_data)
        self.create_subscription(TrackArray, '/tracking/tracks', self.on_tracks, 100)
        self.create_subscription(CameraDetectionArray, '/camera/detections', self.on_camera, 100)
        self.create_subscription(ResolvedTargetArray, '/target/selected_array',
                                 lambda m: self.on_array('selected',m), 100)
        self.create_subscription(ResolvedTargetArray, '/target/fused_array',
                                 lambda m: self.on_array('fused',m), 100)

    def on_clock(self, message):
        self.clock = stamp(message.clock)
        with self.lock:
            if self.start is None and all(self.truth.values()):
                self.start = self.clock

    def on_truth(self, message):
        t = message.header.stamp.sec + message.header.stamp.nsec*1e-9
        with self.lock:
            for pose in message.pose:
                if pose.name in MODELS:
                    self.truth[MODELS[pose.name]].append(
                        [t, pose.position.x, pose.position.y, pose.position.z])

    def on_tracks(self, message):
        self.data['tracks'].append(dict(t=stamp(message.header.stamp),rx=self.clock,
            items=[dict(id=x.id, x=x.pose.pose.position.x, y=x.pose.pose.position.y,
                        state=x.status, misses=x.misses) for x in message.tracks]))

    def on_array(self, name, message):
        self.data[name].append(dict(t=stamp(message.header.stamp),rx=self.clock,
            frame=message.header.frame_id,
            items=[dict(label=f'{x.team}{x.robot_id}' if x.identity_valid else '',
                        id=x.target.track_id,t=stamp(x.target.header.stamp),
                        identity_t=stamp(x.identity_stamp),
                        x=x.target.pose.pose.position.x,y=x.target.pose.pose.position.y,
                        source=x.target.source,state=x.target.status,valid=x.target.valid)
                   for x in message.targets]))

    def on_camera(self, message):
        self.data['camera'].append(dict(t=stamp(message.header.stamp),rx=self.clock,
            labels=sorted({d.class_name for d in message.detections})))


def main():
    scene, output = sys.argv[1:]
    if scene not in ('crossing','occlusion','reentry'):
        raise ValueError(scene)
    rclpy.init()
    node = Collection()
    deadline = time.monotonic()+68
    last = -1.0
    pending = None
    complete = False
    try:
        if scene == 'occlusion':
            panel = ROOT / ('occluder-adjusted.sdf' if ALT_OCCLUSION else 'occluder.sdf')
            call('/create', 'EntityFactory', f'sdf_filename: "{panel}"')
        for asset, position in zip(ASSETS.values(), route(scene,0)):
            call('/create','EntityFactory',f'sdf_filename: "{asset}" pose: {{{model_pose(*position)}}}')
        with ThreadPoolExecutor(max_workers=1) as pool:
            while time.monotonic()<deadline:
                rclpy.spin_once(node,timeout_sec=.07)
                if node.start is None:
                    continue
                elapsed = node.clock-node.start
                if elapsed>=13.0:
                    if pending is not None: pending.result()
                    complete = True
                    break
                if elapsed<START or node.clock-last<.08 or (pending is not None and not pending.done()):
                    continue
                if pending is not None: pending.result()
                message = ' '.join(f'pose: {{name: "{model}" {model_pose(*position)}}}'
                                   for model,position in zip(MODELS,route(scene,elapsed)))
                pending = pool.submit(call,'/set_pose_vector','Pose_V',message)
                last = node.clock
        if not complete:
            raise TimeoutError('Scene did not reach 13 simulated seconds')
    finally:
        result = dict(scene=scene,start=node.start,complete=complete,truth=node.truth,
                      panel=[8.72,3.83,.21] if ALT_OCCLUSION else [8.72,4.06,.285],**node.data)
        Path(output).write_text(json.dumps(result,indent=2)+'\n')
        print(scene, {k:len(v) for k,v in node.data.items()}, 'complete',complete,flush=True)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__=='__main__':
    main()
