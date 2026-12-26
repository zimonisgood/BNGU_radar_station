"""Opt-in process-local instrumentation of existing Python ROS callbacks."""
import os
import sys
import time
from pathlib import Path

output_dir = os.getenv('TASK11_CALLBACK_OUTPUT')
process = Path(sys.argv[0]).name
targets = {
    'fusion.py': {'receive_cloud', 'receive_image', 'publish_overlay', 'send_image'},
    'pointcloud_adapter.py': {'receive'},
    'tracker_node': {'cluster_callback', 'watchdog'},
    'target_arbiter_node': {'tick', 'on_multi', 'on_target'},
}
module_names = {
    'fusion.py': 'fusion.py',
    'pointcloud_adapter.py': 'pointcloud_adapter.py',
    'tracker_node': 'tracker_node.py',
    'target_arbiter_node': 'target_arbiter_node.py',
}

if output_dir and process in targets:
    methods = targets[process]
    module = module_names[process]
    output = (Path(output_dir) / f'{process}-callbacks.csv').open('w', buffering=1)
    output.write('callback,wall_ns,elapsed_ns,thread_cpu_ns\n')
    active = {}

    def profile(frame, event, arg):
        code = frame.f_code
        name = code.co_name
        if name not in methods or not code.co_filename.endswith('/'+module):
            return
        if event == 'call':
            active[frame] = (time.monotonic_ns(), time.thread_time_ns())
        elif event == 'return' and frame in active:
            wall, cpu = active.pop(frame)
            elapsed = time.monotonic_ns()-wall
            active_cpu = time.thread_time_ns()-cpu
            output.write(f'{name},{wall},{elapsed},{active_cpu}\n')

    sys.setprofile(profile)
