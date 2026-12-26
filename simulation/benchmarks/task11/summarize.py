"""Summarize Task11 probes within each independently captured scene interval."""
from collections import Counter, defaultdict
import csv
import re
import json
import os
from pathlib import Path
import statistics
import sys

NS = 1_000_000_000
MIB = 1_048_576
TICKS = os.sysconf('SC_CLK_TCK')
LIDAR = '/livox/lidar/points'
CAMERA = '/camera/image_raw'
PAIRS = [
    ('对接/ROI', LIDAR, '/preprocess/roi'),
    ('ROI', '/livox/lidar', '/preprocess/roi'),
    ('适配', LIDAR, '/livox/lidar'),
    ('有效点筛选', '/preprocess/roi', '/preprocess/valid'),
    ('ICP', '/preprocess/valid', '/registration/icp'),
    ('背景过滤', '/registration/icp', '/registration/foreground'),
    ('统计去噪', '/registration/foreground', '/preprocess/output'),
    ('Task03 聚类', '/registration/foreground', '/task03/clusters'),
    ('分割输出', '/preprocess/output', '/segment/cluster_array'),
    ('跟踪', '/task03/clusters', '/tracking/tracks'),
    ('相机畸变/投影节点', '/station/camera/pinhole', CAMERA),
    ('相机识别', CAMERA, '/camera/detections'),
    ('融合', '/camera/detections', '/target/fused_array'),
]
PROCESS_OUTPUT = {
    'fusion.py': CAMERA, 'pointcloud_adapter.py': '/livox/lidar',
    'roi_node': '/preprocess/roi', 'invalid_removal_node': '/preprocess/valid',
    'icp_node': '/registration/icp', 'background_filter_node': '/registration/foreground',
    'statistical_outlier_node': '/preprocess/output',
    'euclidean_cluster_node#1': '/segment/cluster_array',
    'euclidean_cluster_node#2': '/task03/clusters',
    'tracker_node': '/tracking/tracks', 'camera_ros_node': '/camera/detections',
    'fusion_node': '/target/fused_array', 'target_arbiter_node': '/target/selected_array',
}


def distribution(values):
    if not values:
        return dict(n=0)
    values = sorted(values)
    i = (len(values)-1)*.95
    p95 = values[int(i)] + (values[min(int(i)+1, len(values)-1)]-values[int(i)])*(i-int(i))
    return dict(n=len(values), p50=statistics.median(values), p95=p95, peak=values[-1])


def scene(directory):
    ros = json.loads((directory/'ros.json').read_text())
    truth = json.loads((directory/'truth.json').read_text())
    assert truth['complete']
    start = round(truth['start']*NS)
    end = start+13*NS
    wall_start, sim_start = next(row for row in ros['clock'] if row[1]>=start)
    wall_end, sim_end = next(row for row in ros['clock'] if row[1]>=end)
    seconds = (wall_end-wall_start)/NS
    sim_seconds = (sim_end-sim_start)/NS
    def in_window(wall):
        return wall_start <= wall <= wall_end
    events = {name: [row for row in rows if in_window(row[0])]
              for name, rows in ros['events'].items()}
    first = {}
    for name, rows in ros['events'].items():
        first[name] = {}
        for wall, clock, stamp in rows:
            first[name].setdefault(stamp, wall)
    throughput = {
        name: dict(frames=len(rows), hz_wall=len(rows)/seconds, hz_sim=len(rows)/sim_seconds,
                   unique=len({row[2] for row in rows}))
        for name,rows in events.items()}
    transit = {}
    for label, input_topic, output_topic in PAIRS:
        input_frames, output_frames = first.get(input_topic, {}), first.get(output_topic, {})
        if not input_frames or not output_frames:
            continue
        diffs = [(wall-input_frames[stamp])/1e6 for stamp, wall in output_frames.items()
                 if in_window(wall) and stamp in input_frames]
        transit[label] = dict(
            wall=distribution([dt for dt in diffs if dt >= 0]),
            negative=sum(dt < 0 for dt in diffs),
            unmatched=sum(in_window(wall) and stamp not in input_frames
                          for stamp,wall in output_frames.items()))
    selected = {}
    e2e = defaultdict(lambda: defaultdict(list))
    counts = defaultdict(Counter)
    for item in ros['outputs']:
        if not item['valid']:
            continue
        source = item['source']
        key = (source, item['track'], item['measurement_stamp'])
        if key in selected or not in_window(item['wall']):
            continue
        selected[key] = item
        counts[source]['n'] += 1
        src_topic = CAMERA if source == 'fused' or source == 'camera' else LIDAR
        source_wall = first.get(src_topic, {}).get(item['measurement_stamp'])
        sim_ms = (item['clock']-item['measurement_stamp'])/1e6
        if sim_ms >= 0:
            e2e[source]['sim'].append(sim_ms)
        else:
            counts[source]['sim_negative'] += 1
        if source_wall is None:
            counts[source]['wall_unmatched'] += 1
        elif item['wall'] >= source_wall:
            e2e[source]['wall'].append((item['wall']-source_wall)/1e6)
        else:
            counts[source]['wall_negative'] += 1

    samples = [json.loads(row) for row in (directory/'resources.jsonl').read_text().splitlines()]
    samples = [sample for sample in samples if in_window(sample['wall'])]
    per_pid = defaultdict(list)
    for sample in samples:
        for pid, (name, ticks, rss) in sample['nodes'].items():
            per_pid[pid].append((name, sample['wall'], ticks, rss))
    nodes = {}
    indexed = Counter()
    for pid, rows in per_pid.items():
        if len(rows)<2:
            continue
        name = rows[0][0]
        if name == 'euclidean_cluster_node':
            indexed[name] += 1
            name = f'{name}#{indexed[name]}'
        elapsed = (rows[-1][1]-rows[0][1])/NS
        active_ms = (rows[-1][2]-rows[0][2])*1000/TICKS
        topic = PROCESS_OUTPUT.get(name)
        frames = sum(rows[0][1] <= frame[0] <= rows[-1][1] for frame in events.get(topic, []))
        nodes[pid] = dict(name=name, cpu_percent=active_ms/elapsed/10,
                          rss_peak_mib=max(row[3] for row in rows)/MIB,
                          active_ms_per_output=active_ms/frames if frames else None,
                          output_frames=frames)
    devices = [list(map(int, s['gpu'].split(', '))) for s in samples
               if s['gpu'] and s['gpu'][0].isdigit()]
    gpu_apps = defaultdict(list)
    for sample in samples:
        for line in sample['apps'].splitlines():
            columns = line.split(', ')
            if len(columns)==3 and columns[0].isdigit() and columns[2].isdigit():
                gpu_apps[columns[0]].append(int(columns[2]))
    camera_rows = [values[0]['values'] for wall, _, values in ros['diagnostics'].get('camera', [])
                   if in_window(wall) and values]
    camera_counters = {}
    for name in ('intake_frames', 'processed_frames', 'intake_overwritten', 'conversion_failures',
                 'tf_failures'):
        if camera_rows:
            camera_counters[name] = int(camera_rows[-1][name])-int(camera_rows[0][name])
    callbacks = {}
    for path in sorted(directory.glob('*-callbacks.csv')):
        timings = defaultdict(lambda: ([], []))
        with path.open() as data:
            for row in csv.DictReader(data):
                if in_window(int(row['wall_ns'])):
                    wall, cpu = timings[row['callback']]
                    wall.append(int(row['elapsed_ns'])/1e6)
                    cpu.append(int(row['thread_cpu_ns'])/1e6)
        callbacks[path.name] = {name:dict(wall=distribution(wall), thread_cpu=distribution(cpu))
                                for name,(wall,cpu) in timings.items()}
    native_hz = []
    if (directory/'gz-camera-hz.log').exists():
        text = (directory/'gz-camera-hz.log').read_text()
        native_hz = [float(value) for value in re.findall(r'average rate: ([0-9.]+)', text)]
    return dict(
        callbacks=callbacks, gz_camera_window_hz=distribution(native_hz),
        sim_seconds=sim_seconds, wall_seconds=seconds, rtf=sim_seconds/seconds,
        rates=throughput, stage_transit=transit,
        latency={source:{**counts[source], **{k:distribution(v) for k,v in metrics.items()}}
                 for source, metrics in e2e.items()},
        camera_diagnostic_counter_changes=camera_counters, process=nodes,
        system=dict(cores=os.cpu_count(), samples=len(samples),
                    session_cpu_percent=sum(proc['cpu_percent'] for proc in nodes.values()),
                    session_rss_peak_mib=max(sum(x[2] for x in s['nodes'].values()) for s in samples)/MIB,
                    gpu_percent=distribution([row[0] for row in devices]),
                    device_memory_mib=distribution([row[1] for row in devices]),
                    gpu_apps={pid:distribution(values) for pid, values in gpu_apps.items()}),
    )


if __name__ == '__main__':
    root = Path(sys.argv[1])
    print(json.dumps({d.name:scene(d) for d in sorted(root.iterdir())
                      if (d/'truth.json').exists() and (d/'ros.json').exists()},indent=2,
                     ensure_ascii=False))
