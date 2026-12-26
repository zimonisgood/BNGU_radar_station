"""Print the Task11 acceptance tables from saved summary/quality JSON."""
import json
from pathlib import Path
import sys

base = Path(sys.argv[1])
metrics = json.loads((base/'summary.json').read_text())
SCENES = {'crossing':'交叉', 'occlusion':'遮挡', 'reentry':'重入'}
names = list(SCENES)

print('| 场景 | 墙钟 s | RTF | 点云 Hz 仿真 / 墙钟 | 相机识别 Hz 仿真 / 墙钟 | 仲裁 Hz 仿真 / 墙钟 |')
print('|---|---:|---:|---:|---:|---:|')
for scene in names:
    v=metrics[scene]
    rates=[v['rates'][topic] for topic in
           ('/livox/lidar/points','/camera/detections','/target/selected_array')]
    formatted=' | '.join(f"{x['hz_sim']:.2f} / {x['hz_wall']:.2f}" for x in rates)
    print(f"| {SCENES[scene]} | {v['wall_seconds']:.2f} | {v['rtf']:.3f} | {formatted} |")
print()
print('| 场景 | 采用源 | 仿真 n | 仿真 p50 / p95 ms | 墙钟 n | 墙钟 p50 / p95 ms | 墙钟缺配对 |')
print('|---|---|---:|---:|---:|---:|---:|')
for scene in names:
    for source in ('lidar','fused'):
        row=metrics[scene]['latency'][source]
        s,w=row['sim'],row['wall']
        print(f"| {SCENES[scene]} | {source} | {s['n']} | {s['p50']:.1f} / {s['p95']:.1f} |"
              f" {w['n']} | {w['p50']:.1f} / {w['p95']:.1f} | {row.get('wall_unmatched',0)} |")
print()
print('| 场景 | 会话平均 CPU | 会话峰值 RSS MiB | GPU p50 / p95 / 峰值 | 显存 p50 / 峰值 MiB |')
print('|---|---:|---:|---:|---:|')
for scene in names:
    system=metrics[scene]['system']
    gpu,mem=system['gpu_percent'],system['device_memory_mib']
    print(f"| {SCENES[scene]} | {system['session_cpu_percent']:.1f}% | {system['session_rss_peak_mib']:.0f} |"
          f" {gpu['p50']:.0f}% / {gpu['p95']:.1f}% / {gpu['peak']}% |"
          f" {mem['p50']:.0f} / {mem['peak']} |")
print()
print('| 节点 | 交叉 CPU / RSS | 遮挡 CPU / RSS | 重入 CPU / RSS |')
print('|---|---:|---:|---:|')
sample={k:{p['name']:p for p in v['process'].values()
           if p['name']!='ros2'} for k,v in metrics.items()}
for name in sample['crossing']:
    values=[]
    for scene in names:
        p=sample[scene].get(name)
        values.append(f"{p['cpu_percent']:.1f}% / {p['rss_peak_mib']:.0f}" if p else '—')
    print('| '+('Gazebo server' if name.startswith('gz sim') else name)+' | '+' | '.join(values)+' |')
