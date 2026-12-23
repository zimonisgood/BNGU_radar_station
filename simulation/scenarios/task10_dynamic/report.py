"""Render Markdown report tables directly from the scored Gazebo observations."""
import json
import sys
from pathlib import Path

rows=json.loads(Path(sys.argv[1]).read_text())

def distance(m):
    return f'{m["rmse"]:.3f} / {m["maximum"]:.3f}' if m['n'] else '—'

def delay(m):
    return f'{m["p50"]:.0f} / {m["p95"]:.0f}' if m['n'] else '—'

def step(m,key):
    n=m.get(key)
    return '—' if n is None else f'{n:.3f}'

def ids(m):
    return '—' if m.get('after_id') is None else f'{m.get("before_id") or "—"} → {m["after_id"]}'

def seq(data):
    return ', '.join(map(str, data)) or '—'

print('''## 双车实测统计

| 运行 | 目标 | 相机检出帧 / 可见图像帧 | 雷达匹配帧 / 评估帧 | 雷达 ID 跳变 | 仲裁匹配节拍 / 可见节拍 | 仲裁身份样本（去重） | 仲裁 RMSE / 最大 (m) | 仲裁 ID 跳变（出现的 ID） | 仲裁超 0.60 m / 疑似错归属 | 仲裁延迟 P50 / P95 (ms) |
|---|---|---:|---:|---:|---:|---:|---:|---|---:|---:|''')
for r in rows:
    if not r['complete']:
        continue
    run=r['file'].removesuffix('.json')
    for name,s in r['selected'].items():
        radar=r['radar'][name]
        id_events = (f'{s["identity_switches"]}（{seq(s["ids"])}）' if s['unique_outputs'] else '—')
        print(f'| {run} | {name} | {s["camera_detections"]}/{s["visible_camera_frames"]} | '
              f'{radar["matches"]}/{radar["evaluated"]} | {radar["switches"]} | '
              f'{s["selected_matched_ticks"]}/{s["visible_selected_ticks"]} | {s["unique_outputs"]} | '
              f'{distance(s["position_m"])} | {id_events} | '
              f'{s["unique_outputs"]-s["within_gate"]} / {s["possible_wrong_owner"]} | '
              f'{delay(s["simulated_delay_ms"])} |')

print('''
## R3 遮挡与重入恢复

| 运行 | 几何不可见时长 (s) | 雷达 ID 前后 | 雷达首次新测量 (s) | 相机首次重新识别 (s) | 仲裁 ID 前后 | 首条新身份有效仲裁到达 (s) |
|---|---:|---|---:|---:|---|---:|''')
for r in rows:
    v=r.get('recovery',{})
    if not v.get('event_observed') or 'radar' not in v:
        continue
    radar=v['radar']
    selected=v['selected']
    print(f'| {r["file"].removesuffix(".json")} | {v["geometric_hidden_s"]:.3f} | '
          f'{ids(radar)} | {step(radar,"fresh_sensor_recovery_s")} | '
          f'{step(v,"first_camera_detection_s")} | {ids(selected)} | '
          f'{step(selected,"received_recovery_s")} |')

print('''
## 实测口径

两车实际 Gazebo 世界位姿只供离线评分，经已有场地变换进入 field 坐标系。
输出按其内嵌源测量时戳与真值对齐，平面误差相对车体模型原点计算。雷达匹配采用
0.60 m 门限做一对一匹配。仲裁 RMSE 覆盖所有带该身份的去重有效输出，包含超过
门限的样本。疑似错归属指输出在另一辆车的 0.60 m 内，且比标签对应车至少近
0.10 m。ID 变化按同一身份可用序列计，跨断流重建也计入。新 ID 不等同于错认身份。

采集窗口为场景开始后 2.0–12.9 s。相机分母为实际收到且目标中心处于相机视域的帧。
仲裁分母为目标中心处于相机与雷达共同视场的输出节拍。两类可见分母都排除挡板
遮挡中心视线的期间。雷达分母为全部评估输入帧，包含目标不可见。

遮挡解除用真值中心视线越过挡板边缘定义。重入用真值中心回到相机与雷达共同
视野定义。相机视域按当前 TF、K、D 和图像范围计算，Mid-70 按 70.4° 圆形视场
计算，使用离地约 0.32 m 的标称参考高度。恢复时间从几何事件计，雷达需无漏检
的首次测量，仲裁需带重新进入后新识别身份且位置符合门限的首条输出。
横线表示窗口内无可用样本。

端到端仿真时延为接收回调时最近收到的 /clock 减去目标内嵌时间戳，
按身份和源时间戳取首次接收。融合位置时戳来自相机帧，雷达回退位置时戳来自雷达轨迹。
指标受 /clock 节拍与订阅回调调度影响，表示仿真时间内从测量到接收的时延。
''')
