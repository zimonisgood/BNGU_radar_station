#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
tracker_state_regression.py — 用已有 cluster JSONL 对 tracker 状态机做离线回归。

不启动 ROS 话题/回放，而是直接实例化真实的 TrackerNode，把 JSONL 转成
ClusterArray 后逐帧调用 cluster_callback，因此验证的是 tracker_node.py 里
实际的 ROI 过滤、关联和状态机代码。

场景（全部从 robot_moving.jsonl 派生）:
  0. baseline_jsonl    原始全帧基线: 锚定 1 track / 0 ID 切换 / 185/192 有效
  1. stationary_start  静止起步: 30 帧冻结目标 + 真实运动段
  2. walk_stop_walk    走停走: 运动中插入 4 s 原地冻结，再继续运动
  3. occlusion_0p5s    遮挡 0.5 s: 丢弃 5 帧 ROI 簇
  4. occlusion_2s      遮挡 2.0 s: 丢弃 20 帧 ROI 簇

用法:
  ./scripts/tracker_state_regression.sh
  ./scripts/tracker_state_regression.sh --verbose
  ./scripts/tracker_state_regression.sh --sweep-2s
  ./scripts/tracker_state_regression.sh --motion-range 31 100 --stop-local 24 --pause-frames 42
  ./scripts/tracker_state_regression.sh \
      --input data/clusters/robot_moving.jsonl \
      --report /tmp/tracker_regression.json
"""

import argparse
import array
import copy
import json
import math
import statistics
import sys
from dataclasses import asdict, fields
from pathlib import Path

# PyYAML 随 ROS 2 安装
import yaml

import rclpy
from rclpy.logging import LoggingSeverity, set_logger_level
from rclpy.parameter import Parameter
from radar_interfaces.msg import Cluster, ClusterArray
from tracking.tracker_node import State, TrackerNode, TrackerParams

FRAME_RATE = 10  # 录制数据和合成场景都按 10 Hz 处理
FRAME_PERIOD_NS = 1_000_000_000 // FRAME_RATE
SHORT_OCCLUSION = FRAME_RATE // 2
LONG_OCCLUSION = 2 * FRAME_RATE


# ----------------------------------------------------------------------
# JSONL 读取 / 场景构造工具
# ----------------------------------------------------------------------
def load_records(path):
    records = []
    with path.open("r", encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if line:
                records.append(json.loads(line))
    return records


def roi_clusters(record, params):
    return [c for c in record.get("clusters", []) if params.in_target_roi(*c["centroid"])]


def primary_roi_cluster(record, params):
    candidates = roi_clusters(record, params)
    if not candidates:
        return None
    return max(candidates, key=lambda c: c.get("point_count", 0))


def make_record(template, clusters):
    """拷贝模板的帧元数据，替换 clusters。"""
    return {
        "stamp": copy.deepcopy(template["stamp"]),
        "frame_id": template.get("frame_id", ""),
        "clusters": copy.deepcopy(clusters),
    }


def freeze_roi(record, frozen_cluster, params):
    """把帧内 ROI 簇替换成 frozen_cluster（保留 ROI 外的杂波）。"""
    kept = [c for c in record.get("clusters", [])
            if not params.in_target_roi(*c["centroid"])]
    kept.append(copy.deepcopy(frozen_cluster))
    return make_record(record, kept)


def drop_roi(record, params):
    """删除帧内 ROI 簇，模拟目标遮挡（保留 ROI 外杂波）。"""
    return make_record(
        record,
        [c for c in record.get("clusters", [])
         if not params.in_target_roi(*c["centroid"])])


def restamp(records, start_ns):
    """按 10 Hz 重新打时间戳，保证插入/删除帧后 dt 仍然正确。"""
    for i, rec in enumerate(records):
        ns = start_ns + i * FRAME_PERIOD_NS
        rec["stamp"] = {"sec": ns // 1_000_000_000,
                        "nanosec": ns % 1_000_000_000}


def record_to_msg(record):
    msg = ClusterArray()
    stamp = msg.header.stamp
    stamp.sec = int(record["stamp"]["sec"])
    stamp.nanosec = int(record["stamp"]["nanosec"])
    msg.header.stamp = stamp
    msg.header.frame_id = record.get("frame_id", "")

    for c in record.get("clusters", []):
        cluster = Cluster()
        cluster.header = msg.header
        cluster.id = int(c["id"])
        cluster.centroid.x, cluster.centroid.y, cluster.centroid.z = \
            c["centroid"]
        cluster.min_pt.x, cluster.min_pt.y, cluster.min_pt.z = c["min"]
        cluster.max_pt.x, cluster.max_pt.y, cluster.max_pt.z = c["max"]
        cluster.dimensions.x, cluster.dimensions.y, cluster.dimensions.z = \
            c["dimensions"]
        cluster.point_count = int(c["point_count"])
        cluster.confidence = float(c["confidence"])
        cluster.covariance = array.array(
            "f", [float(v) for v in c["covariance"]])
        msg.clusters.append(cluster)
    return msg


def build_occlusion_records(base, params, drop_local, drop_frames, start_ns):
    """在 base 的 [drop_local, drop_local+drop_frames) 丢弃 ROI 簇。"""
    drop_end = drop_local + drop_frames
    scenario_records = (
        copy.deepcopy(base[:drop_local]) +
        [drop_roi(r, params) for r in base[drop_local:drop_end]] +
        copy.deepcopy(base[drop_end:])
    )
    restamp(scenario_records, start_ns)
    return scenario_records


def build_scenarios(records, params, args):
    """返回 [(name, description, records, meta), ...]。"""
    scenarios = []
    t0_ns = (records[0]["stamp"]["sec"] * 1_000_000_000 +
             records[0]["stamp"]["nanosec"])

    # 0) 全帧回放，检查固定基线。
    scenarios.append((
        "baseline_jsonl",
        "原始 JSONL 全帧基线（%d 帧）" % len(records),
        copy.deepcopy(records),
        {"min_valid": args.min_valid, "expected_coast": args.expected_coast},
    ))

    # 所有区间左闭右开，停车和遮挡位置从运动段首帧算起。
    for start, end in (args.motion_range, args.start_range):
        if not 0 <= start < end <= len(records):
            raise ValueError(f"帧区间 [{start}, {end}) 超出录制范围 [0, {len(records)})")
    if args.static_frames <= 0 or args.pause_frames <= 0:
        raise ValueError("冻结及停车帧数必须为正数")
    base = records[slice(*args.motion_range)]
    if not 0 <= args.stop_local < len(base) - 1:
        raise ValueError("停车帧必须位于运动段内，且停车后至少保留一帧")
    if not 0 < args.drop_local < len(base) - LONG_OCCLUSION:
        raise ValueError("运动段不足以容纳遮挡窗口及前后观测帧")
    if any(primary_roi_cluster(r, params) is None for r in base):
        raise RuntimeError("基准运动段中存在没有 ROI 目标的帧，无法构造场景")

    # 1) 静止起步。
    static_frames = args.static_frames
    start, end = args.start_range
    frozen = primary_roi_cluster(records[start], params)
    if frozen is None:
        raise ValueError("静止起步区间首帧没有 ROI 目标")
    static_records = [
        make_record(records[start], [frozen]) for _ in range(static_frames)
    ]
    moving_records = copy.deepcopy(records[start:end])
    scenario_records = static_records + moving_records
    restamp(scenario_records, t0_ns)
    scenarios.append((
        "stationary_start",
        f"静止起步: {static_frames} 帧冻结 + JSONL frames {start}..{end - 1}",
        scenario_records,
        {"motion_start": static_frames, "static_frames": static_frames},
    ))

    # 2) 走停走：运动段中间原地冻结 pause_frames 帧，再继续原始运动。
    stop_local = args.stop_local
    pause_frames = args.pause_frames
    pause_first = stop_local + 1
    resume_idx = pause_first + pause_frames
    frozen = copy.deepcopy(primary_roi_cluster(base[stop_local], params))
    scenario_records = (
        copy.deepcopy(base[:stop_local + 1]) +
        [freeze_roi(base[stop_local], frozen, params)
         for _ in range(pause_frames)] +
        copy.deepcopy(base[stop_local + 1:])
    )
    restamp(scenario_records, t0_ns)
    scenarios.append((
        "walk_stop_walk",
        "走停走: 运动 %d 帧后原地停 %.1f s 再运动" % (
            pause_first, pause_frames / FRAME_RATE),
        scenario_records,
        {"pause_first": pause_first, "pause_end": resume_idx,
         "resume_idx": resume_idx, "pause_frames": pause_frames,
         "static_enter_time": params.static_enter_time},
    ))

    # 3/4) 遮挡：运动段中间丢弃 ROI 簇。
    for name, drop_frames in (("occlusion_0p5s", SHORT_OCCLUSION),
                              ("occlusion_2s", LONG_OCCLUSION)):
        drop_start = args.drop_local
        drop_end = drop_start + drop_frames
        scenario_records = build_occlusion_records(
            base, params, drop_start, drop_frames, t0_ns)
        scenarios.append((
            name,
            "遮挡 %.1f s: 丢弃 JSONL base frames %d..%d 的 ROI 簇" % (
                drop_frames / FRAME_RATE, drop_start, drop_end - 1),
            scenario_records,
            {"drop_start": drop_start, "drop_end": drop_end,
             "drop_frames": drop_frames,
             "max_coast_frames": params.max_coast_frames,
             "lost_gate": params.gate_distance * params.lost_gate_scale},
        ))
    return scenarios


def occlusion_2s_sweep(records, params, motion_range, step=5):
    """在运动段内滑动 2 s 遮挡窗口，统计 re-ID 成功率。"""
    t0_ns = (records[0]["stamp"]["sec"] * 1_000_000_000 +
             records[0]["stamp"]["nanosec"])
    base = records[slice(*motion_range)]
    results = []
    # 保证遮挡结束后至少留 5 帧用于观察 re-ID。
    for drop_local in range(step, len(base) - LONG_OCCLUSION - 5, step):
        drop_end = drop_local + LONG_OCCLUSION
        scenario_records = build_occlusion_records(
            base, params, drop_local, LONG_OCCLUSION, t0_ns)
        trace = run_scenario(scenario_records, params)

        prediction = track_by_id(trace[drop_end - 1], 1)
        measurement = trace[drop_end]["measurement"]
        error = (math.dist(prediction["position"], measurement)
                 if prediction is not None and measurement is not None
                 else float("nan"))
        valid_frames = [row["frame"] for row in trace[drop_end:]
                        if row["target"]["valid"]]
        if valid_frames:
            reid_frame = valid_frames[0]
            reid_id = trace[reid_frame]["target"]["id"]
            delay = (reid_frame - drop_end) * 0.1
        else:
            reid_frame = None
            reid_id = 0
            delay = float("nan")
        results.append({
            "drop_local": drop_local,
            "error": error,
            "reid_id": reid_id,
            "reid_ok": reid_id == 1,
            "delay": delay,
        })
    return results


# ----------------------------------------------------------------------
# 驱动真实 TrackerNode
# ----------------------------------------------------------------------
def run_scenario(records, params):
    # 在创建节点前压低日志级别，避免每个场景重复打印启动/新 track 日志。
    set_logger_level("tracker_node", LoggingSeverity.ERROR)
    overrides = [Parameter(name, value=value) for name, value in asdict(params).items()]
    node = TrackerNode(parameter_overrides=overrides)

    captured = {"tracks": None, "target": None}
    orig_tracks = node.tracks_pub.publish
    orig_target = node.target_pub.publish

    def capture_tracks(msg):
        captured["tracks"] = msg
        orig_tracks(msg)

    def capture_target(msg):
        captured["target"] = msg
        orig_target(msg)

    node.tracks_pub.publish = capture_tracks
    node.target_pub.publish = capture_target

    trace = []
    for index, record in enumerate(records):
        msg = record_to_msg(record)
        node.cluster_callback(msg)

        tmsg = captured["target"]
        trmsg = captured["tracks"]
        time_s = (record["stamp"]["sec"] +
                  record["stamp"]["nanosec"] * 1e-9)
        measurement = primary_roi_cluster(record, params)
        trace.append({
            "frame": index,
            "time": time_s,
            "measurement": (list(measurement["centroid"])
                            if measurement is not None else None),
            "target": {
                "valid": bool(tmsg.valid) if tmsg else False,
                "status": tmsg.status if tmsg else "NONE",
                "id": int(tmsg.track_id) if tmsg else 0,
                "position": ([tmsg.pose.pose.position.x,
                              tmsg.pose.pose.position.y,
                              tmsg.pose.pose.position.z]
                             if tmsg else [0.0, 0.0, 0.0]),
            },
            "tracks": [{
                "id": int(t.id),
                "status": t.status,
                "hits": int(t.hits),
                "misses": int(t.misses),
                "moved_before": bool(t.moved_before),
                "position": [t.pose.pose.position.x,
                             t.pose.pose.position.y,
                             t.pose.pose.position.z],
            } for t in (trmsg.tracks if trmsg else [])],
        })

    node.destroy_node()
    return trace


# ----------------------------------------------------------------------
# 轨迹分析
# ----------------------------------------------------------------------
def state_events(trace):
    """按 track id 提取状态变化；缺失的 track 记为 DELETED。"""
    events = []
    previous = {}
    alive_before = set()
    for row in trace:
        alive_now = set()
        for tr in row["tracks"]:
            tid = tr["id"]
            alive_now.add(tid)
            if previous.get(tid) != tr["status"]:
                events.append({
                    "frame": row["frame"],
                    "time": row["time"],
                    "id": tid,
                    "from": previous.get(tid),
                    "to": tr["status"],
                })
                previous[tid] = tr["status"]
        for tid in sorted(alive_before - alive_now):
            events.append({
                "frame": row["frame"],
                "time": row["time"],
                "id": tid,
                "from": previous.get(tid),
                "to": "DELETED",
            })
            previous.pop(tid, None)
        alive_before = alive_now
    return events


def target_id_switches(trace):
    switches = []
    previous_id = None
    for row in trace:
        if not row["target"]["valid"]:
            continue
        tid = row["target"]["id"]
        if previous_id is not None and tid != previous_id:
            switches.append({"frame": row["frame"], "from": previous_id,
                             "to": tid})
        previous_id = tid
    return switches


def first_frame(trace, predicate, start=0):
    for row in trace[start:]:
        if predicate(row):
            return row["frame"]
    return None


def find_event(events, **kwargs):
    for event in events:
        if all(event.get(k) == v for k, v in kwargs.items()):
            return event
    return None


def track_by_id(row, track_id):
    for track in row["tracks"]:
        if track["id"] == track_id:
            return track
    return None


def track_status(row, track_id):
    track = track_by_id(row, track_id)
    return track["status"] if track is not None else None


# ----------------------------------------------------------------------
# 场景断言
# ----------------------------------------------------------------------
class Result:
    def __init__(self, name, description):
        self.name = name
        self.description = description
        self.checks = []
        self.metrics = []

    def check(self, ok, label, detail=""):
        self.checks.append({"ok": bool(ok), "label": label,
                            "detail": str(detail)})
        return bool(ok)

    def info(self, label, detail=""):
        self.metrics.append({"label": label, "detail": str(detail)})

    @property
    def passed(self):
        return all(c["ok"] for c in self.checks)


def common_checks(result, trace, events, expect_track_id=1):
    ids = sorted({ev["id"] for ev in events})
    result.check(ids == [expect_track_id],
                 "只创建了一个 track",
                 "ids=%s" % ids)
    switches = target_id_switches(trace)
    result.check(not switches,
                 "主目标 ID 无切换",
                 "switches=%s" % switches)
    return ids, switches


def verify_baseline(result, trace, events, meta):
    common_checks(result, trace, events)

    valid_rows = [row for row in trace if row["target"]["valid"]]
    valid_count = len(valid_rows)
    result.check(valid_count >= meta["min_valid"],
                 f"主目标有效帧数不低于 {meta['min_valid']}",
                 "valid=%d/%d (%.2f%%)" % (
                     valid_count, len(trace),
                     100.0 * valid_count / len(trace)))

    errors = [math.dist(row["target"]["position"], row["measurement"])
              for row in valid_rows if row["measurement"] is not None]
    median_error = statistics.median(errors) if errors else float("nan")
    result.check(median_error <= 0.07,
                 "主目标中位位置误差不高于 7 cm",
                 "median=%.2f cm" % (100.0 * median_error))
    result.info("中位位置误差", "%.2f cm" % (100.0 * median_error))

    coast_frames = [row["frame"] for row in trace
                    if track_status(row, 1) == State.COASTING]
    result.check(coast_frames == meta["expected_coast"],
                 f"自然漏检帧应为 {meta['expected_coast']}",
                 "frames=%s" % coast_frames)

    lost_frames = [row["frame"] for row in trace
                   if track_status(row, 1) == State.LOST]
    result.check(not lost_frames,
                 "基线数据不进入 LOST",
                 "lost frames=%s" % lost_frames)


def verify_stationary_start(result, trace, events, meta):
    static_frames = meta["static_frames"]
    motion_start = meta["motion_start"]
    ids, _ = common_checks(result, trace, events)

    static_valid = [row["frame"] for row in trace[:static_frames]
                    if row["target"]["valid"]]
    result.check(not static_valid,
                 "静止阶段不发布主目标",
                 "valid frames=%s" % static_valid)

    stationary = find_event(events, id=1, to=State.STATIONARY)
    result.check(stationary is not None and
                 stationary["frame"] < motion_start,
                 "静止阶段确认 STATIONARY",
                 "event=%s" % stationary)

    first_dynamic = first_frame(
        trace,
        lambda r: (r["target"]["valid"] and
                   r["target"]["status"] == State.DYNAMIC),
        start=motion_start)
    result.check(first_dynamic is not None and
                 first_dynamic <= motion_start + 15,
                 "开始运动后 1.5 s 内进入 DYNAMIC",
                 "frame=%s (motion_start=%d)" % (first_dynamic, motion_start))
    if first_dynamic is not None:
        result.info("DYNAMIC 确认延迟",
                    "%.1f s" % ((first_dynamic - motion_start) * 0.1))

    invalid_after = (
        [row["frame"] for row in trace[first_dynamic:]
         if not row["target"]["valid"]]
        if first_dynamic is not None else ["<no DYNAMIC>"]
    )
    result.check(not invalid_after,
                 "进入 DYNAMIC 后主目标持续有效",
                 "invalid frames=%s" % invalid_after)

    lost = [ev for ev in events if ev["to"] in (State.COASTING, State.LOST)]
    result.check(not lost, "静止起步过程无 COASTING/LOST", "events=%s" % lost)


def verify_walk_stop_walk(result, trace, events, meta):
    pause_first = meta["pause_first"]
    pause_end = meta["pause_end"]
    resume_idx = meta["resume_idx"]
    common_checks(result, trace, events)

    before = trace[pause_first - 1]
    result.check(before["target"]["valid"] and
                 before["target"]["status"] == State.DYNAMIC,
                 "停车前主目标为 DYNAMIC",
                 "status=%s valid=%s" % (
                     before["target"]["status"], before["target"]["valid"]))

    stationary = next(
        (ev for ev in events
         if ev["id"] == 1 and
         ev["from"] == State.DYNAMIC and
         ev["to"] == State.STATIONARY and
         pause_first <= ev["frame"] < pause_end),
        None)
    result.check(stationary is not None,
                 "停车期间进入 STATIONARY",
                 "event=%s, pause=[%d,%d)" % (
                     stationary, pause_first, pause_end))
    if stationary is not None:
        elapsed = (stationary["frame"] - pause_first) * 0.1
        result.check(elapsed >= meta["static_enter_time"],
                     f"STATIONARY 不早于 static_enter_time={meta['static_enter_time']} s",
                     "elapsed=%.1f s" % elapsed)
        result.info("停车到 STATIONARY 延迟", "%.1f s" % elapsed)

    pause_invalid = [row["frame"] for row in trace[pause_first:pause_end]
                     if not row["target"]["valid"]]
    result.check(not pause_invalid,
                 "停车期间主目标仍有效",
                 "invalid frames=%s" % pause_invalid)

    resumed = first_frame(
        trace,
        lambda r: (r["target"]["valid"] and
                   r["target"]["status"] == State.DYNAMIC),
        start=resume_idx)
    result.check(resumed is not None and resumed <= resume_idx + 10,
                 "重新运动后 1 s 内恢复 DYNAMIC",
                 "frame=%s (resume=%d)" % (resumed, resume_idx))
    if resumed is not None:
        result.info("重新运动到 DYNAMIC 延迟",
                    "%.1f s" % ((resumed - resume_idx) * 0.1))

    lost = [ev for ev in events if ev["to"] in (State.COASTING, State.LOST)]
    result.check(not lost, "停车过程无 COASTING/LOST", "events=%s" % lost)


def verify_occlusion_short(result, trace, events, meta):
    drop_start = meta["drop_start"]
    drop_end = meta["drop_end"]
    common_checks(result, trace, events)

    before = trace[drop_start - 1]
    result.check(before["target"]["valid"] and
                 before["target"]["status"] == State.DYNAMIC,
                 "遮挡前主目标为 DYNAMIC",
                 "status=%s valid=%s" % (
                     before["target"]["status"], before["target"]["valid"]))

    coasting = [row["frame"] for row in trace[drop_start:drop_end]
                if not (row["target"]["valid"] and
                        row["target"]["status"] == State.COASTING)]
    result.check(not coasting,
                 "遮挡期间全部为 COASTING 且目标有效",
                 "non-coasting frames=%s" % coasting)

    lost = [ev for ev in events if ev["to"] == State.LOST]
    result.check(not lost, "0.5 s 遮挡不进入 LOST", "events=%s" % lost)

    after = trace[drop_end]
    result.check(after["target"]["valid"] and
                 after["target"]["status"] == State.DYNAMIC,
                 "遮挡结束后立即恢复 DYNAMIC",
                 "status=%s valid=%s" % (
                     after["target"]["status"], after["target"]["valid"]))
    result.info("COASTING 持续", "%.1f s" % (
        (drop_end - drop_start) * 0.1))


def verify_occlusion_long(result, trace, events, meta):
    drop_start = meta["drop_start"]
    drop_end = meta["drop_end"]
    common_checks(result, trace, events)

    before = trace[drop_start - 1]
    result.check(before["target"]["valid"] and
                 before["target"]["status"] == State.DYNAMIC,
                 "遮挡前主目标为 DYNAMIC",
                 "status=%s valid=%s" % (
                     before["target"]["status"], before["target"]["valid"]))

    lost = find_event(events, id=1, to=State.LOST)
    expected_lost_frame = drop_start + meta["max_coast_frames"]
    result.check(lost is not None and
                 lost["frame"] == expected_lost_frame,
                 f"COASTING {meta['max_coast_frames']} 帧后进入 LOST",
                 "event=%s expected_frame=%d" % (lost, expected_lost_frame))

    # COASTING 期间仍有效；track 进入 LOST 后主目标应失效。
    lost_frames = [row["frame"] for row in trace[drop_start:drop_end]
                   if track_status(row, 1) == State.LOST]
    valid_while_lost = [row["frame"] for row in trace[drop_start:drop_end]
                        if (track_status(row, 1) == State.LOST and
                            row["target"]["valid"])]
    result.check(bool(lost_frames) and not valid_while_lost,
                 "LOST 期间主目标失效",
                 "lost_frames=%s valid_while_lost=%s" % (
                     lost_frames, valid_while_lost))

    # LOST track 保留 lost_keep_time=5 s；2 s 遮挡不应删除它。
    retained = track_status(trace[-1], 1) is not None
    result.check(retained,
                 "LOST track 1 在 2 s 遮挡后仍保留",
                 "final status=%s" % track_status(trace[-1], 1))

    # 仅记录缩放门限，实际关联还会根据协方差调整。
    last_prediction = track_by_id(trace[drop_end - 1], 1)
    measurement = trace[drop_end]["measurement"]
    if last_prediction is not None and measurement is not None:
        error = math.dist(last_prediction["position"], measurement)
        gate = float(meta["lost_gate"])
        result.info("遮挡结束预测误差",
                    "error=%.2f m, lost_gate=%.2f m" % (error, gate))

    reid_frame = first_frame(trace, lambda r: r["target"]["valid"],
                             start=drop_end)
    result.check(reid_frame is not None,
                 "遮挡结束后恢复主目标",
                 "frame=%s" % reid_frame)
    if reid_frame is not None:
        reid_id = trace[reid_frame]["target"]["id"]
        delay = (reid_frame - drop_end) * 0.1
        result.check(reid_id == 1,
                     "re-ID 保持 track id=1",
                     "reid_id=%d at frame %d, 主目标恢复耗时 %.1f s" % (
                         reid_id, reid_frame, delay))
        result.check(reid_frame <= drop_end + 2,
                     "遮挡结束后 0.2 s 内重新关联",
                     "frame=%s (drop_end=%d)" % (reid_frame, drop_end))
        result.info("遮挡结束后主目标恢复耗时", "%.1f s" % delay)
        if lost_frames:
            invalid_total = (reid_frame - lost_frames[0]) * 0.1
            result.info("主目标失效总时长", "%.1f s" % invalid_total)


# ----------------------------------------------------------------------
# 主流程
# ----------------------------------------------------------------------
def load_params(path):
    with path.open("r", encoding="utf-8") as f:
        config = yaml.safe_load(f) or {}
    overrides = config.get("tracker_node", {}).get("ros__parameters", {})
    return TrackerParams(**{f.name: overrides[f.name] for f in fields(TrackerParams)
                            if f.name in overrides})


def default_paths(script_path):
    repo = script_path.resolve().parent.parent
    return (repo / "data/clusters" / "robot_moving.jsonl",
            repo / "src" / "tracking" / "config" / "tracker_params.yaml")


def parse_args(argv=None):
    input_default, params_default = default_paths(Path(__file__))
    parser = argparse.ArgumentParser(
        description="tracker 状态机离线回归（基于 cluster JSONL）",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    parser.add_argument("--input", default=str(input_default),
                        help="cluster JSONL")
    parser.add_argument("--params", default=str(params_default),
                        help="tracker 参数 YAML")
    parser.add_argument("--scenario", action="append", default=None,
                        choices=["baseline_jsonl", "stationary_start",
                                 "walk_stop_walk", "occlusion_0p5s",
                                 "occlusion_2s"],
                        help="只运行指定场景，可重复")
    parser.add_argument("--report", default="",
                        help="可选的 JSON 报告输出路径")
    parser.add_argument("--verbose", action="store_true",
                        help="逐帧打印状态")
    parser.add_argument("--sweep-2s", action="store_true",
                        help="额外扫描 2 s 遮挡窗口，统计 re-ID 成功率")
    windows = parser.add_argument_group("录制帧号从 0 开始，区间不包含 END")
    windows.add_argument("--motion-range", nargs=2, type=int, default=[30, 101],
                         metavar=("START", "END"), help="走停走、遮挡和扫描共用的运动段")
    windows.add_argument("--start-range", nargs=2, type=int, default=[0, 61],
                         metavar=("START", "END"), help="静止起步的运动段")
    windows.add_argument("--static-frames", type=int, default=30, help="起步前冻结帧数")
    windows.add_argument("--stop-local", type=int, default=25, help="运动段内停车帧号")
    windows.add_argument("--pause-frames", type=int, default=40, help="停车持续帧数")
    windows.add_argument("--drop-local", type=int, default=25, help="运动段内遮挡起始帧号")
    windows.add_argument("--min-valid", type=int, default=185, help="全帧基线最少有效帧数")
    windows.add_argument("--expected-coast", nargs="*", type=int, default=[107, 169],
                         help="全帧基线的自然漏检帧号，留空表示无漏检")
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    input_path = Path(args.input).expanduser()
    params_path = Path(args.params).expanduser()
    if not input_path.is_file():
        print("JSONL 不存在: %s" % input_path, file=sys.stderr)
        return 1
    if not params_path.is_file():
        print("参数文件不存在: %s" % params_path, file=sys.stderr)
        return 1

    records = load_records(input_path)
    if not records:
        print("JSONL 没有帧: %s" % input_path, file=sys.stderr)
        return 1
    try:
        params = load_params(params_path)
        scenarios = build_scenarios(records, params, args)
    except (ValueError, RuntimeError) as exc:
        print(f"回归场景配置错误: {exc}", file=sys.stderr)
        return 1
    if args.scenario:
        wanted = set(args.scenario)
        scenarios = [s for s in scenarios if s[0] in wanted]
        if not scenarios:
            print("没有匹配的场景", file=sys.stderr)
            return 1

    rclpy.init(args=[])
    results = []
    report_scenarios = []
    sweep_results = []
    try:
        for name, description, scenario_records, meta in scenarios:
            print("\n=== %s ===" % name)
            print("  %s" % description)
            trace = run_scenario(scenario_records, params)
            events = state_events(trace)

            result = Result(name, description)
            if name == "baseline_jsonl":
                verify_baseline(result, trace, events, meta)
            elif name == "stationary_start":
                verify_stationary_start(result, trace, events, meta)
            elif name == "walk_stop_walk":
                verify_walk_stop_walk(result, trace, events, meta)
            elif name == "occlusion_0p5s":
                verify_occlusion_short(result, trace, events, meta)
            elif name == "occlusion_2s":
                verify_occlusion_long(result, trace, events, meta)
            results.append(result)

            for check in result.checks:
                mark = "PASS" if check["ok"] else "FAIL"
                line = "  [%s] %s" % (mark, check["label"])
                if check["detail"]:
                    line += "  (%s)" % check["detail"]
                print(line)
            for metric in result.metrics:
                line = "  [INFO] %s" % metric["label"]
                if metric["detail"]:
                    line += "  (%s)" % metric["detail"]
                print(line)

            print("  状态变化:")
            for ev in events:
                print("    frame %3d track %d: %s -> %s" % (
                    ev["frame"], ev["id"], ev["from"], ev["to"]))

            if args.verbose:
                print("  逐帧:")
                for row in trace:
                    track_text = ", ".join(
                        "%d:%s(h%d/m%d)" % (
                            t["id"], t["status"], t["hits"], t["misses"])
                        for t in row["tracks"])
                    target_text = (
                        "%s id=%d" % (row["target"]["status"],
                                      row["target"]["id"])
                        if row["target"]["valid"] else "INVALID")
                    print("    %3d t=%.1f target=%s tracks=[%s]" % (
                        row["frame"], row["time"],
                        target_text, track_text))

            report_scenarios.append({
                "name": name,
                "description": description,
                "passed": result.passed,
                "meta": meta,
                "checks": result.checks,
                "metrics": result.metrics,
                "events": events,
                "trace": trace if args.verbose else None,
            })

        if args.sweep_2s:
            print("\n=== 2 s 遮挡窗口扫描 ===")
            sweep_results = occlusion_2s_sweep(records, params, args.motion_range)
            print("  drop_local  error(m)  reid_id  delay(s)")
            for row in sweep_results:
                print("  %10d  %8.2f  %7d  %7.1f" % (
                    row["drop_local"], row["error"],
                    row["reid_id"], row["delay"]))
            ok_count = sum(1 for row in sweep_results if row["reid_ok"])
            print("  re-ID 保持同一 ID: %d/%d" % (
                ok_count, len(sweep_results)))
    finally:
        if rclpy.ok():
            rclpy.shutdown()

    print("\n=== 汇总 ===")
    failed = 0
    for result in results:
        mark = "PASS" if result.passed else "FAIL"
        if not result.passed:
            failed += 1
        print("  [%s] %s — %s" % (mark, result.name, result.description))
    print("  %d/%d 场景通过" % (len(results) - failed, len(results)))

    if args.report:
        report = {
            "input": str(input_path),
            "params": str(params_path),
            "scenarios": report_scenarios,
            "occlusion_2s_sweep": sweep_results,
        }
        report_path = Path(args.report).expanduser()
        report_path.parent.mkdir(parents=True, exist_ok=True)
        with report_path.open("w", encoding="utf-8") as f:
            json.dump(report, f, ensure_ascii=False, indent=2)
        print("  报告已写入: %s" % report_path)

    return 0 if failed == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
