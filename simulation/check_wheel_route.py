#!/usr/bin/env python3
"""核对轮驱路线记录：完成度、停车、横向偏差、轮子里程与车体位移。"""
import argparse
import json
import math
from pathlib import Path

WHEEL_RADIUS_M = 0.0758


def route_arc(waypoints):
    arc = [0.0]
    for a, b in zip(waypoints, waypoints[1:]):
        arc.append(arc[-1] + math.dist(a, b))
    return arc


def project_sequential(x, y, waypoints, arc, index, progress):
    """只在当前位置前方的路径窗口里找最近点，避免自交/回程重复段误判。"""
    last = len(waypoints) - 2
    start = min(index, last)
    best = (math.inf, progress, start)
    for k in range(start, min(last, start + 16) + 1):
        ax, ay = waypoints[k]
        bx, by = waypoints[k + 1]
        vx, vy = bx - ax, by - ay
        length_sq = vx * vx + vy * vy
        if length_sq <= 0:
            continue
        ratio = max(0.0, min(1.0, ((x - ax) * vx + (y - ay) * vy) / length_sq))
        distance = math.hypot(x - (ax + ratio * vx), y - (ay + ratio * vy))
        if distance < best[0]:
            best = (distance, max(progress, arc[k] + ratio * (arc[k + 1] - arc[k])), k)
    return best[1], best[2], best[0]


def summarize(record, route):
    rows = [json.loads(line) for line in Path(record).open() if line.strip()]
    waypoints = [tuple(point) for point in route['waypoints']]
    arc = route_arc(waypoints)
    holds = [{'waypoint': block[0]['waypoint'],
              'duration_s': round(block[-1]['stamp'] - block[0]['stamp'] + 0.05, 2)}
             for block in _hold_blocks(rows)]
    index, progress = 0, 0.0
    cross_track = []
    body_distance = wheel_distance = 0.0
    moving_rows = motor_rows = 0
    max_step = 0.0
    for previous, current in zip(rows, rows[1:]):
        dt = current['stamp'] - previous['stamp']
        if dt <= 0 or dt > 0.2:
            continue
        step = math.dist((previous['x'], previous['y']), (current['x'], current['y']))
        body_distance += step
        max_step = max(max_step, step)
        left = 0.5 * (previous['wheels'].get('front_left_wheel_joint', 0.0) +
                      previous['wheels'].get('rear_left_wheel_joint', 0.0))
        right = 0.5 * (previous['wheels'].get('front_right_wheel_joint', 0.0) +
                       previous['wheels'].get('rear_right_wheel_joint', 0.0))
        wheel_distance += WHEEL_RADIUS_M * 0.5 * (left + right) * dt
        if step / dt > 0.1:
            moving_rows += 1
            if max(abs(left), abs(right)) > 0.5:
                motor_rows += 1
    for row in rows:
        progress, index, distance = project_sequential(
            row['x'], row['y'], waypoints, arc, index, progress)
        if row['mode'] == 'drive':
            cross_track.append(distance)
    final = rows[-1]
    end_distance = math.dist((final['x'], final['y']), waypoints[-1])
    return {
        'samples': len(rows),
        'sim_duration_s': round(final['stamp'] - rows[0]['stamp'], 2),
        'route_length_m': round(arc[-1], 2),
        'progress_m': round(progress, 2),
        'end_distance_m': round(end_distance, 3),
        'final_mode': final['mode'],
        'stalled_samples': sum(row['mode'] == 'stalled' for row in rows),
        'holds': holds,
        'max_cross_track_m': round(max(cross_track), 3) if cross_track else None,
        'p95_cross_track_m': round(sorted(cross_track)[int(0.95 * (len(cross_track) - 1))], 3)
        if cross_track else None,
        'body_path_m': round(body_distance, 2),
        'wheel_travel_m': round(wheel_distance, 2),
        'wheel_to_body_ratio': round(wheel_distance / body_distance, 3)
        if body_distance > 0 else None,
        'max_step_m': round(max_step, 4),
        'motor_active_fraction': round(motor_rows / moving_rows, 3) if moving_rows else 0.0,
    }


def _hold_blocks(rows):
    block = []
    for row in rows:
        if row['mode'] == 'hold':
            block.append(row)
        elif block:
            yield block
            block = []
    if block:
        yield block


def main():
    root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('record', type=Path)
    parser.add_argument('--route', type=Path,
                        default=root / 'simulation/routes/east_spawn_route.json')
    args = parser.parse_args()
    route = json.loads(args.route.read_text())
    report = summarize(args.record, route)
    print(json.dumps(report, ensure_ascii=False, indent=2))
    expected_holds = [item['waypoint'] for item in route.get('stops', [])]
    failures = []
    if report['final_mode'] != 'done':
        failures.append('route not done')
    if report['stalled_samples']:
        failures.append('stalled samples present')
    if report['end_distance_m'] > 0.2:
        failures.append('end pose too far from last waypoint')
    if [item['waypoint'] for item in report['holds']] != expected_holds:
        failures.append('hold waypoints differ from route stops')
    for item, expected in zip(report['holds'], route.get('stops', [])):
        if item['duration_s'] < expected['hold_s'] - 0.2:
            failures.append(f'hold at {item["waypoint"]} too short')
    if report['max_step_m'] > 0.12:
        failures.append('single-step jump suggests teleport')
    if report['max_cross_track_m'] is None or report['max_cross_track_m'] > 0.5:
        failures.append('cross-track error too large')
    if report['motor_active_fraction'] < 0.9:
        failures.append('body moved without wheel motion')
    if report['wheel_to_body_ratio'] is None or not 0.75 <= report['wheel_to_body_ratio'] <= 1.3:
        failures.append('wheel travel does not match body travel')
    if failures:
        raise SystemExit('FAIL: ' + '; '.join(failures))


if __name__ == '__main__':
    main()
