#!/usr/bin/env python3
"""Fly the planner through random worlds, headless, and grade each run against ground truth.

Run inside the container (nothing else may be simulating in it):
    python3 /scripts/eval.py --seeds 1-20
    python3 /scripts/eval.py --seeds 17-30 --resume /ws/logs/eval/<run folder>  # continue a run
    python3 /scripts/eval.py --regrade /ws/logs/eval/<run folder>   # re-score saved runs

For every seed: generate world rand_<seed>, start PX4 + Gazebo, start mapping, record MCAP,
fly the planner from (0, 0) to (40, 0) at 2 m, shut down, then grade with Gazebo's true pose
(which PX4's simulation logs as vehicle_local_position_groundtruth in its flight log).
Results go to /ws/logs/eval/<date-time>/: results.csv, summary.md, and per-seed MCAP + plot.
PX4 flight logs (.ulg, ~20 MB) are kept only for runs that did not succeed.
"""
import argparse
import csv
import datetime
import json
import math
import os
import pathlib
import shutil
import signal
import subprocess
import sys
import time

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

GOAL = np.array([40.0, 0.0, 2.0])
ORIGIN_HEIGHT = 0.24       # PX4's origin is the drone's centre at spawn, 0.24 m above ground
DRONE_RADIUS = 0.35        # x500 centre to propeller tip, roughly
FLIGHT_TIMEOUT = 180       # s
ULOG_DIR = pathlib.Path('/opt/PX4-Autopilot/build/px4_sitl_default/rootfs/log')
TOPICS = ['/fmu/out/vehicle_odometry', '/planning/path', '/planning/plan_time_ms']


def log(text):
    print(f'[{datetime.datetime.now():%H:%M:%S}] {text}', flush=True)


def start(cmd, logfile, env=None):
    """Start a process in its own process group, so it can be stopped with all its children."""
    return subprocess.Popen(cmd, stdout=open(logfile, 'w'), stderr=subprocess.STDOUT,
                            env=env, start_new_session=True)


def stop(proc, timeout=10):
    if proc.poll() is not None:
        return
    try:
        os.killpg(proc.pid, signal.SIGTERM)
        proc.wait(timeout)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid, signal.SIGKILL)
        proc.wait()
    except ProcessLookupError:
        pass


def wait_for(path, text, timeout, fail_text=None):
    end = time.time() + timeout
    while time.time() < end:
        content = pathlib.Path(path).read_text(errors='ignore')
        if text in content:
            return True
        if fail_text and fail_text in content:
            return False
        time.sleep(1)
    return False


def fly(seed, folder):
    """Run one mission. Returns the planner's outcome; the MCAP is left in folder/mcap."""
    world = f'rand_{seed}'
    subprocess.run(['python3', '/scripts/make_world.py', '--random', str(seed)],
                   check=True, capture_output=True)
    folder.mkdir(parents=True)
    started = time.time()
    procs = []
    try:
        env = dict(os.environ, WORLD=world, HEADLESS='1')
        procs.append(start(['bash', '-c', 'tail -f /dev/null | /scripts/sim.sh'],
                           folder / 'sim.log', env))
        if not wait_for(folder / 'sim.log', 'Startup script returned successfully', 120,
                        'Startup script returned with return value'):
            return 'sim_error', ''
        time.sleep(10)  # let PX4's estimator settle
        procs.append(start(['ros2', 'launch', 'mapping', 'mapping.launch.py', 'rviz:=false'],
                           folder / 'mapping.log'))
        procs.append(start(['ros2', 'bag', 'record', '-s', 'mcap', '-o', str(folder / 'mcap'),
                            *TOPICS], folder / 'bag.log'))
        time.sleep(5)
        goal = ', '.join(str(v) for v in GOAL)
        try:
            planner = subprocess.run(
                ['ros2', 'run', 'planning', 'planner_node', '--ros-args', '-p', f'goal:=[{goal}]'],
                capture_output=True, text=True, timeout=FLIGHT_TIMEOUT)
            output = planner.stdout + planner.stderr
            outcome = 'reached' if planner.returncode == 0 else 'planner_failed'
        except subprocess.TimeoutExpired as e:
            output = (e.stdout or b'').decode(errors='ignore') if isinstance(e.stdout, bytes) else (e.stdout or '')
            outcome = 'timeout'
        (folder / 'planner.log').write_text(output)
        return outcome, output
    finally:
        # Recorder first, so the MCAP file is closed properly.
        for proc in reversed(procs):
            stop(proc)
        # Gazebo is started in the background by PX4's startup script and can outlive it.
        subprocess.run(['pkill', '-f', '[g]z sim'], check=False)
        time.sleep(2)
        subprocess.run(['pkill', '-9', '-f', '[g]z sim'], check=False)  # some ignore SIGTERM
        subprocess.run(['pkill', '-x', 'px4'], check=False)
        time.sleep(2)
        logs = [f for f in ULOG_DIR.glob('*/*.ulg') if f.stat().st_mtime > started]
        if logs:
            shutil.move(max(logs, key=lambda f: f.stat().st_mtime), folder / 'flight.ulg')


# --- Grading --------------------------------------------------------------------------------

def read_bag(path):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    data = {name: [] for name in TOPICS}
    while reader.has_next():
        topic, raw, stamp = reader.read_next()
        if topic in data:
            data[topic].append((stamp * 1e-9, deserialize_message(raw, get_message(types[topic]))))
    return data


def to_map(position):
    """PX4 local NED (origin at the drone's start) -> map/Gazebo frame (ENU, z from the ground)."""
    return np.stack([position['y'], position['x'], -position['z'] + ORIGIN_HEIGHT], axis=1)


def clearance(points, layout):
    """Distance from each point to the nearest obstacle surface (m)."""
    best = np.full(len(points), np.inf)
    for x, y, base, sx, sy, sz in layout['boxes']:
        lo, hi = np.array([x - sx / 2, y - sy / 2, base]), np.array([x + sx / 2, y + sy / 2, base + sz])
        best = np.minimum(best, np.linalg.norm(np.maximum(np.maximum(lo - points, points - hi), 0), axis=1))
    for x, y, r, h in layout['pillars']:
        radial = np.maximum(np.hypot(points[:, 0] - x, points[:, 1] - y) - r, 0)
        best = np.minimum(best, np.hypot(radial, np.maximum(points[:, 2] - h, 0)))
    return best


def grade(seed, folder, outcome):
    layout = json.loads(pathlib.Path(f'/ws/worlds/rand_{seed}.json').read_text())
    row = {'seed': seed, 'outcome': outcome}
    try:
        data = read_bag(folder / 'mcap')
    except Exception as e:  # noqa: BLE001  (a run that crashed early may have no usable bag)
        row['result'] = 'no_data'
        row['note'] = str(e)[:80]
        return row

    # Gazebo's true pose and PX4's estimate, from PX4's flight log (same clock for both).
    try:
        from pyulog import ULog
        ulog = ULog(str(folder / 'flight.ulg'),
                    ['vehicle_local_position', 'vehicle_local_position_groundtruth'])
        logged = {d.name: d.data for d in ulog.data_list}
        gt, est = logged['vehicle_local_position_groundtruth'], logged['vehicle_local_position']
    except Exception as e:  # noqa: BLE001
        row['result'] = 'no_data'
        row['note'] = f'no ground truth: {e}'[:80]
        return row
    t = gt['timestamp'] * 1e-6
    xyz = to_map(gt)
    airborne = xyz[:, 2] > 0.6

    gap = clearance(xyz[airborne], layout) if airborne.any() else np.array([np.inf])
    at_goal = np.flatnonzero(np.linalg.norm(xyz - GOAL, axis=1) < 0.6)
    takeoff = t[np.flatnonzero(airborne)[0]] if airborne.any() else None
    row['min_clearance_m'] = round(float(gap.min()), 2)
    row['collided'] = bool(gap.min() < DRONE_RADIUS)
    row['reached_truth'] = bool(len(at_goal))
    row['time_s'] = round(float(t[at_goal[0]] - takeoff), 1) if len(at_goal) and takeoff else ''
    end = at_goal[0] + 1 if len(at_goal) else len(xyz)
    flown = xyz[:end][airborne[:end]]
    row['distance_m'] = round(float(np.sum(np.linalg.norm(np.diff(flown, axis=0), axis=1))), 1) if len(flown) > 1 else 0
    row['plans'] = len(data['/planning/path'])
    plan_ms = np.array([m.data for _, m in data['/planning/plan_time_ms']])
    row['plan_ms_mean'] = round(float(plan_ms.mean()), 1) if len(plan_ms) else ''
    row['plan_ms_max'] = round(float(plan_ms.max()), 1) if len(plan_ms) else ''

    # How far PX4's estimate is from the truth (the planner and map both rely on it).
    idx = np.clip(np.searchsorted(t, est['timestamp'] * 1e-6), 0, len(t) - 1)
    row['estimate_error_m'] = round(float(np.mean(np.linalg.norm(to_map(est) - xyz[idx], axis=1))), 2)

    if row['collided']:
        row['result'] = 'collision'
    elif row['reached_truth'] and outcome == 'reached':
        row['result'] = 'success'
    else:
        row['result'] = outcome
    plot(seed, folder, layout, xyz, data['/planning/path'], row)
    return row


def plot(seed, folder, layout, xyz, plans, row):
    fig, ax = plt.subplots(figsize=(11, 4.5))
    for x, y, _, sx, sy, _ in layout['boxes']:
        ax.add_patch(plt.Rectangle((x - sx / 2, y - sy / 2), sx, sy, color='0.6'))
    for x, y, r, _ in layout['pillars']:
        ax.add_patch(plt.Circle((x, y), r, color='tab:orange'))
    for _, p in plans:
        line = np.array([[q.pose.position.x, q.pose.position.y] for q in p.poses])
        ax.plot(line[:, 0], line[:, 1], color='tab:pink', alpha=0.3, linewidth=1)
    ax.plot(xyz[:, 0], xyz[:, 1], color='tab:blue', linewidth=2)
    ax.plot(*GOAL[:2], 'g*', markersize=14)
    ax.set(xlim=(-4, 46), ylim=(-9, 9), aspect='equal', xlabel='east (m)', ylabel='north (m)',
           title=f'seed {seed}: {row["result"]}, min clearance {row["min_clearance_m"]} m')
    fig.tight_layout()
    fig.savefig(folder / 'flight.png', dpi=90)
    plt.close(fig)


def summarise(rows, out):
    n = len(rows)
    ok = [r for r in rows if r['result'] == 'success']

    def stat(key, subset):
        values = [r[key] for r in subset if r.get(key) not in ('', None)]
        return f'{np.mean(values):.1f}' if values else '-'

    counts = {}
    for r in rows:
        counts[r['result']] = counts.get(r['result'], 0) + 1
    lines = [
        f'# Evaluation: {n} random worlds',
        '',
        f'- **Success: {len(ok)}/{n} ({100 * len(ok) / max(n, 1):.0f}%)**',
        f'- Outcomes: ' + ', '.join(f'{k} {v}' for k, v in sorted(counts.items())),
        f'- Successful runs: mean time {stat("time_s", ok)} s, mean distance {stat("distance_m", ok)} m',
        f'- Mean min clearance (all runs): {stat("min_clearance_m", rows)} m '
        f'(collision if < {DRONE_RADIUS} m)',
        f'- Planning time per replan: mean {stat("plan_ms_mean", rows)} ms, '
        f'worst {max([r["plan_ms_max"] for r in rows if r.get("plan_ms_max") not in ("", None)] or [0]):.0f} ms',
        f'- PX4 position estimate vs truth: mean error {stat("estimate_error_m", rows)} m',
        '',
        'Success = reached the goal (within 0.6 m, true position) without coming closer than '
        f'{DRONE_RADIUS} m to an obstacle. Ideal sensors: no depth or pose noise added.',
    ]
    (out / 'summary.md').write_text('\n'.join(lines) + '\n')
    print('\n'.join(lines))


def write_csv(rows, out):
    keys = ['seed', 'result', 'outcome', 'time_s', 'distance_m', 'min_clearance_m', 'collided',
            'reached_truth', 'plans', 'plan_ms_mean', 'plan_ms_max', 'estimate_error_m', 'note']
    with open(out / 'results.csv', 'w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=keys, extrasaction='ignore')
        writer.writeheader()
        writer.writerows(rows)


def load_csv(path):
    """Rows from an earlier results.csv, with numbers and booleans converted back."""
    def value(text):
        if text in ('True', 'False'):
            return text == 'True'
        try:
            return int(text)
        except ValueError:
            try:
                return float(text)
            except ValueError:
                return text
    with open(path) as f:
        return [{k: value(v) for k, v in row.items()} for row in csv.DictReader(f)]


def parse_seeds(text):
    seeds = []
    for part in text.split(','):
        lo, _, hi = part.partition('-')
        seeds += list(range(int(lo), int(hi or lo) + 1))
    return seeds


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--seeds', default='1-10', help='e.g. 1-20 or 3,7,9')
    parser.add_argument('--regrade', type=pathlib.Path, help='re-score an earlier run folder')
    parser.add_argument('--resume', type=pathlib.Path,
                        help='add seeds to an earlier run folder (seeds already graded are skipped)')
    args = parser.parse_args()

    if args.regrade:
        out = args.regrade
        rows = []
        for folder in sorted(out.glob('seed_*'), key=lambda p: int(p.name[5:])):
            seed = int(folder.name[5:])
            planner_log = (folder / 'planner.log').read_text(errors='ignore') if (folder / 'planner.log').exists() else ''
            outcome = 'reached' if 'Mission complete' in planner_log else (
                'timeout' if not planner_log else 'planner_failed')
            rows.append(grade(seed, folder, outcome))
    else:
        if args.resume:
            out = args.resume
            rows = load_csv(out / 'results.csv')
        else:
            out = pathlib.Path('/ws/logs/eval') / datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
            out.mkdir(parents=True)
            rows = []
        done = {r['seed'] for r in rows}
        for seed in parse_seeds(args.seeds):
            if seed in done:
                continue
            folder = out / f'seed_{seed}'
            if folder.exists():
                shutil.rmtree(folder)  # an interrupted attempt
            log(f'seed {seed}: flying')
            outcome, _ = fly(seed, folder)
            row = grade(seed, folder, outcome)
            rows.append(row)
            if row['result'] == 'success':
                (folder / 'flight.ulg').unlink(missing_ok=True)
            log(f'seed {seed}: {row["result"]} (clearance {row.get("min_clearance_m")} m, '
                f'time {row.get("time_s")} s)')
            write_csv(rows, out)  # keep partial results if interrupted
    write_csv(rows, out)
    summarise(rows, out)
    log(f'results in {out}')


if __name__ == '__main__':
    sys.exit(main())
