#!/usr/bin/env python3
"""Plot a recorded planning flight over the true obstacle course, and measure clearance.

Record during a flight (inside the container):
  ros2 bag record -s mcap -o /ws/logs/mission /fmu/out/vehicle_odometry /planning/path
Then:
  python3 /scripts/plot_mission.py /ws/logs/mission

Clearance uses PX4's position estimate, not Gazebo's true position.
"""
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

sys.path.insert(0, '/scripts')
import make_world  # noqa: E402

ORIGIN_HEIGHT = 0.24


def read(bag):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    data = {name: [] for name in types}
    while reader.has_next():
        topic, raw, stamp = reader.read_next()
        data[topic].append((stamp * 1e-9, deserialize_message(raw, get_message(types[topic]))))
    return data


def obstacles():
    out = [((x - sx / 2, y - sy / 2, b), (x + sx / 2, y + sy / 2, b + sz))
           for x, y, b, sx, sy, sz, _ in make_world.boxes if sz > 0.05]
    for x, y, r, h, _ in make_world.pillars:
        out.append(('pillar', (x, y, r, h)))
    return out


def clearance(points):
    """Distance from each point to the nearest obstacle surface (m)."""
    best = np.full(len(points), np.inf)
    for item in obstacles():
        if item[0] == 'pillar':
            x, y, r, h = item[1]
            radial = np.maximum(np.hypot(points[:, 0] - x, points[:, 1] - y) - r, 0)
            vertical = np.maximum(points[:, 2] - h, 0)
            d = np.hypot(radial, vertical)
        else:
            lo, hi = np.array(item[0]), np.array(item[1])
            d = np.linalg.norm(np.maximum(np.maximum(lo - points, points - hi), 0), axis=1)
        best = np.minimum(best, d)
    return best


def main():
    bag = sys.argv[1]
    data = read(bag)
    odom = [m for _, m in data['/fmu/out/vehicle_odometry']]
    path = np.array([[m.position[1], m.position[0], -m.position[2] + ORIGIN_HEIGHT] for m in odom])
    airborne = path[path[:, 2] > 0.6]
    gap = clearance(airborne)
    i = int(np.argmin(gap))
    print(f'flew {np.sum(np.linalg.norm(np.diff(airborne, axis=0), axis=1)):.1f} m, '
          f'min clearance {gap[i]:.2f} m at ({airborne[i, 0]:.1f}, {airborne[i, 1]:.1f}, '
          f'{airborne[i, 2]:.1f})')
    plans = data.get('/planning/path', [])
    print(f'{len(plans)} plans published')

    fig, ax = plt.subplots(figsize=(11, 5))
    for item in obstacles():
        if item[0] == 'pillar':
            x, y, r, _ = item[1]
            ax.add_patch(plt.Circle((x, y), r, color='tab:orange'))
        else:
            lo, hi = item
            ax.add_patch(plt.Rectangle(lo[:2], hi[0] - lo[0], hi[1] - lo[1], color='0.6'))
    for _, p in plans:
        xy = np.array([[q.pose.position.x, q.pose.position.y] for q in p.poses])
        ax.plot(xy[:, 0], xy[:, 1], color='tab:pink', alpha=0.35, linewidth=1)
    ax.plot(path[:, 0], path[:, 1], color='tab:blue', linewidth=2, label='flown')
    ax.plot([], [], color='tab:pink', label='plans (faded)')
    ax.set(xlim=(-3, 45), ylim=(-9, 9), aspect='equal', xlabel='east (m)', ylabel='north (m)',
           title=f'Planned flight, min clearance {gap[i]:.2f} m')
    ax.legend(loc='upper left')
    fig.tight_layout()
    out = bag.rstrip('/') + '.png'
    fig.savefig(out, dpi=110)
    print('plot saved to', out)


if __name__ == '__main__':
    main()
