#!/usr/bin/env python3
"""Draw the current map from above and compare it with the true obstacle course.

Run inside the container while mapping_node is running:  python3 /scripts/plot_map.py
"""
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import rclpy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2

sys.path.insert(0, '/scripts')
import make_world  # noqa: E402  (the true obstacle layout)

OUT = '/ws/maps/map.png'


def get_map():
    rclpy.init()
    node = rclpy.create_node('plot_map')
    got = []
    node.create_subscription(PointCloud2, '/mapping/occupied', got.append, 1)
    end = node.get_clock().now().nanoseconds + 10e9
    while not got and node.get_clock().now().nanoseconds < end:
        rclpy.spin_once(node, timeout_sec=0.2)
    rclpy.shutdown()
    if not got:
        sys.exit('No map received. Is mapping_node running?')
    return np.array([[p[0], p[1], p[2]] for p in point_cloud2.read_points(got[0])]).reshape(-1, 3)


def true_boxes():
    """Every obstacle as (min corner, max corner). Pillars are treated as square."""
    boxes = [((x - sx / 2, y - sy / 2, base), (x + sx / 2, y + sy / 2, base + sz))
             for x, y, base, sx, sy, sz, _ in make_world.boxes]
    boxes += [((x - r, y - r, 0), (x + r, y + r, h)) for x, y, r, h, _ in make_world.pillars]
    return boxes


def main():
    points = get_map()
    obstacles = points[points[:, 2] > 0.4]      # ignore the floor
    print(f'{len(points)} occupied voxels, {len(obstacles)} above the floor')
    boxes = true_boxes()
    if len(obstacles):
        distance = np.min([np.linalg.norm(
            np.maximum(np.maximum(np.array(lo) - obstacles, obstacles - np.array(hi)), 0), axis=1)
            for lo, hi in boxes], axis=0)
        print(f'within 0.3 m of a real obstacle: {100 * np.mean(distance < 0.3):.1f} %')

    fig, ax = plt.subplots(figsize=(10, 6))
    for lo, hi in boxes:
        if hi[2] > 0.4:
            ax.add_patch(plt.Rectangle(lo[:2], hi[0] - lo[0], hi[1] - lo[1],
                                       fill=False, color='black', linewidth=0.8))
    if len(obstacles):
        dots = ax.scatter(obstacles[:, 0], obstacles[:, 1], c=obstacles[:, 2], s=6, marker='s')
        fig.colorbar(dots, label='height (m)')
    ax.set(xlim=(-12, 48), ylim=(-16, 16), aspect='equal', xlabel='east (m)', ylabel='north (m)',
           title='Mapped voxels (colour) over true obstacles (outline)')
    fig.tight_layout()
    import os
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    fig.savefig(OUT, dpi=110)
    print('plot saved to', OUT)


if __name__ == '__main__':
    main()
