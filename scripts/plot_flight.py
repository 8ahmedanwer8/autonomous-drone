#!/usr/bin/env python3
"""Plot a recorded flight (MCAP) and report how closely it reached each waypoint.

Run inside the container:  python3 /scripts/plot_flight.py /ws/logs/square
"""
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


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


def main():
    bag = sys.argv[1]
    data = read(bag)
    position = data['/fmu/out/vehicle_local_position_v1']
    setpoints = data['/fmu/in/trajectory_setpoint']

    start, end = setpoints[0][0], setpoints[-1][0]
    t = np.array([s for s, _ in position])
    # PX4 is NED (z down). Flip z so the plots read as altitude.
    north = np.array([m.x for _, m in position])
    east = np.array([m.y for _, m in position])
    up = np.array([-m.z for _, m in position])

    targets = []
    for _, m in setpoints:
        p = (float(m.position[0]), float(m.position[1]), float(-m.position[2]))
        if not targets or np.linalg.norm(np.subtract(p, targets[-1])) > 1e-3:
            targets.append(p)

    flying = (t >= start) & (t <= end)
    path = np.stack([north, east, up], axis=1)[flying]
    print(f'offboard phase: {end - start:.1f} s, max altitude {up.max():.2f} m')
    for i, target in enumerate(targets, 1):
        closest = np.linalg.norm(path - target, axis=1).min()
        print(f'  waypoint {i}: closest approach {closest:.2f} m')

    fig, (top, side) = plt.subplots(1, 2, figsize=(11, 4.5))
    top.plot(east, north, label='flown')
    top.plot([p[1] for p in targets], [p[0] for p in targets], 'kx', label='waypoints')
    top.set(xlabel='east (m)', ylabel='north (m)', title='Top view', aspect='equal')
    top.legend(loc='center')
    side.plot(t - start, up)
    side.set(xlabel='time since first setpoint (s)', ylabel='altitude (m)', title='Altitude',
             xlim=(-3, end - start + 15))
    fig.tight_layout()
    out = bag.rstrip('/') + '.png'
    fig.savefig(out, dpi=110)
    print('plot saved to', out)


if __name__ == '__main__':
    main()
