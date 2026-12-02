#!/usr/bin/env python3
"""Write a synthetic EuRoC-format sequence with a known motion, to test the IMU math.

    python3 /scripts/make_synthetic_euroc.py /ws/vio_data/synthetic [--noise]

The body flies a circle while bobbing up and down, turning to face along the circle and
rolling slightly. IMU readings are computed exactly from that motion (no noise unless --noise),
so integrating them should reproduce the ground truth almost perfectly.
"""
import argparse
import os

import numpy as np
from scipy.spatial.transform import Rotation

RATE = 200.0      # Hz, like EuRoC's IMU
DURATION = 60.0   # s
G = np.array([0.0, 0.0, -9.81])


def pose(t):
    w = 0.3  # rad/s around a 5 m circle
    p = np.array([5 * np.cos(w * t), 5 * np.sin(w * t), 1.5 + 0.5 * np.sin(2 * w * t)])
    yaw = w * t + np.pi / 2
    roll = 0.15 * np.sin(1.3 * t)
    pitch = 0.1 * np.sin(0.7 * t)
    return p, Rotation.from_euler('ZYX', [yaw, pitch, roll])


def derivatives(t, h=1e-4):
    """Velocity, acceleration (world) and angular velocity (body) by central differences."""
    p0, r0 = pose(t)
    pm, rm = pose(t - h)
    pp, rp = pose(t + h)
    v = (pp - pm) / (2 * h)
    a = (pp - 2 * p0 + pm) / h**2
    omega = (rm.inv() * rp).as_rotvec() / (2 * h)   # body-frame rate, from R(t-h) to R(t+h)
    # Express the rate in the frame at t (it was measured relative to t-h).
    omega = (r0.inv() * rm).apply(omega)
    return v, a, omega


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out')
    parser.add_argument('--noise', action='store_true',
                        help='add EuRoC-like IMU noise and a small constant bias')
    args = parser.parse_args()
    rng = np.random.default_rng(0)
    bg = np.array([0.002, -0.001, 0.0015]) if args.noise else np.zeros(3)
    ba = np.array([0.02, -0.015, 0.03]) if args.noise else np.zeros(3)

    imu_dir = os.path.join(args.out, 'mav0', 'imu0')
    gt_dir = os.path.join(args.out, 'mav0', 'state_groundtruth_estimate0')
    os.makedirs(imu_dir, exist_ok=True)
    os.makedirs(gt_dir, exist_ok=True)
    t0 = 1_400_000_000_000_000_000  # ns, roughly EuRoC's epoch
    with open(os.path.join(imu_dir, 'data.csv'), 'w') as imu, \
         open(os.path.join(gt_dir, 'data.csv'), 'w') as gt:
        imu.write('#timestamp [ns],w_RS_S_x,w_RS_S_y,w_RS_S_z,a_RS_S_x,a_RS_S_y,a_RS_S_z\n')
        gt.write('#timestamp,p_x,p_y,p_z,q_w,q_x,q_y,q_z,v_x,v_y,v_z,'
                 'bw_x,bw_y,bw_z,ba_x,ba_y,ba_z\n')
        for k in range(int(DURATION * RATE) + 1):
            t = k / RATE
            stamp = t0 + round(t * 1e9)
            p, r = pose(t)
            v, a, omega = derivatives(t)
            specific_force = r.inv().apply(a - G)   # what an accelerometer measures
            gyro, accel = omega + bg, specific_force + ba
            if args.noise:
                gyro = gyro + rng.normal(0, 1.7e-4 * np.sqrt(RATE), 3)   # EuRoC gyro noise density
                accel = accel + rng.normal(0, 2.0e-3 * np.sqrt(RATE), 3)  # EuRoC accel noise density
            imu.write(f'{stamp},' + ','.join(f'{x:.9f}' for x in (*gyro, *accel)) + '\n')
            qx, qy, qz, qw = r.as_quat()
            # Ground truth carries zero biases: a real estimator would not know them.
            gt.write(f'{stamp},' + ','.join(f'{x:.9f}' for x in (*p, qw, qx, qy, qz, *v)) +
                     ',0,0,0,0,0,0\n')
    print(f'wrote {args.out}: {int(DURATION * RATE) + 1} samples, noise={args.noise}')


if __name__ == '__main__':
    main()
