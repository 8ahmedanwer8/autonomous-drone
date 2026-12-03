#!/usr/bin/env python3
"""Frames for the VIO demo video: a top-down map drawn live, synced to the camera images.

    python3 /scripts/make_vio_animation.py <sequence> <msckf.tum> <imu_only.tum> <out dir> \
        [--start 0] [--duration 90] [--step 3]

Writes out_dir/frame_00000.png ... (752x480, the same height as one EuRoC camera image), one per
`step` camera frames, so the frames can be placed next to the tracking video and played back
`step` times faster. Frame i of the tracking video is camera image i of mav0/cam0/data.csv.
"""
import argparse
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


def load_tum(path):
    d = np.loadtxt(path)
    return d[:, 0], d[:, 1:4]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('sequence')
    ap.add_argument('vio')
    ap.add_argument('imu_only')
    ap.add_argument('out')
    ap.add_argument('--start', type=float, default=0.0, help='seconds after the first camera image')
    ap.add_argument('--duration', type=float, default=90.0)
    ap.add_argument('--step', type=int, default=3)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)

    cam = np.loadtxt(f'{a.sequence}/mav0/cam0/data.csv', delimiter=',', comments='#', usecols=0, dtype=np.int64)
    cam_t = cam * 1e-9
    gt = np.loadtxt(f'{a.sequence}/mav0/state_groundtruth_estimate0/data.csv', delimiter=',', comments='#')
    gt_t, gt_p = gt[:, 0] * 1e-9, gt[:, 1:4]
    vio_t, vio_p = load_tum(a.vio)
    imu_t, imu_p = load_tum(a.imu_only)

    first = np.searchsorted(cam_t, cam_t[0] + a.start)
    last = np.searchsorted(cam_t, cam_t[0] + a.start + a.duration)
    frames = range(first, last, a.step)

    # Fixed view: the whole true path, with a margin.
    lo, hi = gt_p[:, :2].min(0) - 0.6, gt_p[:, :2].max(0) + 0.6
    fig = plt.figure(figsize=(7.52, 4.8), dpi=100)
    ax = fig.add_axes([0.09, 0.11, 0.6, 0.8])
    ax.set(xlim=(lo[0], hi[0]), ylim=(lo[1], hi[1]), aspect='equal', xlabel='x (m)', ylabel='y (m)')
    ax.set_title('Top view: position estimated from camera + IMU', fontsize=10)
    ax.grid(alpha=0.25)
    (gt_line,) = ax.plot([], [], color='black', linewidth=1.6, label='ground truth')
    (vio_line,) = ax.plot([], [], color='tab:red', linewidth=1.4, label='VIO (ours)')
    (imu_line,) = ax.plot([], [], color='0.55', linewidth=1.2, linestyle='--', label='IMU only')
    (vio_dot,) = ax.plot([], [], 'o', color='tab:red', markersize=6)
    ax.legend(loc='upper left', fontsize=8, framealpha=0.9)
    info = fig.text(0.72, 0.5, '', fontsize=10, va='center', family='monospace')

    for k, i in enumerate(frames):
        t = cam_t[i]
        g = gt_t <= t
        v = vio_t <= t
        m = imu_t <= t
        gt_line.set_data(gt_p[g, 0], gt_p[g, 1])
        vio_line.set_data(vio_p[v, 0], vio_p[v, 1])
        imu_line.set_data(imu_p[m, 0], imu_p[m, 1])
        lines = [f't = {t - cam_t[0]:5.1f} s', '']
        if g.any() and v.any():
            here = gt_p[np.flatnonzero(g)[-1]]
            vio_here = vio_p[np.flatnonzero(v)[-1]]
            vio_dot.set_data([vio_here[0]], [vio_here[1]])
            lines += ['error', f'VIO      {np.linalg.norm(vio_here - here):6.2f} m']
            if m.any():
                imu_err = np.linalg.norm(imu_p[np.flatnonzero(m)[-1]] - here)
                lines += [f'IMU only {imu_err:6.0f} m' if imu_err >= 10 else f'IMU only {imu_err:6.2f} m']
        info.set_text('\n'.join(lines))
        fig.savefig(f'{a.out}/frame_{k:05d}.png')
    print(f'wrote {len(frames)} frames to {a.out} (camera frames {first}..{last}, step {a.step})')


if __name__ == '__main__':
    main()
