#!/usr/bin/env python3
"""Results figure for the VIO write-up: estimated vs true path, and error over time.

    python3 /scripts/plot_vio_results.py <out.png> <sequence>:<estimate.tum> [...]

Each estimate is SE(3)-aligned to ground truth (the standard for VIO), then scored by
absolute trajectory error (ATE).
"""
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from evo.core import metrics, sync
from evo.tools import file_interface


def main():
    out, runs = sys.argv[1], [arg.split(':') for arg in sys.argv[2:]]
    fig, axes = plt.subplots(2, len(runs), figsize=(5 * len(runs), 8.2),
                             gridspec_kw={'height_ratios': [3, 1.3]}, squeeze=False)
    for col, (sequence, estimate) in enumerate(runs):
        name = sequence.rstrip('/').split('/')[-1]
        ref = file_interface.read_euroc_csv_trajectory(f'{sequence}/mav0/state_groundtruth_estimate0/data.csv')
        est = file_interface.read_tum_trajectory_file(estimate)
        ref, est = sync.associate_trajectories(ref, est, max_diff=0.01)
        est.align(ref, correct_scale=False)
        ape = metrics.APE(metrics.PoseRelation.translation_part)
        ape.process_data((ref, est))
        rmse = ape.get_statistic(metrics.StatisticsType.rmse)
        print(f'{name}: ATE rmse {rmse:.3f} m over {ref.path_length:.1f} m')

        top = axes[0, col]
        top.plot(ref.positions_xyz[:, 0], ref.positions_xyz[:, 1], color='black', linewidth=1.3, label='ground truth')
        top.plot(est.positions_xyz[:, 0], est.positions_xyz[:, 1], color='tab:red', linewidth=1.1, label='VIO (ours)')
        top.set(aspect='equal', xlabel='x (m)', ylabel='y (m)',
                title=f'{name}\nATE {rmse:.3f} m over a {ref.path_length:.0f} m flight')
        top.grid(alpha=0.25)
        if col == 0:
            top.legend(loc='upper left', fontsize=9)
        err = axes[1, col]
        err.plot(ref.timestamps - ref.timestamps[0], ape.error, color='tab:red', linewidth=1)
        err.set(xlabel='time (s)', ylabel='position error (m)', ylim=(0, max(0.35, ape.error.max() * 1.1)))
        err.grid(alpha=0.25)
    fig.suptitle('Stereo MSCKF on EuRoC Vicon Room flights (top: path seen from above; bottom: error)', fontsize=12)
    fig.tight_layout()
    fig.savefig(out, dpi=100)
    print('saved', out)


if __name__ == '__main__':
    main()
