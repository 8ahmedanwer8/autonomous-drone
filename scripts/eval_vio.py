#!/usr/bin/env python3
"""Score an estimated trajectory against EuRoC ground truth with evo.

    python3 /scripts/eval_vio.py <sequence dir> <estimate.tum> [--align] [--plot out.png]

Reports absolute trajectory error (ATE): the RMSE of position error at matching timestamps.
--align first finds the best rigid transform between the two (standard for VIO, whose start
pose and heading are arbitrary); without it, the estimate must start in the ground-truth frame.
"""
import argparse

from evo.core import metrics, sync
from evo.tools import file_interface


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('sequence')
    parser.add_argument('estimate')
    parser.add_argument('--align', action='store_true')
    parser.add_argument('--plot')
    args = parser.parse_args()

    ref = file_interface.read_euroc_csv_trajectory(
        f'{args.sequence}/mav0/state_groundtruth_estimate0/data.csv')
    est = file_interface.read_tum_trajectory_file(args.estimate)
    ref, est = sync.associate_trajectories(ref, est, max_diff=0.01)
    if args.align:
        est.align(ref, correct_scale=False)

    ape = metrics.APE(metrics.PoseRelation.translation_part)
    ape.process_data((ref, est))
    s = ape.get_all_statistics()
    duration = ref.timestamps[-1] - ref.timestamps[0]
    print(f'{len(ref.timestamps)} poses over {duration:.1f} s, path {ref.path_length:.1f} m')
    print(f'ATE  rmse {s["rmse"]:.3f} m   mean {s["mean"]:.3f} m   max {s["max"]:.3f} m   '
          f'final {ape.error[-1]:.3f} m')

    if args.plot:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, (top, err) = plt.subplots(1, 2, figsize=(12, 5))
        top.plot(ref.positions_xyz[:, 0], ref.positions_xyz[:, 1], 'k', label='ground truth')
        top.plot(est.positions_xyz[:, 0], est.positions_xyz[:, 1], 'tab:red', label='estimate')
        top.set(aspect='equal', xlabel='x (m)', ylabel='y (m)', title='Top view')
        top.legend()
        err.plot(ref.timestamps - ref.timestamps[0], ape.error)
        err.set(xlabel='time (s)', ylabel='position error (m)', title=f'ATE rmse {s["rmse"]:.3f} m')
        fig.tight_layout()
        fig.savefig(args.plot, dpi=100)
        print('plot saved to', args.plot)


if __name__ == '__main__':
    main()
