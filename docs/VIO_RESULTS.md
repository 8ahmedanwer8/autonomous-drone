# Visual-inertial odometry results

A stereo **Multi-State Constraint Kalman Filter** (MSCKF), written from the ground up in C++,
estimates the drone's position from its two cameras and IMU alone, with no GPS. It is evaluated on
the real-world [EuRoC MAV dataset](https://projects.asl.ethz.ch/datasets/euroc-mav/): flights in
a motion-capture room with millimetre-accurate ground truth.

![VIO demo](vio_demo.gif)

*Left: the drone's left camera with tracked features (red = new, green = followed for 20+
frames). Right: the position estimated from camera + IMU (red) against the true path (black);
the IMU alone (grey, dashed) drifts off the map within seconds. 3x speed. Camera footage and
ground truth from the EuRoC MAV dataset (ETH Zurich ASL; M. Burri et al., "The EuRoC micro aerial
vehicle datasets", IJRR 2016); the overlays and estimate are this project's output.*

## Results

| Flight | Path length | **VIO error (ATE RMSE)** | VIO drift at the end | IMU only (ATE RMSE) |
|---|---|---|---|---|
| V1_01_easy | 58.6 m | **0.161 m** | 0.49 m (0.8%) | 1129 m |
| V1_02_medium | 75.9 m | **0.075 m** | 0.12 m (0.16%) | 66 m |
| V1_03_difficult | 78.9 m | **0.089 m** | 0.17 m (0.22%) | 598 m |

- **ATE** (absolute trajectory error): RMSE of position error after a rigid (SE(3)) alignment of
  the estimate to ground truth, the standard VIO metric, computed with
  [evo](https://github.com/MichaelGrupp/evo). "Drift at the end" is the unaligned final error.
- **IMU only**: the same IMU integration with no camera corrections, started from the same state.
- **Speed**: 38–47 ms per stereo frame (feature tracking + filter), under the 50 ms between
  frames, so it runs in real time. Image loading from disk is excluded.
- Start state: pose and velocity are taken from the first ground-truth sample (VIO cannot know
  its absolute starting point). The gyro bias is estimated from the IMU alone during the 1–2 s
  of stillness before ground truth starts; the accelerometer bias starts at zero.

![Estimated vs true paths, and error over time](vio_trajectories.png)

## How it works

```
 cameras ──▶ StereoTracker ──▶ feature tracks ─┐
                                               ├─▶ MSCKF update ──▶ pose
 IMU ──────▶ propagation (prediction) ─────────┘        ▲
                    └──────────── covariance ───────────┘
```

| Step | What happens | Code |
|---|---|---|
| Feature tracking | KLT optical flow between frames with a forward-backward check, RANSAC on the epipolar constraint, new corners in empty image regions, left-right matching checked against the stereo geometry | [`stereo_tracker.cpp`](../ws/src/vio/src/stereo_tracker.cpp) |
| Prediction | Midpoint integration of gyro and accelerometer; error-state covariance propagated with the linearised dynamics | [`msckf.cpp`](../ws/src/vio/src/msckf.cpp) `propagate` |
| Cloning | At every camera frame the current pose is copied into the state ("stochastic cloning"), keeping up to 20 | `augment` |
| Update | When a feature's track ends (or reaches 6 frames), it is triangulated from all the clones that saw it. Reprojection errors are linearised; projecting onto the null space of the feature-position Jacobian leaves a constraint on the poses alone. A chi-square test rejects outliers, and a QR step compresses the stacked measurements before the EKF update. | `feature_jacobian`, `update` |
| Bias estimation | Gyro and accelerometer biases are part of the state and are learned from the camera corrections | |

## What went wrong on the way

The first version rejected 5,101 of 5,122 features and ended up worse than the IMU alone.
Narrowing it down:

1. **Geometry check.** Replacing the filter's poses with ground truth made triangulation work
   (0.7 px error), so the camera model and Jacobians were right.
2. **Gyro bias.** EuRoC's gyro bias is ~0.08 rad/s; starting from zero skews the attitude by ~4°
   in the first second. Fixed with static initialisation from the IMU's still period.
3. **Rotation or position?** Ground-truth *position* alone fixed triangulation; rotation alone
   did not. At the start the drone moves only centimetres, so centimetres of drift (from an
   accelerometer bias of 0.55 m/s²) are enough to spoil triangulation.
4. **The real bug.** Triangulation hard-rejected anything with more than 5 px of reprojection
   error. That threw away exactly the measurements needed to correct the drift, so the filter
   never recovered. Gating features by the chi-square test against the filter's own uncertainty
   (as an MSCKF should) fixed it, together with using features after 6 frames rather than only
   when they are lost.

## Limitations and next steps

- Evaluated on the three Vicon Room 1 flights only; the Machine Hall and Vicon Room 2 flights
  are next.
- Plain EKF linearisation: no observability constraints (OC-EKF / first-estimate Jacobians), which
  are known to make filter VIO over-confident in heading. The jump in V1_01's error near 130 s
  is a likely candidate.
- Noise parameters are textbook defaults, not tuned.
- Runs offline on recorded data; it is not yet feeding PX4 in the simulator.

## Reproduce

```bash
# inside the container, with the dataset mounted at /datasets
/ws/install/vio/lib/vio/run_msckf /datasets/euroc/V1_01_easy /ws/vio_data/v101.tum
python3 /scripts/eval_vio.py /datasets/euroc/V1_01_easy /ws/vio_data/v101.tum --align
```
