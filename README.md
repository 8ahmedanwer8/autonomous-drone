# Autonomous Drone Navigation

![C++20](https://img.shields.io/badge/C%2B%2B-20-00599C?logo=cplusplus&logoColor=white)
![Python](https://img.shields.io/badge/Python-3776AB?logo=python&logoColor=white)
![ROS 2](https://img.shields.io/badge/ROS_2-Jazzy-22314E?logo=ros&logoColor=white)
![PX4](https://img.shields.io/badge/PX4-v1.18-00AEEF)
![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic-F58113)
![OctoMap](https://img.shields.io/badge/OctoMap-3D_Mapping-2E7D32)
![Eigen](https://img.shields.io/badge/Eigen-Linear_Algebra-5C6BC0)
![OpenCV](https://img.shields.io/badge/OpenCV-Vision-5C3EE8?logo=opencv&logoColor=white)
![Docker](https://img.shields.io/badge/Docker-2496ED?logo=docker&logoColor=white)
![MCAP](https://img.shields.io/badge/MCAP-Flight_Logs-6E40C9)

A drone that works out where it is from its cameras and IMU, maps an unknown space, and plans its
own collision-free route to a goal. Stereo visual-inertial odometry (VIO) is evaluated on real
flight data; mapping and planning fly a simulated quadrotor in ROS 2, PX4 and Gazebo. The VIO,
mapping, planning and path-following code is custom C++ (using OctoMap for the occupancy map).

![VIO demo: tracked features and the estimated path](docs/vio_demo.gif)

*Visual-inertial odometry on a real flight. Left: camera with tracked features (red = new,
green = followed for 20+ frames). Right: position from camera + IMU (red) against the true path
(black); the IMU alone (grey, dashed) drifts off the map within seconds. 3x speed;
[30 s video](docs/vio_demo.mp4). Camera footage and ground truth:
[EuRoC MAV dataset](https://projects.asl.ethz.ch/datasets/euroc-mav/), ETH Zurich ASL (Burri et al.,
IJRR 2016); the feature tracks, estimate and plots are this project's output.*

![Demo: the drone flies the obstacle course on its own](docs/demo.gif)

*Autonomous navigation in simulation. Left: Gazebo, camera following the drone. Right: RViz,
showing the 3D map the drone builds as it flies and its current planned path (pink). 2x speed;
[full-length video](docs/demo.mp4).*

**C++20 · Python · ROS 2 Jazzy · PX4 v1.18 · Gazebo Harmonic · OctoMap · Eigen · OpenCV · Docker · MCAP · evo**

## Highlights

- **Visual-inertial odometry:** a stereo MSCKF (feature tracking, IMU propagation, multi-frame
  feature constraints) on the real-world EuRoC dataset: **0.075–0.16 m error** over 59–79 m
  flights, where the IMU alone drifts by 66–1129 m. Real time, ~40 ms per frame.
- **Mapping:** depth images are back-projected into 3D points, placed in the world using the
  drone's pose, and fused into an OctoMap occupancy map in flight.
- **Planning:** A\* on a 3D voxel grid with obstacle inflation and a clearance cost, line-of-sight
  path shortening, and replanning twice a second when new map data blocks the path.
- **Control:** a lookahead path follower that slows for sharp turns, sending position and velocity
  setpoints to PX4 in offboard mode.
- **Evaluation:** headless runs in randomly generated worlds, graded against Gazebo's ground-truth
  position. The baseline planner collided in 8 of 10 worlds; after fixes it **succeeded in
  20/20 held-out worlds**.

## How it works

```mermaid
flowchart LR
    subgraph Gazebo
        S[IMU, GPS, barometer,<br>magnetometer]
        D[Depth camera]
    end
    subgraph PX4
        E[EKF2 estimator]
        C[Position, attitude and<br>rate controllers]
    end
    S --> E --> C --> M[Motors]
    D -->|ros_gz_bridge| MAP[mapping_node<br>depth → 3D points → OctoMap]
    E -->|pose| MAP
    MAP -->|occupied voxels| P[planner_node<br>A* → shortcut → follower]
    E -->|pose| P
    P -->|setpoints| C
```

| Part | Code | Key ideas |
|---|---|---|
| VIO | [`stereo_tracker.cpp`](ws/src/vio/src/stereo_tracker.cpp), [`msckf.cpp`](ws/src/vio/src/msckf.cpp) | KLT tracking with RANSAC and epipolar checks, error-state EKF with stochastic cloning, null-space projection, chi-square gating |
| Mapping | [`mapping_node.cpp`](ws/src/mapping/src/mapping_node.cpp) | Pinhole camera model, NED/ENU and FRD/FLU frame conversions, probabilistic occupancy (OctoMap) |
| Planning | [`grid_planner.cpp`](ws/src/planning/src/grid_planner.cpp) | Obstacle inflation, distance field, A\* with an admissible heuristic, line-of-sight shortening |
| Following | [`planner_node.cpp`](ws/src/planning/src/planner_node.cpp) | Lookahead ("carrot") following, corner slowdown, replanning, PX4 offboard mode |
| Evaluation | [`eval.py`](scripts/eval.py), [`make_world.py`](scripts/make_world.py) | Seeded random worlds with a reachability check, ground-truth grading, MCAP and PX4 flight logs |

In the simulator, localisation currently comes from PX4's EKF2 (GPS, IMU, barometer,
magnetometer); the VIO runs on recorded EuRoC flights.

## Results

### Visual-inertial odometry

| Flight | Path length | VIO error (ATE RMSE) | IMU alone |
|---|---|---|---|
| V1_01_easy | 58.6 m | **0.161 m** | 1129 m |
| V1_02_medium | 75.9 m | **0.075 m** | 66 m |
| V1_03_difficult | 78.9 m | **0.089 m** | 598 m |

How the VIO works, the results in detail, and how a 5-pixel threshold initially stopped the filter
from ever correcting itself: [docs/VIO_RESULTS.md](docs/VIO_RESULTS.md).

### Autonomous navigation

| | Baseline | Improved (held-out worlds) |
|---|---|---|
| **Success rate** | 2/10 (20%) | **20/20 (100%)** |
| Mean closest approach to an obstacle | 0.30 m | 0.90 m |
| Mean time to goal (40 m away) | 31.7 s | 32.5 s |
| Planning time per replan | 19 ms mean | 65 ms mean, 162 ms worst |
| Map accuracy | 99.5% of mapped obstacle voxels within 0.3 m of a real obstacle | |

Success means reaching the goal without the drone's centre coming within 0.35 m of an obstacle
(about the reach of its propellers). Across all 30 worlds the improved planner succeeded in 28.
Sensors are ideal in these runs (no depth noise), so real-world performance would be lower.

**What went wrong, and the fix.** The baseline reached the goal every time but clipped obstacles:
A\* returns the *shortest* path, which runs right along the safety margin at every corner; the
path follower then cut those corners; and PX4's position estimate was about 0.2 m off. Adding a
cost for flying near obstacles, only accepting path shortcuts that keep their distance, and slowing
before sharp turns fixed it. Full write-up: [docs/RESULTS.md](docs/RESULTS.md).

![Same world, before and after the fixes](docs/before_after.png)

<details>
<summary>All 20 held-out worlds</summary>

![All 20 held-out worlds](docs/eval_grid.png)

</details>

## Running it

Setup, commands and dataset instructions: [docs/RUNNING.md](docs/RUNNING.md).

## Repository layout

```
docker/Dockerfile        ROS 2 Jazzy + Gazebo Harmonic + PX4 SITL image
ws/src/offboard_control  first offboard flight: waypoints through PX4
ws/src/mapping           depth camera → OctoMap
ws/src/planning          A* planner and path follower
ws/src/vio               stereo feature tracker and MSCKF visual-inertial odometry
scripts/                 simulator launcher, keyboard control, world generator,
                         evaluation, plotting, demo recording
docs/                    results write-ups, run instructions, images, demo videos
```

## Next steps

- **Fly without GPS in the simulator:** give the simulated drone a stereo camera pair and a
  textured world, run the VIO live, feed its estimate into PX4 in place of GPS, and re-run the
  navigation evaluation.
- **Realistic sensors and harder worlds:** depth noise and dropouts, plus dead ends and narrow gaps
  (the cause of the remaining planner failures).
- **VIO accuracy:** observability constraints for heading, and the remaining EuRoC flights.
- **Planning:** an incremental distance field to bring planning time back down, and minimum-snap
  trajectories.
- **Unit tests and CI.**
