# Autonomous Drone Navigation

A simulated quadrotor that maps an unknown space with a depth camera and plans its own
collision-free route to a goal, replanning as new obstacles come into view.
Built with ROS 2, PX4 and Gazebo. The mapping, planning and path-following nodes are custom C++
(using OctoMap for the occupancy map).

![Demo: the drone flies the obstacle course on its own](docs/demo.gif)

*Left: Gazebo simulation, camera following the drone. Right: RViz, showing the 3D map the drone
builds as it flies and its current planned path (pink). 2x speed;
[full-length video](docs/demo.mp4).*

**C++20 · Python · ROS 2 Jazzy · PX4 v1.18 · Gazebo Harmonic · OctoMap · Eigen · Docker · MCAP**

## Highlights

- **Mapping:** depth images are back-projected into 3D points, placed in the world using the
  drone's pose, and fused into an OctoMap occupancy map in flight.
- **Planning:** A\* on a 3D voxel grid with obstacle inflation and a clearance cost, line-of-sight
  path shortening, and replanning twice a second when new map data blocks the path.
- **Control:** a lookahead path follower that slows for sharp turns, sending position and velocity
  setpoints to PX4 in offboard mode.
- **Evaluation:** headless runs in randomly generated worlds, graded against Gazebo's ground-truth
  position. The baseline planner collided in 8 of 10 worlds; after fixes it **succeeded in
  20/20 held-out worlds**.

## Results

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
| Mapping | [`mapping_node.cpp`](ws/src/mapping/src/mapping_node.cpp) | Pinhole camera model, NED/ENU and FRD/FLU frame conversions, probabilistic occupancy (OctoMap) |
| Planning | [`grid_planner.cpp`](ws/src/planning/src/grid_planner.cpp) | Obstacle inflation, distance field, A\* with an admissible heuristic, line-of-sight shortening |
| Following | [`planner_node.cpp`](ws/src/planning/src/planner_node.cpp) | Lookahead ("carrot") following, corner slowdown, replanning, PX4 offboard mode |
| Evaluation | [`eval.py`](scripts/eval.py), [`make_world.py`](scripts/make_world.py) | Seeded random worlds with a reachability check, ground-truth grading, MCAP and PX4 flight logs |

Localisation currently comes from PX4's EKF2 (GPS, IMU, barometer, magnetometer).

## Run it

Needs Linux with Docker and an NVIDIA GPU (with the NVIDIA container toolkit). Everything else is
inside the image.

```bash
docker build -t ros-drone:dev docker     # once; builds PX4, takes a while
./scripts/start.sh                       # starts the dev container
docker exec -it ros-drone bash
cd /ws && colcon build --symlink-install && source install/setup.bash   # once, and after C++ changes
```

Then, in separate container shells (`docker exec -it ros-drone bash`):

```bash
/scripts/sim.sh                            # 1: PX4 + Gazebo with the obstacle course
ros2 launch planning planning.launch.py    # 2: mapping + planner + RViz
```

In RViz, pick **2D Goal Pose** and click on the grid: the drone takes off and flies there.

| Task | Command (inside the container unless noted) |
|---|---|
| Fly with the keyboard | `python3 /scripts/teleop.py` |
| Evaluate on random worlds | `python3 /scripts/eval.py --seeds 11-30` |
| Record a demo video (on the host) | `./scripts/record_demo.sh` |
| Empty world / no window | `WORLD=default /scripts/sim.sh` / `HEADLESS=1 /scripts/sim.sh` |

Keyboard control: `t` take off, `w a s d` move, `r f` up/down, `q e` turn, `l` land, `x` quit.
Only one program should steer at a time: land with `l` before sending the planner a goal.

## Repository layout

```
docker/Dockerfile        ROS 2 Jazzy + Gazebo Harmonic + PX4 SITL image
ws/src/offboard_control  first offboard flight: waypoints through PX4
ws/src/mapping           depth camera → OctoMap
ws/src/planning          A* planner and path follower
scripts/                 simulator launcher, keyboard control, world generator,
                         evaluation, plotting, demo recording
docs/                    results write-up, images, demo video
```

## Limitations and next steps

- **Ideal sensors.** No depth noise or dropouts yet; adding them is next, along with harder worlds
  (dead ends and narrow gaps cause the remaining failures).
- **GPS-based localisation.** Next major step: visual-inertial odometry (camera + IMU), evaluated
  on the EuRoC dataset, for flight without GPS.
- **Forward-facing camera only**, and the planner treats unseen space as free, so walls are
  sometimes discovered late.
- Planning time rose from 19 ms to 65 ms with the clearance cost; the distance field can be made
  incremental.
- Unit tests and CI are planned.
- Simulation only. `sim.sh` disables PX4's ground-station-loss failsafe so the drone can arm without
  a ground station; that must not be copied to a real vehicle.
