# Running the project

Needs Linux with Docker and an NVIDIA GPU (with the NVIDIA container toolkit). Everything else is
inside the image.

## Set up

```bash
docker build -t ros-drone:dev docker     # once; builds PX4, takes a while
./scripts/start.sh                       # starts the dev container
docker exec -it ros-drone bash
cd /ws && colcon build --symlink-install && source install/setup.bash   # once, and after C++ changes
```

`start.sh` also mounts a datasets folder (by default `/media/$USER/TOSHIBA EXT/datasets`, or set
`DATASETS=...`) read-only at `/datasets`, for the EuRoC flights used by the VIO.

## Autonomous navigation in the simulator

In separate container shells (`docker exec -it ros-drone bash`):

```bash
/scripts/sim.sh                            # 1: PX4 + Gazebo with the obstacle course
ros2 launch planning planning.launch.py    # 2: mapping + planner + RViz
```

In RViz, pick **2D Goal Pose** and click on the grid: the drone takes off and flies there.

## Other tasks

| Task | Command (inside the container unless noted) |
|---|---|
| Fly with the keyboard | `python3 /scripts/teleop.py` |
| Evaluate the planner on random worlds | `python3 /scripts/eval.py --seeds 11-30` |
| Record a demo video (on the host) | `./scripts/record_demo.sh` |
| Run VIO on a EuRoC flight | `/ws/install/vio/lib/vio/run_msckf <sequence> out.tum` |
| Score a VIO run | `python3 /scripts/eval_vio.py <sequence> out.tum --align` |
| Empty world / no window | `WORLD=default /scripts/sim.sh` / `HEADLESS=1 /scripts/sim.sh` |

Keyboard control: `t` take off, `w a s d` move, `r f` up/down, `q e` turn, `l` land, `x` quit.
Only one program should steer at a time: land with `l` before sending the planner a goal.

## EuRoC data

Download a sequence archive (ASL format) from the
[EuRoC page](https://projects.asl.ethz.ch/datasets/euroc-mav/) and unzip each flight so that it
contains `mav0/`, e.g. `datasets/euroc/V1_01_easy/mav0/...`.

## Note

Simulation only: `sim.sh` disables PX4's ground-station-loss failsafe so the drone can arm without
a ground station connected. Never copy that setting to a real vehicle.
