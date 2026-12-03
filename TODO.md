# Roadmap

- [x] 0. Setup: PX4, Gazebo and ROS 2 in Docker
- [x] 1. Offboard flight: fly waypoints from our own node
  - [x] Extras: keyboard control, obstacle course
  - [ ] Review `waypoint_node.cpp`, learn NED frames and control loops
- [x] 2. Mapping: depth camera on the drone, build a 3D map (OctoMap)
  - [x] Try it with RViz while flying
  - [ ] Review `mapping_node.cpp`, learn the pinhole model, transforms and OctoMap
- [ ] 3. Planning: find a path around obstacles (A*, later RRT*), smooth it (minimum snap)
  - [x] A* on the inflated map, replanning, path following (course flown, min clearance 0.69 m)
  - [x] Try clicking goals in RViz
  - [x] Clearance-aware A*, safer shortcuts, slowing for corners (see docs/RESULTS.md)
  - [ ] Minimum-snap trajectories (optional now: corner cutting is mostly fixed)
  - [ ] Speed up the distance field (planning went from 19 ms to ~65 ms)
  - [ ] Review `grid_planner.cpp` and `planner_node.cpp`, learn A*, inflation, path following
- [ ] 4. Evaluation: random worlds, success rate, MCAP logs
  - [x] Random worlds, headless runner, graded against ground truth (scripts/eval.py)
  - [x] Baseline 2/10 -> 20/20 on held-out worlds (docs/RESULTS.md)
  - [ ] Add depth noise and dropouts, and re-measure
  - [ ] Harder worlds: dead ends, narrow gaps (current failures)
  - [x] Demo video and GIF (docs/demo.mp4, docs/demo.gif)
- [ ] 5. VIO: estimate position from cameras + IMU, test on the EuRoC dataset
  - [x] evo in the image, datasets mounted at /datasets, EuRoC reader, scoring script (scripts/eval_vio.py)
  - [x] IMU dead reckoning, verified on a synthetic flight (2 mm after 60 s clean; 137 m with realistic noise)
  - [x] EuRoC Vicon Room 1 (V1_01-03) unpacked on TOSHIBA EXT/datasets/euroc
  - [x] Dead-reckoning baseline on V1_01: 0.15 m after 2 s, 1.6 m after 10 s, 37 m after 20 s, 2.4 km after 144 s
  - [x] Stereo feature tracking (KLT + RANSAC + epipolar check): 150 features/frame, 83% stereo-matched, ~3 s tracks, 14 ms/frame
  - [x] MSCKF filter: IMU propagation, stereo feature updates, null-space projection, chi-square gating
  - [x] Results on V1_01/02/03: ATE 0.16 / 0.075 / 0.089 m (IMU only: 1129 / 66 / 598 m); 38-47 ms per frame
  - [ ] Observability-constrained updates (heading), tuning, Machine Hall flights
  - [x] VIO write-up (docs/VIO_RESULTS.md), demo video and GIF, results figure (no published comparison: numbers not verifiable)
- [ ] 6. Stretch: exploration, behavior tree, YOLO, ORB-SLAM3 comparison

Later: GoogleTest and CI.
