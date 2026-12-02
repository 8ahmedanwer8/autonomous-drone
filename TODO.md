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
  - [ ] Download EuRoC Vicon Room 1 to TOSHIBA EXT/datasets/euroc (browser only)
  - [ ] Dead-reckoning baseline on real EuRoC data
  - [ ] Stereo feature tracking (OpenCV KLT) with camera calibration
  - [ ] MSCKF filter: IMU propagation + feature updates, error-state covariance
  - [ ] Results on V1_01..03 (and Machine Hall), compare with published methods
- [ ] 6. Stretch: exploration, behavior tree, YOLO, ORB-SLAM3 comparison

Later: GoogleTest and CI.
