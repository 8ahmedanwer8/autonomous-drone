# Planning evaluation results

Each run: a random world (`scripts/make_world.py --random <seed>`), the drone starts at (0, 0)
and must reach (40, 0) at 2 m altitude. It only knows what its depth camera has seen, and replans
as it goes. Runs are headless and graded against Gazebo's true position (from PX4's
`vehicle_local_position_groundtruth` log), not the drone's own estimate.

- **Success:** reached the goal (within 0.6 m) and never came closer than 0.35 m to an obstacle
  (roughly the x500's centre-to-propeller-tip distance).
- **Sensors are ideal:** no depth-camera noise, gentle simulated GPS. Results on real sensors would
  be worse; adding noise is a planned next step.

## Summary

| Version | Worlds | Success | Mean closest approach | Mean time (successful) | Planning time per replan |
|---|---|---|---|---|---|
| Baseline | 1–10 | 2/10 (20%) | 0.30 m | 31.7 s | 19 ms mean, 99 ms worst |
| Improved | 1–10 (used while tuning) | 8/10 (80%) | 1.0 m | 35.8 s | 158 ms mean, 696 ms worst |
| **Improved** | **11–30 (held out)** | **20/20 (100%)** | **0.9 m** | **32.5 s** | **65 ms mean, 162 ms worst** |

Across all 30 worlds the improved planner succeeded in 28 (93%). The held-out worlds were not
looked at while tuning, so they are the fairest measure; 20 runs is still a small sample.

![Before and after, same world](before_after.png)

![All 20 held-out worlds](eval_grid.png)

## What was wrong with the baseline

The drone reached the goal in all 10 worlds but clipped obstacles in 8. Three effects added up:

1. **A\* found the shortest path**, which runs exactly along the 0.6 m safety margin at every corner.
2. **The path follower cut corners**, because it chased a point 1.5 m ahead.
3. **PX4's position estimate was ~0.2 m off the truth**, so both the map and the drone's idea of
   where it is were slightly wrong.

0.37 m of propeller + 0.2 m of estimate error + corner cutting is more than a 0.6 m margin.

## Fixes

| Fix | Where |
|---|---|
| Distance field over the grid; cells within 1.4 m of an obstacle cost up to 5x more, so A\* takes the middle of gaps when there is room. The 0.6 m hard limit is unchanged. | `grid_planner.cpp` |
| Line-of-sight shortening only accepts a shortcut that stays as far from obstacles as the A\* path it replaces. | `grid_planner.cpp` |
| Follower: lookahead 1.5 m → 1.0 m, slows to 35% before sharp turns, and the speed command ramps smoothly. | `planner_node.cpp` |

Side effects: replans dropped from 16–43 to 2–11 per flight (paths through open space stay valid
longer). Planning time went up (computing the distance field), but stays well inside the 0.5 s
replanning period.

## Remaining failures (worlds 1–10, after the fixes)

- **Seed 2, crash:** flew into a narrow pocket between a wall and a box before the camera had seen
  the wall, hit it and flipped. The impact threw PX4's estimate off by 2.6 m.
- **Seed 9, near miss (0.16 m):** two long walls reach to the edge of the planner's search area
  (8 m either side of the route), forcing a tight turn around their ends.

Both come from the forward-only camera discovering dead ends late, and from the bounded search area.

## Reproduce

```bash
python3 /scripts/eval.py --seeds 11-30      # inside the container; ~1.2 min per world
```

Raw results: `ws/logs/eval/20261130_025852` (baseline), `20261130_032621` (improved, 1–10),
`20261130_034211` (improved, 11–30).
