#!/usr/bin/env python3
"""Generate ws/worlds/course.sdf: PX4's empty world plus a simple obstacle course.

Run inside the container:  python3 /scripts/make_world.py
Edit the layout below, rerun this, then restart the simulator.

Random worlds for evaluation:  python3 /scripts/make_world.py --random 7   (-> rand_7)

Gazebo frame: x = east (the way the drone faces at start), y = north, z = up.
Note this differs from PX4's NED frame (north, east, down).
"""
import argparse
import collections
import json
import math
import pathlib
import random

BASE = pathlib.Path('/opt/PX4-Autopilot/Tools/simulation/gz/worlds/default.sdf')
OUT = pathlib.Path('/ws/worlds/course.sdf')

RED, ORANGE, BLUE = (0.8, 0.15, 0.1), (0.95, 0.55, 0.05), (0.15, 0.35, 0.75)
GREEN, GREY, YELLOW = (0.2, 0.55, 0.25), (0.45, 0.45, 0.5), (0.95, 0.8, 0.1)

boxes = []     # (x, y, base height, size x, size y, size z, colour)
pillars = []   # (x, y, radius, height, colour)


def gate(x, y, width=3.0, height=3.5, colour=RED):
    for side in (-1, 1):
        boxes.append((x, y + side * (width / 2 + 0.15), 0, 0.3, 0.3, height, colour))
    boxes.append((x, y, height, 0.3, width + 0.6, 0.3, colour))


gate(9, 0)
for i, x in enumerate((13, 16, 19, 22)):          # slalom
    pillars.append((x, 1.5 if i % 2 == 0 else -1.5, 0.4, 5.0, ORANGE))
boxes.append((27, -3, 0, 0.4, 8, 4, BLUE))        # wall, pass on the left
boxes.append((32, 3, 0, 0.4, 8, 4, GREEN))        # wall, pass on the right
gate(38, 0, colour=YELLOW)

# Buildings along both sides, to give a sense of speed.
for i, x in enumerate(range(-10, 46, 8)):
    boxes.append((x, 12, 0, 4, 4, 3 + (i * 2) % 7, GREY))
    boxes.append((x + 4, -12, 0, 4, 4, 4 + (i * 3) % 6, GREY))

# Flat stripes on the ground, so motion over the floor is visible.
for x in range(3, 45, 3):
    boxes.append((x, 0, 0, 0.2, 1.5, 0.01, YELLOW))


def model(name, x, y, z, geometry, colour):
    rgba = ' '.join(str(c) for c in colour) + ' 1'
    return f"""    <model name="{name}">
      <static>true</static>
      <pose>{x} {y} {z} 0 0 0</pose>
      <link name="link">
        <collision name="collision"><geometry>{geometry}</geometry></collision>
        <visual name="visual">
          <geometry>{geometry}</geometry>
          <material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material>
        </visual>
      </link>
    </model>
"""


def build(name, boxes, pillars):
    """Write /ws/worlds/<name>.sdf for Gazebo and <name>.json (the true layout, for grading)."""
    models = ''
    for i, (x, y, base, sx, sy, sz, colour) in enumerate(boxes):
        models += model(f'box_{i}', x, y, base + sz / 2,
                        f'<box><size>{sx} {sy} {sz}</size></box>', colour)
    for i, (x, y, r, h, colour) in enumerate(pillars):
        models += model(f'pillar_{i}', x, y, h / 2,
                        f'<cylinder><radius>{r}</radius><length>{h}</length></cylinder>', colour)

    world = BASE.read_text(encoding='utf-8-sig')
    world = world.replace('<world name="default">', f'<world name="{name}">')
    world = world.replace('  </world>', models + '  </world>')
    OUT.parent.mkdir(exist_ok=True)
    out = OUT.parent / f'{name}.sdf'
    out.write_text(world)
    layout = {'boxes': [b[:6] for b in boxes], 'pillars': [p[:4] for p in pillars]}
    (OUT.parent / f'{name}.json').write_text(json.dumps(layout))
    print(f'wrote {out}: {len(boxes)} boxes, {len(pillars)} pillars')


# --- Random worlds for evaluation ---------------------------------------------------------
# The drone starts at the origin and flies to GOAL. Obstacles go in between.
START, GOAL = (0.0, 0.0), (40.0, 0.0)
PALETTE = [RED, ORANGE, BLUE, GREEN, YELLOW, GREY]


def random_layout(rng):
    boxes, pillars = [], []
    for _ in range(rng.randint(10, 16)):
        x, y = rng.uniform(5, 35), rng.uniform(-6, 6)
        colour = rng.choice(PALETTE)
        kind = rng.random()
        if kind < 0.45:
            pillars.append((x, y, rng.uniform(0.25, 0.6), 5.0, colour))
        elif kind < 0.8:
            boxes.append((x, y, 0, rng.uniform(0.6, 3), rng.uniform(0.6, 3), rng.uniform(3, 5), colour))
        else:  # a wall across the way, so the drone has to detour
            boxes.append((x, y, 0, 0.4, rng.uniform(4, 8), 4.5, colour))
    return boxes, pillars


def passable(boxes, pillars, clearance=0.8, res=0.2):
    """Is there a route at flight height, keeping `clearance` from everything?

    A 2D flood fill over the area the planner searches (start/goal box + 8 m).
    """
    xs = [-8 + i * res for i in range(int(56 / res) + 1)]
    ys = [-8 + j * res for j in range(int(16 / res) + 1)]

    def blocked(x, y):
        for bx, by, _, sx, sy, _, _ in boxes:
            dx = max(abs(x - bx) - sx / 2, 0)
            dy = max(abs(y - by) - sy / 2, 0)
            if dx * dx + dy * dy < clearance ** 2:
                return True
        for px, py, r, _, _ in pillars:
            if math.hypot(x - px, y - py) < r + clearance:
                return True
        return False

    def cell(point):
        return round((point[0] + 8) / res), round((point[1] + 8) / res)

    free = [[not blocked(x, y) for y in ys] for x in xs]
    start, goal = cell(START), cell(GOAL)
    if not free[start[0]][start[1]] or not free[goal[0]][goal[1]]:
        return False
    seen, queue = {start}, collections.deque([start])
    while queue:
        i, j = queue.popleft()
        if (i, j) == goal:
            return True
        for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            n = (i + di, j + dj)
            if 0 <= n[0] < len(xs) and 0 <= n[1] < len(ys) and n not in seen and free[n[0]][n[1]]:
                seen.add(n)
                queue.append(n)
    return False


def keep_clear(boxes, pillars, radius=3.0):
    """Drop anything within `radius` of the start or goal."""
    def near(x, y, size):
        return any(math.hypot(x - px, y - py) < radius + size for px, py in (START, GOAL))
    return ([b for b in boxes if not near(b[0], b[1], max(b[3], b[4]) / 2)],
            [p for p in pillars if not near(p[0], p[1], p[2])])


def random_world(seed):
    rng = random.Random(seed)
    for _ in range(100):
        boxes, pillars = keep_clear(*random_layout(rng))
        if passable(boxes, pillars):
            return boxes, pillars
    raise RuntimeError(f'seed {seed}: no passable layout found')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--random', type=int, metavar='SEED',
                        help='write a random world called rand_<SEED> instead of the course')
    args = parser.parse_args()
    if args.random is None:
        build('course', boxes, pillars)
    else:
        build(f'rand_{args.random}', *random_world(args.random))


if __name__ == '__main__':
    main()
