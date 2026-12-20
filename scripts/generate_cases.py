#!/usr/bin/env python3
"""Generate deterministic single-call problems on a 0.1 m lattice. No planner calls."""
import argparse
import json
import random
from pathlib import Path

FAMILIES = ("open", "pillar", "gates", "vertical", "forest")
SETS = {"smoke": (1, 3), "pilot": (101, 20), "test": (1001, 100)}


def make_case(kind, i):
    rng = random.Random(100000 * (1 + FAMILIES.index(kind)) + i)
    ri = rng.randint
    side = rng.choice((-1, 1))
    start = [-3.6, ri(-3, 3) / 10., ri(12, 17) / 10.]
    goal = [3.6, ri(-3, 3) / 10., ri(12, 17) / 10.]
    velocity = [ri(0, 10) / 10., ri(-3, 3) / 10., 0.0]
    boxes = []

    def add(xmin, ymin, zmin, xmax, ymax, zmax):
        assert xmin < xmax and ymin < ymax and zmin < zmax
        boxes.append([a / 10. for a in (xmin, ymin, zmin, xmax, ymax, zmax)])

    if kind == "open":
        # Control condition with walls far outside the direct route.
        add(-25, -32, 0, 25, -29, 38)
        add(-25, 29, 0, 25, 32, 38)
    elif kind == "pillar":
        x, y, a, b = ri(-13, 2), ri(-3, 3), ri(2, 5), ri(3, 8)
        add(x-a, y-b, 0, x+a, y+b, 38)
    elif kind == "gates":
        for x, sign in ((ri(-18, -13), side), (ri(3, 9), -side)):
            c, a = sign * ri(6, 12), ri(7, 10)
            add(x-2, -38, 0, x+2, c-a, 38)
            add(x-2, c+a, 0, x+2, 38, 38)
    elif kind == "vertical":
        x = ri(-13, 1)
        if side == 1:
            add(x-3, -30, 0, x+3, 30, ri(14, 20))
        else:
            add(x-3, -30, ri(10, 15), x+3, 30, 38)
    elif kind == "forest":
        positions = [(ri(-15, -5), ri(-3, 3))]
        for _ in range(150):
            x, y = ri(-23, 20), ri(-29, 29)
            if all((x-u)**2 + (y-v)**2 >= 12**2 for u, v in positions):
                positions.append((x, y))
            if len(positions) == 12:
                break
        for x, y in positions:
            a = ri(2, 4)
            add(x-a, y-a, 0, x+a, y+a, ri(21, 38))
    else:
        raise ValueError(kind)
    return dict(id=f"{kind}_{i:04d}", family=kind, seed=i, start=start, goal=goal,
                velocity=velocity, boxes=boxes)


def generate(split, folder):
    folder.mkdir(parents=True, exist_ok=True)
    begin, count = SETS[split]
    cases = [make_case(k, i) for i in range(begin, begin+count) for k in FAMILIES]
    (folder/"scenes.json").write_text(json.dumps(cases, ensure_ascii=False, separators=(",", ":"))+"\n")
    # One self-contained whitespace-delimited row per ROS planning call.
    with (folder/"input.txt").open("w") as out:
        for row in cases:
            print(row["id"], *row["start"], *row["goal"], *row["velocity"],
                  len(row["boxes"]), *[p for box in row["boxes"] for p in box], file=out)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("split", choices=SETS)
    ap.add_argument("folder", type=Path)
    args = ap.parse_args()
    generate(args.split, args.folder)
