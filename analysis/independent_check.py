#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""Audit paired local trajectories using only the archived raw files.

    python3 analysis/independent_check.py results/test

This file deliberately imports neither the experiment code nor its metric
helpers. The analysis population uses the original planner's reported voxel
certificate and rechecks the endpoint errors. A second, independent test
covers both versions of every modified span against the original solid boxes.
It does not infer a bound for unmodified spans or for a closed-loop flight.
"""
import argparse
import csv
from collections import Counter
import gzip
import json
from pathlib import Path

import numpy as np


THRESHOLD = 0.33  # metres to an uninflated solid
EPS = 1e-9       # numerical margin in metres, not interval arithmetic
MAX_DEPTH = 8
SCALARS = ("status", "h", "weight", "alpha", "shift", "trials", "band", "jerk",
           "peak_jerk", "v_bound", "a_bound", "v_axis", "a_axis")


def require(condition, message):
    if not condition:
        raise ValueError(message)


def load(folder):
    cases = json.loads((folder / "scenes.json").read_text(encoding="utf-8"))
    scenarios = {s["id"]: s for s in cases}
    require(cases and len(cases) == len(scenarios), "Empty or duplicate scene IDs")
    rows = {}
    with gzip.open(folder / "measurements.csv.gz", "rt", encoding="utf-8", newline="") as f:
        for row in csv.DictReader(f):
            key = row["id"], row["mode"], int(row["rep"])
            require(None not in row and None not in row.values(), f"Malformed row {key}")
            require(key[0] in scenarios and key[2] >= 0 and key not in rows, f"Bad key {key}")
            rows[key] = row
    require(rows, "No measurements")
    repeats = 1 + max(key[2] for key in rows)
    for (name, mode, rep), row in rows.items():
        if mode not in ("base", "guard"):
            require(rep == 0, f"{name}: unexpected ablation repeat")
            continue
        first = rows[name, mode, 0]
        # Only repetition zero contains the full controls. For all other
        # repetitions the archived non-time scalar summaries must agree.
        for field in SCALARS:
            require(row[field] == first[field], f"{name} {mode} #{rep}: changed {field}")
        if mode == "guard":
            require(row["plan_us"] == rows[name, "base", rep]["plan_us"],
                    f"{name} #{rep}: not a shared base call")
    for name in scenarios:
        for rep in range(repeats):
            key = name, "base", rep
            require(key in rows, f"Missing record {key}")
            status = rows[key]["status"]
            require(status in ("planned", "planner_failed"), f"Bad planning flag {key}")
            require(((name, "guard", rep) in rows) == (status == "planned"),
                    f"{name} #{rep}: incorrect pairing")
    return scenarios, rows, repeats


def changed_span_bound(q, new, boxes):
    """Lower-bound the L-infinity distance on every changed before/after span.

    A cubic uniform spline span is a convex combination of four Bezier
    controls. Its enclosing box is separated from a solid by at least the
    largest positive coordinate gap. Take the minimum over solids. Subdivide
    only inconclusive boxes, and fail closed if the depth limit is reached.
    """
    changed = np.any(q != new, axis=1)
    mask = np.logical_or.reduce([changed[i:i+len(q)-3] for i in range(4)])
    count = int(mask.sum())
    if not count:
        return 0, np.inf
    boxes = np.asarray(boxes, dtype=float).reshape(-1, 6)
    require(len(boxes) and np.isfinite(boxes).all() and np.all(boxes[:, :3] < boxes[:, 3:]),
            "Expected finite, nonempty cuboids")
    starts = np.flatnonzero(mask)[:, None] + np.arange(4)
    spans = np.concatenate((q[starts], new[starts]), axis=0)
    matrix = np.array([[1, 4, 1, 0], [0, 4, 2, 0],
                       [0, 2, 4, 0], [0, 1, 4, 1]], dtype=float) / 6.0
    curves = matrix @ spans
    lower = np.inf
    for depth in range(MAX_DEPTH + 1):
        lo = curves.min(axis=1)[:, None, :]
        hi = curves.max(axis=1)[:, None, :]
        gaps = np.maximum(lo - boxes[:, 3:], boxes[:, :3] - hi)
        bounds = gaps.max(axis=2).min(axis=1)
        certified = bounds > THRESHOLD + EPS
        if certified.any():
            lower = min(lower, bounds[certified].min())
        curves = curves[~certified]
        if not len(curves):
            return count, float(lower)
        if depth == MAX_DEPTH:
            break
        a, b, c = ((curves[:, :3] + curves[:, 1:]) * 0.5).transpose(1, 0, 2)
        d, e = (a+b)*0.5, (b+c)*0.5
        f = (d+e)*0.5
        curves = np.concatenate((np.stack((curves[:, 0], a, d, f), axis=1),
                                 np.stack((f, e, c, curves[:, 3]), axis=1)))
    raise ValueError(f"{len(curves)} subspans lack a strict {THRESHOLD} m certificate. "
                     "This alone does not imply collision.")


def audit(folder):
    scenes, rows, repeats = load(folder)
    failures = uncertified = unchanged = spans = 0
    min_bound, worst_error = np.inf, 0.0
    values = []
    steps = Counter()
    for name, scene in scenes.items():
        base = rows[name, "base", 0]
        if base["status"] == "planner_failed":
            failures += 1
            continue
        guard = rows[name, "guard", 0]
        q, new = [np.array(r["controls"].split(), dtype=float).reshape(-1, 3)
                  for r in (base, guard)]
        h = float(base["h"])
        require(h > 0 and np.isfinite(h) and h == float(guard["h"]) and q.shape == new.shape
                and len(q) >= 6, f"{name}: knot spacing or dimensions changed")
        require(np.array_equal(q[:3], new[:3]) and np.array_equal(q[-3:], new[-3:]),
                f"{name}: boundary controls changed")
        accepted = guard["status"] == "accepted"
        require(accepted == bool(np.any(q != new)), f"{name}: status contradicts controls")
        shift = np.linalg.norm(new-q, axis=1).max()
        require(shift <= 0.30 + EPS and abs(shift-float(guard["shift"])) <= EPS,
                f"{name}: control displacement")
        js = []
        for r, c in ((base, q), (guard, new)):
            require(np.isfinite(c).all(), f"{name}: nonfinite controls")
            d3 = c[3:] - 3*c[2:-1] + 3*c[1:-2] - c[:-3]
            j = float((d3*d3).sum()) / h**5
            err = abs(j-float(r["jerk"]))
            require(err <= 1e-8 * (1+j), f"{name}: inconsistent integrated squared jerk")
            worst_error = max(worst_error, err)
            js.append(j)
        require(js[1] <= js[0] + 1e-8 and (not accepted or js[1] < js[0]),
                f"{name}: inconsistent jerk reduction")
        require(float(guard["band"]) >= float(base["band"]), f"{name}: reduced voxel band")
        start = (q[0]+4*q[1]+q[2])/6
        goal = (q[-3]+4*q[-2]+q[-1])/6
        valid = (float(base["band"]) >= 0 and np.linalg.norm(start-scene["start"]) < 0.20
                 and np.linalg.norm(goal-scene["goal"]) < 0.20)
        if not valid:
            require(not accepted, f"{name}: altered excluded trajectory")
            uncertified += 1
            continue
        require(js[0] > 0, f"{name}: zero denominator")
        values.append(js)
        steps[float(guard["alpha"])] += 1
        unchanged += int(not accepted)
        try:
            changed, bound = changed_span_bound(q, new, scene["boxes"])
        except ValueError as exc:
            raise ValueError(f"{name}: {exc}") from exc
        spans += changed
        min_bound = min(min_bound, bound)
    require(values, "No eligible pairs")
    old, new = np.asarray(values).T
    reduction = 100*(1-new/old)
    rng = np.random.RandomState(20261220)
    means = rng.choice(reduction, (10000, len(reduction))).mean(axis=1)
    low, high = np.percentile(means, [2.5, 97.5])
    print(f"原始记录 {len(rows)} 行，任务 {len(scenes)} 个，每个任务 {repeats} 次，重复标量一致")
    print(f"无输出 {failures}，未通过整段或端点检查 {uncertified}，有效 {len(old)}，"
          f"改善 {len(old)-unchanged}，原样保留 {unchanged}")
    print(f"首尾各三控制点、节点间隔与时长保持，J 最大复算绝对误差 {worst_error:.3g}")
    print(f"逐对平均降幅 {reduction.mean():.5f}%，95% 自助区间 [{low:.5f}%, {high:.5f}%]，"
          f"中位数 {np.median(reduction):.5f}%")
    print(f"J 均值 {old.mean():.6f} → {new.mean():.6f} m²/s⁵，均值之比计算的降幅 "
          f"{100*(1-new.sum()/old.sum()):.5f}%")
    print("各步长计数", dict(sorted(steps.items(), reverse=True)))
    if spans:
        print(f"检查 {spans} 个变化段的前后曲线，对未膨胀实心盒的连续 L∞ 距离保守下界 "
              f"{min_bound:.9f} m，超过 {THRESHOLD:.2f} m")
    print("该距离证书仅覆盖静态图发生变化的样条段，不覆盖未变化段或闭环飞行。")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    audit(parser.parse_args().folder)
