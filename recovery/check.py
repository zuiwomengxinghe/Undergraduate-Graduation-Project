#!/usr/bin/env python3
"""Independently reconstruct the complete 500-case output, with no ROS dependency."""
import argparse
import csv
from collections import defaultdict
import hashlib
import math
import multiprocessing as mp
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

import numpy as np
from scipy.interpolate import BSpline

from run import ROOT, replay, require, rows, screen, split_rows

sys.path.insert(0, str(ROOT / "analysis"))
from distance_check import closest
from evaluate import check_raw, load
from generate_cases import FAMILIES, make_case

PAD = np.array([-.2, -.2, -.1, .2, .2, .1])
LO = np.array([-10., -6., 0.]) + .0001
HI = np.array([10., 6., 4.]) - .0001
NODES, WEIGHTS = np.polynomial.legendre.leggauss(24)


def controls(row):
    q = np.fromstring(row["controls"], sep=" ").reshape(-1, 3)
    require(len(q) >= 6 and np.isfinite(q).all(), row["id"])
    return q


def gap(points, boxes):
    """Signed L-infinity separation from the union of boxes, positive outside."""
    pts = points[:, None, :]
    return np.maximum(boxes[:, :3]-pts, pts-boxes[:, 3:]).max(axis=2).min(axis=1)


def certificate(spline, m, h, boxes, speed, pad, sphere=False):
    """Lipschitz intervals independent of the C++ Bezier hulls.

    At any time within dt of a midpoint, each coordinate differs at most
    speed * dt in the chosen norm. Retain the smallest bound over all final intervals.
    """
    times = (np.arange(m)+.5)*h
    radius = h/2
    minimum = np.inf
    for _ in range(28):
        xyz = spline(times)
        if sphere:
            x = xyz[:, None, :]
            offset = np.maximum(0., np.maximum(boxes[:, :3]-x, x-boxes[:, 3:]))
            separation = np.linalg.norm(offset, axis=2).min(axis=1)
        else:
            separation = np.minimum(gap(xyz, boxes), np.minimum(xyz-LO, HI-xyz).min(axis=1))
        lower = separation - speed*radius
        ok = lower > pad+1.e-8
        if ok.any():
            minimum = min(minimum, lower[ok].min())
        if ok.all():
            return float(minimum)
        require(separation.min() > pad, "A curve intersects the required envelope")
        radius /= 2
        unresolved = times[~ok]
        require(len(unresolved) <= 100000, "Excessive subdivision")
        times = np.r_[unresolved-radius, unresolved+radius]
    raise ValueError("Independent interval check could not certify this spline")


def diagnose(item):
    scene, reason, base, guard, trials = item
    key = scene["id"]
    extra = reason != "keep"
    require(extra == bool(trials), (key, "unexpected or missing recovery call"))
    source = trials[0] if extra else guard
    boxes = np.asarray(scene["boxes"])
    expanded = boxes + PAD
    endpoints = np.array([scene["start"], scene["goal"]])
    a, b = gap(endpoints, expanded)
    old_gap = closest(controls(base), expanded)[0] if reason == "uncertified" else None
    status = source["status"] if extra else "kept"
    result = dict(id=key, family=scene["family"], reason=reason, status=status,
                  start_gap_inf_m=a, goal_gap_inf_m=b, old_inflated_gap_m=old_gap,
                  repeats=len(trials), median_us=(np.median([float(x["solve_us"]) for x in trials])
                                                  if extra else None))
    if status not in ("kept", "recovered"):
        require(not source["controls"], key)
        return result
    q, h = controls(source), float(source["h"])
    if not extra:
        old = controls(base)
        require(old.shape == q.shape and base["h"] == guard["h"] and
                np.array_equal(old[:3], q[:3]) and np.array_equal(old[-3:], q[-3:]), key)
    require(h > 0. and math.isfinite(h), key)
    m, duration = len(q)-3, (len(q)-3)*h
    spline = BSpline(np.arange(-3, len(q)+1)*h, q, 3)
    v, a, j = [spline.derivative(k) for k in (1, 2, 3)]
    # Every derivative stays in the convex hull of its own spline controls.
    v_upper, a_upper, j_peak = [np.linalg.norm(f.c, axis=1).max() for f in (v, a, j)]
    pos_err = np.linalg.norm(spline([0., duration])-endpoints, axis=1)
    vel_target = np.array([scene["velocity"], [0., 0., 0.]])
    v_err = np.linalg.norm(v([0., duration])-vel_target, axis=1)
    a_err = np.linalg.norm(a([0., duration]), axis=1)
    require(pos_err.max() < .20, (key, "endpoint"))
    if extra:
        require(max(pos_err.max(), v_err.max(), a_err.max()) < 1.e-8, (key, "endpoint state"))
        require(v_upper < 2.+1.e-9 and a_upper < 3.+1.e-9 and j_peak < 15.+1.e-9, (key, "limits"))
    jit = h*np.sum(j((np.arange(m)+.5)*h)**2)
    if not extra:
        require(math.isclose(jit, float(guard["jerk"]), rel_tol=1.e-8), key)
    protected = .23 if extra else 0.
    low = certificate(spline, m, h, expanded, np.abs(v.c).max(), protected)
    # Independent numerical minimum over all piecewise polynomial distances.
    dist, u, box = closest(q, boxes)
    require(dist+1.e-8 >= .1+low, (key, dist, low))
    sphere_low = None
    if dist > .33:
        sphere_low = certificate(spline, m, h, boxes, v_upper, .33, sphere=True)
        require(dist+1.e-8 >= sphere_low, (key, dist, sphere_low))
    times = ((np.arange(m)[:, None]+.5)+.5*NODES[None, :])*h
    length = .5*h*np.sum(np.linalg.norm(v(times), axis=2)*WEIGHTS)
    digest = hashlib.sha256((source["h"]+"\n"+source["controls"]).encode("ascii")).hexdigest()
    return dict(result, spline_sha256=digest, n=len(q), h=h, duration_s=duration, length_m=length,
                clearance_m=dist, closest_s=u*h, closest_box=box, certified_lower_inf_m=low,
                sphere_lower_m=sphere_low,
                start_error_m=pos_err[0], goal_error_m=pos_err[1],
                initial_v_error=v_err[0], final_v_error=v_err[1],
                initial_a_error=a_err[0], final_a_error=a_err[1],
                v_bound=v_upper, a_bound=a_upper, peak_jerk=j_peak, jerk_integral=jit)


def summary(records, extra, screens):
    groups = dict(all=records,
                  keep=[r for r in records if r["reason"] == "keep"],
                  recovery=[r for r in records if r["reason"] != "keep"])
    for family in FAMILIES:
        groups[family] = [r for r in records if r["family"] == family]
    if screens:
        groups["clearance_extra"] = list(extra.values())
        groups["clearance_policy"] = [extra.get(r["id"], r) for r in records]
    for name, group in groups.items():
        ok = [r for r in group if r["status"] in ("kept", "recovered")]
        times = [r["median_us"] for r in group if r["median_us"] is not None]
        def count(col, value):
            return sum(r[col] == value for r in group)

        stats = dict(group=name, requested=len(group), no_plan=count("reason", "no_plan"),
                     uncertified=count("reason", "uncertified"), endpoint=count("reason", "endpoint"),
                     near_body=count("reason", "near_body"),
                     kept=count("status", "kept"), recovered=count("status", "recovered"),
                     valid=len(ok), below_033=sum(r["clearance_m"] < .33 for r in ok))
        if name == "clearance_policy":
            require(all(r["sphere_lower_m"] > .33 for r in ok), "Sphere policy")
            stats.update(screened=len(screens),
                         check_median_us=np.median([v[0] for v in screens.values()]),
                         grid_only_triggers=sum(not v[1] for v in screens.values()))
        if times:
            stats.update(recovery_median_us=np.median(times), recovery_p95_us=np.percentile(times, 95))
        if ok:
            for column in ("duration_s", "length_m", "clearance_m"):
                arr = [r[column] for r in ok]
                for op in (np.min, np.mean, np.median, np.max):
                    label = {np.min: "min", np.mean: "mean", np.median: "median", np.max: "max"}[op]
                    stats[label+"_"+column] = op(arr)
            for column in ("v_bound", "a_bound", "peak_jerk"):
                stats["max_"+column] = max(r[column] for r in ok)
        yield stats


def compare_table(path, records, write):
    columns = list(dict.fromkeys(key for r in records for key in r))
    if write:
        with path.open("w", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, fieldnames=columns, lineterminator="\n")
            writer.writeheader()
            writer.writerows(records)
        return
    with path.open(encoding="utf-8", newline="") as handle:
        reader = csv.DictReader(handle)
        require(reader.fieldnames == columns, path)
        previous = list(reader)
    require(len(previous) == len(records), path)
    for actual, expected in zip(records, previous):
        for key in columns:
            x, y = actual.get(key), expected[key]
            if isinstance(x, (float, np.floating)):
                require(math.isclose(float(x), float(y), rel_tol=2.e-8, abs_tol=1.e-9),
                        (path.name, key, x, y))
            else:
                require(("" if x is None else str(x)) == y, (path.name, key, x, y))


def read_trials(source, out, binary, extra=None):
    trials = defaultdict(list)
    filename = "trials.csv.gz" if extra is None else "extra_trials.csv.gz"
    for trial in rows(out / filename):
        trials[trial["id"]].append(trial)
    if extra is not None:
        require(trials.keys() == extra, "Unexpected additional requests")
    if binary:
        with TemporaryDirectory() as tmp:
            replay(binary, source, Path(tmp), 1, extra)
            fresh = {r["id"]: r for r in rows(Path(tmp) / filename)}
            require(fresh.keys() == trials.keys(), "Replay set")
            for key, r in fresh.items():
                for col in r.keys() - {"solve_us"}:
                    require(r[col] == trials[key][0][col], (key, col, "replay differs"))
    n_repeats = {len(t) for t in trials.values()}
    require(len(n_repeats) <= 1, "Mixed repeat counts")
    for key, group in trials.items():
        for i, r in enumerate(group):
            require(int(r["rep"]) == i and float(r["solve_us"]) > 0. and
                    (i == 0 or (not r["guide"] and not r["controls"])), key)
            for col in r.keys() - {"rep", "solve_us", "guide", "controls"}:
                require(r[col] == group[0][col], (key, col, "unstable"))
    return trials


def verify_screens(source, out, records, binary):
    grouped = defaultdict(list)
    for row in rows(out / "checks.csv.gz"):
        grouped[row["id"]].append(row)
    kept = {r["id"]: r for r in records if r["reason"] == "keep"}
    require(grouped.keys() == kept.keys(), "Missing or unexpected screening logs")
    extra = set()
    screens = {}
    for key, group in grouped.items():
        ok = kept[key]["clearance_m"] > .33
        grid_ok = group[0]["grid_clear"] == "1"
        require(ok or not grid_ok, (key, "unsafe inflated-map policy"))
        require(len(group) == len(grouped[next(iter(grouped))]), key)
        for i, row in enumerate(group):
            require(int(row["rep"]) == i and int(row["solid_clear"]) == ok and
                    int(row["grid_clear"]) == grid_ok and float(row["check_us"]) > 0.,
                    (key, "screening disagrees with distance minimum"))
        screens[key] = (np.median([float(r["check_us"]) for r in group]), grid_ok)
        if not ok:
            extra.add(key)
    if binary:
        with TemporaryDirectory() as tmp:
            dest = Path(tmp)
            require(screen(binary.with_name("clearance_bench"), source, dest, 1) == extra,
                    "Recompiled screening differs")
            for r in rows(dest / "checks.csv.gz"):
                require(int(r["grid_clear"]) == screens[r["id"]][1], "Grid screening differs")
    return extra, screens


def verify_grid(out, records, extra, screens):
    logs = list(rows(out / "grid.csv.gz"))
    require(len(logs) == len(records), "GridMap replay coverage")
    for item, log in zip(records, logs):
        key = item["id"]
        selected = extra.get(key, item)
        old = item["status"] == "kept"
        replaced = selected["status"] == "recovered"
        require(log["id"] == key and log["mode"] == selected["reason"], (key, "GridMap mode"))
        require(int(log["original_ok"]) == old, (key, "GridMap input"))
        if key in screens:
            require(int(log["grid_clear"]) == screens[key][1], (key, "GridMap body query"))
        err = max(selected["start_error_m"], selected["goal_error_m"])
        require(math.isclose(float(log["max_endpoint_error_m"]), err, abs_tol=1.e-9) and
                math.isclose(float(log["jerk_integral"]), selected["jerk_integral"], rel_tol=1.e-8),
                (key, "UniformBspline"))
        for field in ("snapshot_us", "solve_us"):
            require(float(log[field]) > 0. if replaced else float(log[field]) == 0., (key, field))


def verify(source, out, jobs, write, binary=None):
    generated = list(split_rows(source))
    first = generated[0][0]["seed"]
    require(first in (1001, 2001) and len(generated) == 500, "Unexpected validation protocol")
    require([s for s, *_ in generated] ==
            [make_case(k, i) for i in range(first, first+100) for k in FAMILIES], "Scene generator")
    upstream, _ = check_raw(*load(source))
    require(len(upstream) == 500 and upstream.calls.nunique() == 1 and
            upstream.stable.eq(1).all(), "Inconsistent repeated EGO calls")
    if (source / "attempts.csv").exists():
        with (source / "attempts.csv").open(encoding="utf-8", newline="") as f:
            eligible = {r["id"] for r in csv.DictReader(f) if r["valid"] == "1"}
        require(eligible == {s["id"] for s, reason, *_ in generated if reason == "keep"},
                "Changed primary eligibility")
    trials = read_trials(source, out, binary)
    items = [(s, reason, b, g, trials.pop(s["id"], [])) for s, reason, b, g in generated]
    require(not trials, "Unmatched trials")
    with mp.Pool(jobs) as pool:
        records = pool.map(diagnose, items)
        extra, screens = {}, {}
        if (out / "checks.csv.gz").exists():
            keys, screens = verify_screens(source, out, records, binary)
            second = read_trials(source, out, binary, keys)
            more = [(s, "near_body", b, g, second[s["id"]]) for s, _, b, g in generated
                    if s["id"] in keys]
            extra = {r["id"]: r for r in pool.map(diagnose, more)}
            compare_table(out / "additional.csv", list(extra.values()), write)
    groups = list(summary(records, extra, screens))
    if (out / "grid.csv.gz").exists():
        verify_grid(out, records, extra, screens)
    compare_table(out / "cases.csv", records, write)
    compare_table(out / "summary.csv", groups, write)
    for group in groups[:3]+[g for g in groups if g["group"].startswith("clearance")]:
        print(group["group"], group["valid"], "/", group["requested"],
              "below 0.33 m", group["below_033"], "min m", group.get("min_clearance_m"),
              "median s", group.get("median_duration_s"), "median us", group.get("recovery_median_us"))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path, help="Recovery archive with trials.csv.gz")
    parser.add_argument("--source", type=Path, help="Original EGO benchmark directory")
    parser.add_argument("--jobs", type=int, default=2)
    parser.add_argument("--write", action="store_true", help="Create the tables instead of comparing them")
    parser.add_argument("--binary", type=Path, help="Rerun recovery and compare actual control strings")
    args = parser.parse_args()
    source = args.source or (args.out if (args.out / "scenes.json").exists() else ROOT / "results/test")
    verify(source, args.out, args.jobs, args.write, args.binary)
