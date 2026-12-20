#!/usr/bin/env python3
"""Recompute all local metrics from the actual planner controls, without running ROS."""
import argparse
import csv
import gzip
import json
import multiprocessing as mp
from pathlib import Path
from collections import defaultdict

import numpy as np
import pandas as pd

from metrics import controls, describe, paired_ci


def worker(args):
    return describe(*args)


def load(folder):
    scenes = {r["id"]: r for r in json.loads((folder/"scenes.json").read_text())}
    with gzip.open(folder/"measurements.csv.gz", "rt") as f:
        records = list(csv.DictReader(f))
    return scenes, records


def check_raw(scenes, data):
    byid = defaultdict(list)
    records = {}
    for d in data:
        assert None not in d and None not in d.values(), "malformed data row"
        if d["mode"] in ("base", "guard"):
            byid[d["id"], d["mode"]].append(d)
        if int(d["rep"]) == 0:
            key = d["id"], d["mode"]
            assert key not in records
            records[key] = d
    rows = []
    for name in scenes:
        base = sorted(byid[name, "base"], key=lambda x: int(x["rep"]))
        assert [int(r["rep"]) for r in base] == list(range(len(base))) and base
        guard = sorted(byid[name, "guard"], key=lambda x: int(x["rep"]))
        flags = [r["status"] != "planner_failed" for r in base]
        assert len(guard) == sum(flags)
        stable = (max(flags) == min(flags))
        row = dict(id=name, family=scenes[name]["family"], calls=len(base),
                   planned=int(flags[0]), stable=int(stable), valid=0, accepted=0,
                   plan_us=np.median([float(x["plan_us"]) for x in base]))
        if flags[0]:
            b, g = base[0], guard[0]
            for mode in ("base", "guard", "zero", "raw", "post", "band"):
                assert (name, mode) in records
            for orig, mod in zip([r for r in base if r["status"] == "planned"], guard):
                assert orig["rep"] == mod["rep"] and orig["h"] == mod["h"]
                assert float(mod["jerk"]) <= float(orig["jerk"])+1e-8
                assert float(mod["band"]) >= float(orig["band"])
                assert float(mod["peak_jerk"]) <= float(orig["peak_jerk"])+1e-8
                for col, bound in (("v_bound", 2.), ("v_axis", 2.), ("a_bound", 3.), ("a_axis", 3.)):
                    assert float(mod[col]) <= max(float(orig[col]), bound) + 1e-8
                stable &= all(np.isclose(float(r["jerk"]), float(d["jerk"]), rtol=1e-8)
                              for r, d in [(orig, b), (mod, g)])
            qb, qg = controls(b), controls(g)
            assert qb.shape == qg.shape and np.array_equal(qb[:3], qg[:3]) and np.array_equal(qb[-3:], qg[-3:])
            if g["status"] != "accepted":
                assert np.array_equal(qb, qg)
            row.update(stable=int(stable), accepted=int(g["status"] == "accepted"),
                       extra_us=np.median([float(x["extra_us"]) for x in guard]),
                       total_us=np.median([float(x["plan_us"])+float(x["extra_us"]) for x in guard]))
        rows.append(row)
    return pd.DataFrame(rows), [x for x in records.values() if x["status"] != "planner_failed"]


def compare(base, other, name):
    a = base[base.valid == 1]
    b = other.loc[a.index]
    if not len(a):
        return dict(group=name, valid=0)
    reduction = 100*(1-b.jerk/a.jerk)
    ci = paired_ci(reduction)
    result = dict(group=name, valid=len(a), accepted=int((b.status == "accepted").sum()),
                  kept_valid=int(b.valid.sum()), band_decreased=int((b.band < a.band).sum()),
                  jerk_change_pct=reduction.mean(), median_pct=float(np.median(reduction)),
                  ci_low=ci[0], ci_high=ci[1], improved=int((reduction > 1e-5).sum()),
                  shorter_clearance=int((b.min_distance+1e-6 < a.min_distance).sum()),
                  d33_base=int((a.min_distance < .33).sum()), d33_new=int((b.min_distance < .33).sum()),
                  drops_33=int(((a.min_distance >= .33) & (b.min_distance < .33)).sum()))
    for key in ("jerk", "peak_jerk", "time", "length", "min_distance", "peak_speed", "peak_acc",
                "start_error", "goal_error", "shift"):
        x, y = a[key], b[key]
        result[key+"_base"], result[key+"_new"] = x.mean(), y.mean()
        result[key+"_diff"] = (y-x).mean()
    return result


def evaluate(folder, out, jobs):
    scenes, data = load(folder)
    attempts, good = check_raw(scenes, data)
    pairs = [(row, scenes[row["id"]]) for row in good]
    with mp.Pool(jobs) as pool:
        full = pd.DataFrame(pool.map(worker, pairs))
    out.mkdir(exist_ok=True, parents=True)
    base = full[full["mode"] == "base"].set_index("id")
    guard = full[full["mode"] == "guard"].set_index("id")
    attempts["valid"] = attempts["id"].map(base.valid).fillna(0).astype(int)
    assert guard.valid.equals(base.valid)
    attempts.to_csv(out/"attempts.csv", index=False, float_format="%.10g")
    full.to_csv(out/"metrics.csv", index=False, float_format="%.12g")
    summary = [compare(base, guard, "overall")]
    for family in dict.fromkeys(attempts.family):
        summary.append(compare(base[base.family == family], guard, family))
    for m in sorted(set(full["mode"]) - {"base", "guard"}):
        summary.append(compare(base, full[full["mode"] == m].set_index("id"), m))
    summaries = pd.DataFrame(summary)
    summaries.to_csv(out/"summary.csv", index=False, float_format="%.12g")
    print("Attempted, returned, certified, accepted, repeatable")
    print(len(attempts), *[int(attempts[k].sum()) for k in ["planned", "valid", "accepted", "stable"]])
    print(summaries[["group","valid","accepted","kept_valid","jerk_change_pct","median_pct",
                     "min_distance_diff","drops_33","band_decreased"]].round(4).to_string(index=False))
    print("Median time (us), P95, max")
    for k in ("plan_us", "extra_us", "total_us"):
        print(k, np.percentile(attempts[attempts.valid == 1][k], [50, 95, 100]).round(3))
    print("Largest distance discretization bound (m)", full.distance_error_bound.max())


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("folder", type=Path)
    ap.add_argument("--out", type=Path)
    ap.add_argument("--jobs", type=int, default=4)
    args = ap.parse_args()
    evaluate(args.folder, args.out or args.folder, args.jobs)
