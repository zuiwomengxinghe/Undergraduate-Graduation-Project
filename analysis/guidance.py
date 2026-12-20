#!/usr/bin/env python3
"""Match planner logs to flown references. Report time, derivative bounds and interventions."""
import argparse
import json
from pathlib import Path

import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parents[1]
CFG = json.loads((ROOT/"config/protocol.json").read_text())["complex"]


def fields(line):
    return dict(x.split("=", 1) for x in line.split()[1:] if "=" in x)


def read_events(m):
    issued = [fields(line) for _, line in m["events"] if line.startswith("[route]")]
    smooth = [fields(line) for _, line in m["events"] if line.startswith("[smooth]")]
    waiting = [fields(line) for _, line in m["events"] if line.startswith("[route-wait]")]
    n = len(m["splines"])
    if len(issued) != n or len(smooth) != n:
        raise ValueError("Missing a guidance or smoothing decision")
    maxima = np.zeros(3)
    seen = 0
    for i, (route, spline) in enumerate(zip(issued, m["splines"]), 1):
        if int(route["id"]) != i or spline["traj_id"] != i or route["src"] not in ("ego", "restart", "bend", "finish", "brake"):
            raise ValueError("Invalid route log or reference index")
        if int(route["seen"]) < seen or int(route["frames"]) < 1:
            raise ValueError("Invalid cloud update")
        seen = int(route["seen"])
        h = spline["knots"][4]-spline["knots"][3]
        q = np.array(spline["controls"])
        # Convex-hull bounds on the complete outgoing spline, including unflown tails.
        for j in range(3):
            q = np.diff(q, axis=0)/h
            maxima[j] = max(maxima[j], np.linalg.norm(q, axis=1).max())
    limits = np.array([CFG["guide_limits"][s] for s in "vaj"])
    if (maxima > limits * 1.000002).any():
        raise ValueError(f"Out-of-bounds spline {maxima}")
    timings = np.array([float(d["us"]) for d in issued+waiting])
    before = sum(float(d["before"]) for d in smooth)
    after = sum(float(d["after"]) for d in smooth)
    r = dict(published=n, ego=sum(x["src"] == "ego" for x in issued),
             restart=sum(x["src"] == "restart" for x in issued),
             bend=sum(x["src"] == "bend" for x in issued),
             finish=sum(x["src"] == "finish" for x in issued),
             brake=sum(x["src"] == "brake" for x in issued), layered=bool(m.get("braking")),
             calls=sum(int(x["calls"]) for x in issued+waiting),
             retries=len(waiting), danger_waits=sum(int(x["danger"]) for x in waiting),
             updated=sum(x["status"] == "accepted" for x in smooth),
             all_before=before, all_after=after, observed=seen,
             speed_bound=maxima[0], acc_bound=maxima[1], peak_jerk=maxima[2])
    return r, timings


def compute(folder, out):
    rows = []
    for path in sorted(folder.glob("*_guard/mission.json")):
        m = json.loads(path.read_text())
        if m["capture"] or not m.get("guidance"):
            continue
        entry, timings = read_events(m)
        entry.update(scene=m["scene"], run=path.parent.name)
        rows.append((entry, timings))
    reports = []
    for key in list(CFG["scenes"])+["overall"]:
        part = [r for r in rows if key == "overall" or r[0]["scene"] == key]
        if not part:
            continue
        df = pd.DataFrame([r[0] for r in part])
        us = np.concatenate([r[1] for r in part])
        summary = dict(scene=key, n=len(part), attempts=len(us))
        for metric in ["published", "ego", "bend", "restart", "finish", "calls", "retries",
                       "danger_waits", "updated", "all_before", "all_after"]:
            summary[metric] = df[metric].sum()
        if df["layered"].any():
            summary["brake"] = df["brake"].sum()
        elif df["brake"].sum():
            raise ValueError("Unrequested braking intervention")
        for metric in ["speed_bound", "acc_bound", "peak_jerk"]:
            summary[metric] = df[metric].max()
        before, after = summary["all_before"], summary["all_after"]
        summary.update(median_us=np.median(us), p95_us=np.percentile(us, 95),
                       max_us=us.max(), over_50ms=(us > 50000).sum(),
                       smoothing_pct=100*(1-after/before) if before else np.nan)
        reports.append(summary)
    out.mkdir(parents=True, exist_ok=True)
    groups = pd.DataFrame(reports)
    groups.to_csv(out/"guidance.csv", index=False, float_format="%.12g")
    print(groups[["scene","attempts","published","ego","bend","restart","finish","danger_waits",
                  "median_us","p95_us","max_us","smoothing_pct"]].round(3).to_string(index=False))


def normalized(infile, out):
    # Uniform time scaling of every active interval of the improved reference to
    # match the baseline's total active duration. This is a sensitivity analysis.
    table = pd.read_csv(infile)
    part = table[table.arrived == 1]
    a, b = (part[part["mode"] == mode].set_index("pair") for mode in ["base","guard"])
    both = a.index.intersection(b.index)
    a, b = a.loc[both], b.loc[both]
    ratio = b.active_s/a.active_s
    value = b.reference_jerk/a.reference_jerk
    df = pd.DataFrame(dict(scene=a.scene, clean=a.clean_arrived*b.clean_arrived,
                           seconds=b.elapsed-a.elapsed, active_ratio=ratio,
                           change_pct=100*(1-value), same_time_pct=100*(1-value*ratio**5),
                           tracking_cm=100*(b.tracking_rmse-a.tracking_rmse),
                           gap_cm=100*(b.envelope_gap-a.envelope_gap),
                           rate_pct=100*(1-b.rate_rms/a.rate_rms)))
    df.to_csv(out/"paired_detail.csv", index=True, float_format="%.12g")
    print(df.groupby("scene").mean().round(3).to_string())
    print("Mean",df.mean(numeric_only=True).round(3).to_dict())
    print("Median",df.median(numeric_only=True).round(3).to_dict())


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("folder", type=Path)
    ap.add_argument("--out", type=Path)
    args = ap.parse_args()
    target = args.out or args.folder
    compute(args.folder, target)
    normalized(target/"flights.csv", target)
