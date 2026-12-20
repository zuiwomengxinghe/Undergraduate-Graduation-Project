#!/usr/bin/env python3
"""Closed-loop diagnostics. The reference jerk is not measured vehicle jerk."""
import argparse
import json
from pathlib import Path
import re

import numpy as np
import pandas as pd

from metrics import cubic, distance, path_length, segment_jerk


def table(folder, name):
    path = folder/(name+".csv")
    return np.loadtxt(str(path if path.exists() else path.with_suffix(".csv.gz")),
                      skiprows=1, delimiter=",")


def reference(m, cmd):
    total_j, active_time, jumps, errors = 0., 0., [], []
    spans = m["splines"]
    position_jumps, speed_jumps = [], []
    cmd_window_j = 0.
    scheduled = np.searchsorted([s["t"] for s in spans], cmd[:, 0], side="right")
    different = int(np.count_nonzero(scheduled != cmd[:, -1]))
    next_cmd = np.r_[cmd[1:, 0], m["elapsed"]]
    previous = None
    assert [s["traj_id"] for s in spans] == list(range(1, len(spans)+1))
    assert set(cmd[:, -1].astype(int)).issubset({s["traj_id"] for s in spans})
    for i, s in enumerate(spans):
        knots = np.array(s["knots"])
        q = np.array(s["controls"])
        h = knots[4] - knots[3]
        assert s["order"] == 3 and len(knots) == len(q)+4
        assert h > 0 and abs(knots[3]) < 1.e-8 and np.allclose(np.diff(knots), h)
        duration = (len(q)-3)*h
        stop = (spans[i+1]["t"] if i+1 < len(spans) else m["elapsed"]) - s["t"]
        assert stop >= 0
        use = min(stop, duration)
        active_time += use
        total_j += segment_jerk(q, h, use)
        loc, vel, acc, _ = cubic(q, h, [0., use])
        if previous is not None:
            position_jumps.append(float(np.linalg.norm(loc[0]-previous[0])))
            speed_jumps.append(float(np.linalg.norm(vel[0]-previous[1])))
            jumps.append(float(np.linalg.norm(acc[0]-previous[2])))
        previous = (loc[-1], vel[-1] if stop < duration else np.zeros(3),
                    acc[-1] if stop < duration else np.zeros(3))
        # Compare the reconstructed position to the actual command with its own trajectory ID.
        idx = cmd[:, -1] == s["traj_id"]
        part = cmd[idx]
        if len(part):
            pos, _, _, _ = cubic(q, h, part[:, 0]-s["t"])
            errors.extend(np.linalg.norm(part[:, 1:4]-pos, axis=1))
            # Sensitivity to ROS transport. Use the active ID on each command
            # interval instead of assuming that a publication takes effect instantly.
            edges = h*np.arange(len(q)-3)
            lo = np.maximum(part[:, 0, None]-s["t"], edges)
            hi = np.minimum(next_cmd[idx, None]-s["t"], edges+h)
            energy = np.sum((np.diff(q, n=3, axis=0)/h**3)**2, axis=1)
            cmd_window_j += np.maximum(hi-lo, 0.).sum(axis=0) @ energy
    return dict(splines=len(spans), reference_jerk=total_j, active_s=active_time,
                command_id_mismatch=different, command_window_jerk=cmd_window_j,
                switch_pos_max=max(position_jumps, default=0.), switch_vel_max=max(speed_jumps, default=0.),
                switch_acc_mean=float(np.mean(jumps)) if jumps else 0.,
                switch_acc_max=max(jumps, default=0.), cmd_reconstruction_max=max(errors))


def flight(path):
    meta = json.loads((path/"mission.json").read_text())
    od, cmd = (table(path, key) for key in ("odom", "cmd"))
    assert np.all(np.diff(od[:, 0]) > 0) and np.all(np.diff(cmd[:, 0]) > 0)
    assert np.isfinite(od).all() and np.isfinite(cmd).all() and len(od) > 0 and len(cmd) > 0
    assert abs(od[-1, 0] - meta["elapsed"]) < 1.e-6
    inputs = meta["inputs"]
    v = np.linalg.norm(od[:, 4:7], axis=1)
    x = od[:, 1:4]
    d = distance(x, inputs["boxes"])
    e = np.linalg.norm(x-inputs["goal"], axis=1)
    settled = (e < .20) & (v < .15)
    first = np.flatnonzero(~settled)
    start = first[-1]+1 if len(first) else 0
    held = 0 if start == len(od) else od[-1, 0]-od[start, 0]
    if meta["arrived"]:
        assert held >= .5-1e-7
    rec_x = np.array([np.interp(cmd[:, 0], od[:, 0], od[:, k]) for k in (1,2,3)]).T
    tracking = np.linalg.norm(rec_x - cmd[:, 1:4], axis=1)
    filtered = [event for _, event in meta["events"] if "[smooth]" in event]
    updated = sum("status=accepted" in s for s in filtered)
    if meta["mode"] == "base":
        assert not filtered
    if meta["mode"] == "guard":
        assert filtered, "Missing smoothing logs"
    runtime = [float(match.group(1)) for v in filtered
               if (match := re.search(r"us=([.0-9]+)", v))]
    row = dict(run=path.name, scene=meta["scene"], mode=meta["mode"], arrived=int(meta["arrived"]),
               odom_count=len(od), cmd_count=len(cmd), elapsed=meta["elapsed"],
               initial_error=np.linalg.norm(x[0]-inputs["start"]), initial_speed=v[0],
               terminal_error=e[-1], terminal_speed=v[-1], held_s=held,
               length=path_length(x), min_distance=d.min(), below_033=int(d.min() < .33),
               intersects=int(d.min() == 0), max_odom_gap=np.max(np.diff(od[:, 0])),
               peak_speed=v.max(), min_height=x[:, 2].min(), max_height=x[:, 2].max(),
               tracking_rmse=np.sqrt(np.mean(tracking**2)), tracking_peak=tracking.max(),
               smooth_calls=len(filtered), updated=updated,
               median_extra_us=float(np.median(runtime)) if runtime else 0.,
               emergency=sum("emergency stop!" in event for _, event in meta["events"]))
    row.update(reference(meta, cmd))
    return row


def summarize(folder, dest, partial=False):
    rows = []
    for f in sorted(folder.glob("*/mission.json")):
        if json.loads(f.read_text()).get("capture"):
            continue
        row = flight(f.parent)
        row["pair"] = "_".join(row["run"].split("_")[:2])
        rows.append(row)
    if not rows:
        raise ValueError("No flight recordings found")
    df = pd.DataFrame(rows)
    if not partial:
        assert df.groupby("pair")["mode"].apply(lambda s: sorted(s) == ["base","guard"]).all()
    out = []
    pairs = []
    metrics = ["elapsed","length","min_distance","peak_speed","tracking_rmse","terminal_error",
               "reference_jerk","command_window_jerk","switch_pos_max","switch_vel_max",
               "switch_acc_mean","switch_acc_max","splines"]
    for key in list(dict.fromkeys(df.scene)) + ["overall"]:
        sub = df if key == "overall" else df[df.scene == key]
        for mode in ("base", "guard"):
            group = sub[sub["mode"] == mode]
            if len(group) == 0:
                continue
            r = dict(scene=key, mode=mode, n=len(group), arrived=group.arrived.sum(),
                     below_033=group.below_033.sum(), intersects=group.intersects.sum(),
                     worst_distance=group.min_distance.min(), events=group.smooth_calls.sum(),
                     updated=group.updated.sum(), emergency=group.emergency.sum())
            for k in metrics:
                r[k] = group[k].mean()
                r[k+"_sd"] = group[k].std()
            out.append(r)
        a = sub[sub["mode"]=="base"].set_index("pair")
        b = sub[sub["mode"]=="guard"].set_index("pair")
        ids = a.index.intersection(b.index)
        if len(ids):
            changes = 100*(1-b.loc[ids, "reference_jerk"]/a.loc[ids, "reference_jerk"])
            pairs.append(dict(scene=key, paired=len(ids), change_pct=changes.mean(),
                              improved=int((changes > 0).sum()),
                              delta_time=(b.loc[ids,"elapsed"]-a.loc[ids,"elapsed"]).mean(),
                              delta_distance=(b.loc[ids,"min_distance"]-a.loc[ids,"min_distance"]).mean()))
    summary = pd.DataFrame(out)
    paired = pd.DataFrame(pairs)
    if not partial:
        dest.mkdir(exist_ok=True, parents=True)
        for f, obj in [("flights",df), ("summary",summary), ("pairs",paired)]:
            obj.to_csv(dest/(f+".csv"), index=False, float_format="%.12g")
    print(summary[["scene","mode","n","arrived","elapsed","length","min_distance","worst_distance",
                   "tracking_rmse","reference_jerk","switch_acc_mean","events","updated"]].round(4).to_string(index=False))
    print(paired.round(4).to_string(index=False))
    print("Max reconstruction error (m):", df.cmd_reconstruction_max.max())
    print("Max odometry gap (s):", df.max_odom_gap.max())


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("folder", type=Path)
    ap.add_argument("--out", type=Path)
    ap.add_argument("--partial", action="store_true", help="preview ongoing runs, without saving")
    args = ap.parse_args()
    summarize(args.folder, args.out or args.folder, args.partial)
