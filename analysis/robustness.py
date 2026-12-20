#!/usr/bin/env python3
"""Summarize low-speed time and sensitivity to individual maps, using paired arrivals."""
import argparse
import json
from pathlib import Path

import numpy as np
import pandas as pd

from flights import table


def motion(folder, runs):
    samples = []
    for row in runs.itertuples(index=False):
        od = table(folder / row.run, "odom")
        # Apply the measured speed to the interval ending at the given sample.
        dt = np.diff(od[:, 0], prepend=0.)
        if (dt < 0).any() or abs(dt.sum()-row.elapsed) > 1e-6:
            raise ValueError("Inconsistent odometry timestamps in " + row.run)
        speed = np.linalg.norm(od[:, 4:7], axis=1)
        m = json.loads((folder / row.run / "mission.json").read_text(encoding="utf-8"))
        last_plan = m["splines"][-1]["t"] if m["splines"] else 0.
        errors = [t for t,s in m["events"] if t > last_plan and s.startswith("Ran out of pool,")]
        tail = od[od[:,0] >= od[-1,0]-5,1:4]
        displacement = np.linalg.norm(tail - od[-1,1:4], axis=1).max()
        samples.append(dict(run=row.run, scene=row.scene, pair=row.pair, mode=row.mode,
                            arrived=row.arrived, elapsed_s=row.elapsed,
                            below_1_s=dt[speed < 1.].sum(), below_02_s=dt[speed < .2].sum(),
                            last_plan_s=last_plan, final_5s_radius_m=displacement,
                            index_errors_after_last=len(errors), first_error_s=errors[0] if errors else None,
                            last_error_s=errors[-1] if errors else None))
    return pd.DataFrame(samples)


def aggregate(flights, paired, times):
    # Use file IDs as keys. No pairing via row order.
    rows = []
    for omitted in [None] + sorted(set(flights.scene)):
        p = paired if omitted is None else paired[paired.scene != omitted]
        idx = p.pair
        if p.empty:
            continue
        parts = [flights[(flights["mode"] == mode) & flights.pair.isin(idx)].set_index("pair").loc[idx]
                 for mode in ("base", "guard")]
        a, b = parts
        if not (a.arrived.eq(1).all() and b.arrived.eq(1).all()):
            raise ValueError("Incomplete flight in paired statistics")
        lower = times[times.pair.isin(idx)].groupby("mode").below_1_s.mean()
        use = (a.command_window_jerk > 0) & b.command_window_jerk.notna()
        actual = 100*(1-b.loc[use, "command_window_jerk"]/a.loc[use, "command_window_jerk"])
        rows.append(dict(omitted=omitted or "none", n=len(idx), maps=len(set(p.scene)),
                         mean_pct=p.change_pct.mean(), median_pct=p.change_pct.median(),
                         equal_map_pct=p.groupby("scene").change_pct.mean().mean(),
                         changed=int(p.change_pct.gt(0).sum()), command_pairs=use.sum(),
                         command_pct=actual.mean(), normalized_pct=p.same_time_pct.mean(),
                         normalized_median_pct=p.same_time_pct.median(),
                         normalized_changed=p.same_time_pct.gt(0).sum(),
                         delta_s=p.seconds.mean(), faster=p.seconds.lt(0).sum(),
                         delta_tracking_cm=p.tracking_cm.mean(), better_tracking=p.tracking_cm.lt(0).sum(),
                         below1_base=lower["base"], below1_guard=lower["guard"]))
    return pd.DataFrame(rows)


def compute(folder, out):
    flights = pd.read_csv(out / "flights.csv")
    pairs = pd.read_csv(out / "paired_detail.csv")
    samples = motion(folder, flights)
    samples.to_csv(out / "motion.csv", index=False, float_format="%.12g")
    report = aggregate(flights, pairs, samples)
    report.to_csv(out / "robustness.csv", index=False, float_format="%.12g")
    print(report[["omitted", "n", "mean_pct", "equal_map_pct", "command_pct", "normalized_pct",
                  "delta_s", "below1_base", "below1_guard"]].round(4).to_string(index=False))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path, help="root of the cloud flights")
    parser.add_argument("--tables", type=Path, help="computed tables directory, defaults to folder")
    args = parser.parse_args()
    compute(args.folder, args.tables or args.folder)
