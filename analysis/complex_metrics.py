#!/usr/bin/env python3
"""Audit recorded SO(3) flights against the original global point clouds.

A cloud point is the center of a closed 0.1 m cube. All distances and thin
rotor-disk tests are performed at odometry timestamps, in world coordinates.
Group counts and worst clearances use every run. Performance means use arrivals.
Paired reductions compare the same map, start, goal and repeat, with both runs
arrived. J is the integral for the active reference segments, not vehicle jerk.
"""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import re

import numpy as np
import pandas as pd
from scipy.spatial import cKDTree

from attitude import EPS, HUBS, HUB_LABELS, RADIUS, disk_radius_to_box, rates, rotation
from flights import reference, table
from metrics import path_length

HALF = .05
HALF_DIAGONAL = HALF * np.sqrt(3.)


class CubeMap:
    """One spatial index per recorded scene. No map downsampling or hull removal."""

    def __init__(self, xyz):
        self.xyz = np.asarray(xyz, dtype=float, order="C")
        if self.xyz.ndim != 2 or self.xyz.shape[1] != 3 or not len(self.xyz):
            raise ValueError("Expected a nonempty N x 3 array in meters")
        self.tree = cKDTree(self.xyz)

    def nearest(self, points, screen=None):
        """Global minimum over sampled points and cubes, plus all close pairs.

        The cube at the nearest center gives an upper bound U on the global
        minimum. A cube at center distance r is at least r - sqrt(3)*HALF
        away. The search radius therefore covers all better candidates, plus
        all possible disk contacts when screen=RADIUS.
        """
        r, ids = self.tree.query(points)
        upper = np.linalg.norm(np.maximum(np.abs(points-self.xyz[ids])-HALF, 0.), axis=1).min()
        radius = max(upper, screen or 0.) + HALF_DIAGONAL + 2*EPS
        eligible = np.flatnonzero(r <= radius)
        best = (np.inf, None, None)
        near = []
        for start in range(0, len(eligible), 1024):
            idx = eligible[start:start+1024]
            groups = self.tree.query_ball_point(points[idx], radius)
            i = np.repeat(idx, [len(g) for g in groups])
            k = np.concatenate(groups).astype(np.intp, copy=False)
            delta = np.maximum(np.abs(points[i]-self.xyz[k])-HALF, 0.)
            d = np.linalg.norm(delta, axis=1)
            j = d.argmin()
            if d[j] < best[0]:
                best = (d[j], i[j], k[j])
            if screen is not None:
                possible = d <= screen+EPS
                near.extend(zip(i[possible], k[possible]))
        return best, near

    def geometry(self, od):
        pos = od[:, 1:4]
        (clearance, center_t, center_k), _ = self.nearest(pos)
        rot = rotation(od)
        hubs = (pos[:, None, :] + (rot @ HUBS.T).transpose(0, 2, 1)).reshape(-1, 3)
        (minimum, h, k), candidates = self.nearest(hubs, RADIUS)
        hits = []
        for index, obstacle in candidates:
            t, j = divmod(index, len(HUBS))
            point = self.xyz[obstacle]
            box = np.r_[point-HALF, point+HALF]
            if disk_radius_to_box(hubs[index], rot[t, :, :2], box) <= RADIUS+EPS:
                hits.append((t, j, obstacle))
        i, rotor = divmod(h, len(HUBS))
        return dict(min_distance=clearance, min_distance_t=od[center_t, 0],
                    center_obstacle=center_k, below_033=int(clearance < .33),
                    intersects=int(clearance <= EPS), envelope_gap=minimum-RADIUS,
                    gap_t=od[i, 0], rotor=HUB_LABELS[rotor], obstacle=k,
                    candidate_tests=len(candidates), disk_samples=len({t for t, _, _ in hits}),
                    first_hit_s=od[hits[0][0], 0] if hits else None,
                    last_hit_s=od[hits[-1][0], 0] if hits else None,
                    first_hit_rotor=HUB_LABELS[hits[0][1]] if hits else None,
                    first_hit_obstacle=hits[0][2] if hits else None)


def flight(path, m, cloud):
    """Use the original closed-loop timing and control-point reconstruction."""
    od = np.atleast_2d(table(path, "odom"))
    cmd = np.atleast_2d(table(path, "cmd"))
    if not cmd.size:
        cmd = np.empty((0, 13))
    for data in (od, cmd):
        if not np.isfinite(data).all() or not np.all(np.diff(data[:, 0]) > 0):
            raise ValueError(f"Invalid samples or non-monotonic timestamps: {path}")
    if len(od) < 2 or od.shape[1] != 14 or abs(od[-1, 0]-m["elapsed"]) > 1e-6:
        raise ValueError(f"Expected complete SO(3) odometry: {path}")
    inputs = m["inputs"]
    x = od[:, 1:4]
    speed = np.linalg.norm(od[:, 4:7], axis=1)
    error = np.linalg.norm(x-inputs["goal"], axis=1)
    outside = np.flatnonzero((error >= .20) | (speed >= .15))
    first = outside[-1]+1 if len(outside) else 0
    held = od[-1, 0]-od[first, 0] if first < len(od) else 0.
    if bool(m["arrived"]) != (held >= .5-1e-7):
        raise ValueError(f"Logged arrival disagrees with the odometry: {path}")
    events = [text for _, text in m.get("events", [])]
    calls = [s for s in events if "[smooth]" in s]
    costs = [float(v.group(1)) for s in calls if (v := re.search(r"us=([.0-9]+)", s))]
    row = dict(run=path.name, scene=m["scene"], mode=m["mode"], arrived=int(m["arrived"]),
               odom_count=len(od), cmd_count=len(cmd), elapsed=m["elapsed"],
               initial_error=np.linalg.norm(x[0]-inputs["start"]), initial_speed=speed[0],
               terminal_error=error[-1], terminal_speed=speed[-1], held_s=held,
               length=path_length(x), max_odom_gap=np.diff(od[:, 0]).max(),
               peak_speed=speed.max(), min_height=x[:, 2].min(), max_height=x[:, 2].max(),
               smooth_calls=len(calls), updated=sum("status=accepted" in s for s in calls),
               median_extra_us=float(np.median(costs)) if costs else 0.,
               emergency=sum("emergency stop!" in s.lower() for s in events),
               splines=len(m["splines"]), replans=max(0, len(m["splines"])-1))
    if len(cmd):
        rec = np.stack([np.interp(cmd[:, 0], od[:, 0], component) for component in x.T], axis=1)
        tracking = np.linalg.norm(rec-cmd[:, 1:4], axis=1)
        row.update(tracking_rmse=np.sqrt(np.mean(tracking**2)), tracking_peak=tracking.max())
        row.update(reference(m, cmd))
    elif m["arrived"]:
        raise ValueError(f"Missing commands for a completed flight: {path}")
    else:
        # A flight with no executed commands still contributes to the denominator.
        for field in ("tracking_rmse", "tracking_peak", "reference_jerk", "command_window_jerk",
                      "switch_pos_max", "switch_vel_max", "switch_acc_mean", "switch_acc_max",
                      "active_s", "command_id_mismatch", "cmd_reconstruction_max"):
            row[field] = np.nan
    row.update(rates(od))
    row.update(cloud.geometry(od))
    row["map_inflation_m"] = m.get("map_inflation_m")
    row["protected_padding_m"] = m.get("protected_padding_m")
    row["clean_arrived"] = int(row["arrived"] and not (row["intersects"] or row["disk_samples"]))
    return row


MEANS = ("elapsed", "length", "min_distance", "peak_speed", "tracking_rmse", "terminal_error",
         "reference_jerk", "command_window_jerk", "switch_pos_max", "switch_vel_max",
         "switch_acc_mean", "switch_acc_max", "splines", "replans", "envelope_gap",
         "rate_integral", "rate_rms", "rate_peak")


def summaries(df):
    groups, pairs = [], []
    for scene in list(dict.fromkeys(df.scene))+["overall"]:
        part = df if scene == "overall" else df[df.scene == scene]
        for mode, g in part.groupby("mode"):
            arrivals = g[g.arrived == 1]
            r = dict(scene=scene, mode=mode, n=len(g), arrived=len(arrivals),
                     missed=len(g)-len(arrivals), clean_arrived=g.clean_arrived.sum(),
                     below_033=g.below_033.sum(), intersects=g.intersects.sum(),
                     worst_distance=g.min_distance.min(), worst_envelope_gap=g.envelope_gap.min(),
                     disk_runs=(g.disk_samples > 0).sum(), disk_samples=g.disk_samples.sum(),
                     events=g.smooth_calls.sum(), updated=g.updated.sum(), emergency=g.emergency.sum())
            for field in MEANS:
                r[field] = arrivals[field].mean()
                r[field+"_sd"] = arrivals[field].std()
            groups.append(r)

        base, guard = (part[part["mode"] == k].set_index("pair") for k in ("base", "guard"))
        shared = base.index.intersection(guard.index)
        a, b = base.loc[shared], guard.loc[shared]
        ok_a, ok_b = a.arrived == 1, b.arrived == 1
        both = ok_a & ok_b
        clean = (a.clean_arrived == 1) & (b.clean_arrived == 1)
        r = dict(scene=scene, paired=len(shared), both_arrived=both.sum(),
                 base_only=(ok_a & ~ok_b).sum(), guard_only=(~ok_a & ok_b).sum(),
                 neither=(~ok_a & ~ok_b).sum(), both_clean=clean.sum(),
                 unpaired=len(part)-2*len(shared))
        for key, field in (("time", "elapsed"), ("length", "length"), ("distance", "min_distance"),
                           ("envelope_gap", "envelope_gap"), ("tracking_rmse", "tracking_rmse")):
            r["delta_"+key] = (b.loc[both, field]-a.loc[both, field]).mean()
        for prefix, field, mask in [("", "reference_jerk", both),
                                    ("clean_", "reference_jerk", clean),
                                    ("rate_rms_", "rate_rms", both)]:
            valid = mask & (a[field] > 0) & b[field].notna()
            change = 100 * (1-b.loc[valid, field]/a.loc[valid, field])
            r[prefix+"change_pct"] = change.mean()
            r[prefix+"improved"] = (change > 0).sum()
            r[(prefix or "jerk_")+"pairs"] = len(change)
        pairs.append(r)
    return pd.DataFrame(groups), pd.DataFrame(pairs)


def recordings(folder, partial=False, single=None, maps=None):
    """Load each cloud once and verify paired inputs before comparison."""
    maps = maps or folder/"maps"
    jobs, keys = {}, {}
    paths = [single/"mission.json"] if single else sorted(folder.glob("*/mission.json"))
    for f in paths:
        m = json.loads(f.read_text(encoding="utf-8"))
        if m.get("capture") and not single:
            continue
        scene, mode, inputs = m["scene"], m["mode"], m["inputs"]
        if mode not in ("base", "guard") or scene == "overall":
            raise ValueError(f"Unexpected scene/mode in {f}")
        pair = f.parent.name.rsplit("_", 1)[0]
        if not single and not re.fullmatch(re.escape(scene)+r"_\d+_"+mode, f.parent.name):
            raise ValueError(f"Expected <scene>_<repeat>_{mode}: {f.parent}")
        names = (inputs.get("map", scene), scene)
        path = next((maps/(k+".npz") for k in names if (maps/(k+".npz")).is_file()), None)
        ready = all(any((f.parent/(key+suffix)).is_file() for suffix in (".csv.gz", ".csv"))
                    for key in ("odom", "cmd"))
        if not path or not ready:
            if partial:
                print("Pending:", f.parent.name)
                continue
            raise FileNotFoundError(f"Missing map, odometry or commands: {f}")
        key = (path, inputs["start"], inputs["goal"], m.get("timeout"))
        if pair in keys and keys[pair] != key:
            raise ValueError(f"Paired inputs differ: {pair}")
        keys[pair] = key
        jobs.setdefault(path, []).append((f.parent, pair, m))
    rows = []
    for path, files in jobs.items():
        with np.load(path, allow_pickle=False) as data:
            xyz = np.ascontiguousarray(data["xyz"])
        digest = sha256(xyz.tobytes()).hexdigest()
        cloud = CubeMap(xyz)
        for run, pair, meta in files:
            inputs = meta["inputs"]
            if (inputs.get("xyz_f32le_sha256", digest) != digest or
                    inputs.get("points", len(xyz)) != len(xyz)):
                raise ValueError(f"Map differs from recorded input: {run}")
            row = flight(run, meta, cloud)
            row.update(pair=pair, map_points=len(cloud.xyz))
            rows.append(row)
        del cloud, xyz
    if not rows:
        raise ValueError("No finished recordings")
    df = pd.DataFrame(rows).sort_values("run")
    if not (partial or single) and not df.groupby("pair")["mode"].apply(
            lambda vals: sorted(vals) == ["base", "guard"]).all():
        raise ValueError("Missing or duplicate run in a pair. Use --partial for a preview.")
    return df


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("folder", type=Path, nargs="?", help="root containing maps/ and recorded runs")
    ap.add_argument("--single", type=Path, help="check one run folder; infer root from its parent")
    ap.add_argument("--maps", type=Path, help="alternate map folder, e.g. results/complex/maps")
    ap.add_argument("--partial", action="store_true", help="allow incomplete pairs")
    ap.add_argument("--out", type=Path, help="output path; a preview writes only if --out is set")
    args = ap.parse_args()
    if not (args.folder or args.single):
        ap.error("Specify a recording root or --single RUN_DIR")
    folder = args.folder or args.single.parent
    df = recordings(folder, args.partial, args.single, args.maps)
    groups, pairs = summaries(df)
    if args.out or not (args.partial or args.single):
        out = args.out or folder
        out.mkdir(parents=True, exist_ok=True)
        for name, obj in (("flights", df), ("summary", groups), ("pairs", pairs)):
            obj.to_csv(out/(name+".csv"), index=False, float_format="%.12g")
    if args.single:
        print(df.T.to_string(header=False))
    else:
        cols = ["scene", "mode", "n", "arrived", "clean_arrived", "disk_runs", "worst_distance",
                "worst_envelope_gap", "elapsed", "tracking_rmse", "reference_jerk", "rate_rms"]
        print(groups[cols].round(5).to_string(index=False))
        print(pairs.round(5).to_string(index=False))


if __name__ == "__main__":
    main()
