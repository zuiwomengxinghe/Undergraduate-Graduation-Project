#!/usr/bin/env python3
"""Independent numerical cross-check of sampled minima of static cubic splines.

For every spline/box pair, roots at the six box faces partition the time axis.
On each open subinterval the squared distance is polynomial. Evaluate endpoints
and real stationary points. This is floating-point root finding, not a proof.
Only broad-phase pruning uses a bound; no change to online planning is made.
"""
import argparse
import csv
import gzip
import json
from pathlib import Path

import numpy as np
import pandas as pd
from numpy.polynomial import polynomial as pol
from scipy.interpolate import PPoly


def inside_roots(c, left=0., right=1.):
    roots = pol.polyroots(c)
    return [float(z.real) for z in roots
            if abs(z.imag) <= 1.e-7 and left < z.real < right]


def power_basis(q):
    """Normalized spans, ascending power coefficients, one column per axis."""
    t = np.arange(-3, len(q)+1, dtype=float)
    return np.stack([PPoly.from_spline((t, v, 3)).c[::-1, 3:-3].T for v in q.T], axis=2)


def span_min(poly, lo, hi):
    times = [0., 1.]
    for axis in range(3):
        for boundary in (lo[axis], hi[axis]):
            row = poly[:, axis].copy()
            row[0] -= boundary
            times.extend(inside_roots(row))
    times = sorted(set(times))
    candidates = list(times)
    for left, right in zip(times, times[1:]):
        x = pol.polyval((left+right)/2., poly)
        offsets = np.zeros(7)
        for i in range(3):
            if lo[i] <= x[i] <= hi[i]:
                continue
            c = poly[:, i].copy()
            c[0] -= lo[i] if x[i] < lo[i] else hi[i]
            offsets += np.convolve(c, c)
        candidates.extend(inside_roots(pol.polyder(offsets), left, right))
        if not np.any(offsets):
            candidates.append((left+right)/2.)
    pts = pol.polyval(np.asarray(candidates), poly).T
    d = np.linalg.norm(np.maximum(0., np.maximum(lo-pts, pts-hi)), axis=1)
    best = np.argmin(d)
    return float(d[best]), float(candidates[best])


def closest(q, boxes):
    polys = power_basis(q)
    mins, maxs = boxes[:, :3], boxes[:, 3:]
    # A span cannot leave the AABB of its four B-spline controls. Compute
    # a lower bound for all span/box pairs, then visit in bound order.
    supports = np.stack([q[i:i+len(polys)] for i in range(4)])
    bottom = np.min(supports, axis=0)[:, None, :]
    top = np.max(supports, axis=0)[:, None, :]
    lower = np.linalg.norm(np.maximum(0., np.maximum(mins-top, bottom-maxs)), axis=2)
    result = (np.inf, 0., -1)
    for flat in np.argsort(lower, axis=None):
        i, b = np.unravel_index(flat, lower.shape)
        if lower[i, b] > result[0]+1.e-9:
            break
        dist, u = span_min(polys[i], mins[b], maxs[b])
        if dist < result[0]:
            result = (dist, float(i)+u, int(b))
        if dist == 0.:
            break
    return result


def tests():
    # A point, face crossing, grazing stationary minimum, and a closest corner.
    box = np.array([[0.,0.,0.,1.,1.,1.]])
    for q, expected in [
        (np.tile([2.,3.,3.], (4,1)), 3.),
        (np.array([[t,.5,.5] for t in [-10.,-4.,2.,8.]]), 0.),
        (np.array([[x,1.+(x-.5)**2-1/3.+.237,.5] for x in [-1.,0.,1.,2.]]), .237),
        (np.array([[x,2.-x,-1.] for x in [-1.,0.,1.,2.]]),1.)]:
        assert abs(closest(q, box)[0]-expected) < 1.e-9
    # Double-check with an independent nearest-neighbor grid on random splines.
    rng = np.random.RandomState(464)
    from scipy.interpolate import BSpline
    for _ in range(20):
        q = rng.uniform(-1, 1, (9,3))+[1.6,1.4,.5]
        times = np.linspace(0., len(q)-3, 30001)
        x = BSpline(np.arange(-3,len(q)+1), q, 3)(times)
        d = np.linalg.norm(x-np.clip(x,0.,1.), axis=1).min()
        value = closest(q, box)[0]
        assert -1.e-9 <= d-value <= max(np.linalg.norm(np.diff(q,axis=0),axis=1))*1.e-4+1.e-9


def check(folder, dest):
    tests()
    scenes = {r["id"]: r for r in json.loads((folder/"scenes.json").read_text())}
    metrics = pd.read_csv(folder/"metrics.csv").set_index(["id","mode"])
    output = []
    with gzip.open(folder/"measurements.csv.gz", "rt") as f:
        for row in csv.DictReader(f):
            if row["rep"] != "0" or not row["controls"] or row["mode"] not in ("base","guard"):
                continue
            key, mode = row["id"], row["mode"]
            q = np.fromstring(row["controls"], sep=" ").reshape(-1,3)
            boxes = np.asarray(scenes[key]["boxes"])
            d, knot, idx = closest(q, boxes)
            sample = metrics.loc[key,mode]
            error = sample["min_distance"]-d
            assert -1.e-9 < error <= sample["distance_error_bound"] + 1.e-9, (key, mode, error)
            out = dict(id=key, mode=mode, valid=int(sample["valid"]), box=idx,
                       time_s=knot*float(row["h"]), distance_m=d, sample_overestimate_m=error)
            if not out["valid"]:
                # Aligned static scenario only. The discrete grid pads by [2,2,1] cells.
                expanded = boxes+[-.2,-.2,-.1,.2,.2,.1]
                out["expanded_gap_m"] = closest(q, expanded)[0]
            output.append(out)
    records = pd.DataFrame(output)
    dest.mkdir(parents=True, exist_ok=True)
    records.to_csv(dest/"clearance_audit.csv", index=False, float_format="%.12g")
    ok = records[records.valid==1]
    x,y = [ok[ok["mode"]==m].set_index("id").distance_m for m in ("base","guard")]
    print("数值求根复核的有效对数",len(x),"低于 0.33 m", (x<.33).sum(), (y<.33).sum(),
          "新增", ((x>=.33)&(y<.33)).sum())
    print("均值",x.mean(),y.mean(),"最大损失",(x-y).max(),"大于 5 cm",((x-y)>.05).sum())
    print("有效对的最大采样高估值 (m)", ok.sample_overestimate_m.max())
    miss = records[(records.valid==0)&(records["mode"]=="base")]
    if len(miss):
        print("未获几何证书",len(miss),"与膨胀盒数值距离 <= 1e-8 m",
              (miss.expanded_gap_m <= 1.e-8).sum())
        if (miss.expanded_gap_m > 1.e-8).any():
            print(miss.loc[miss.expanded_gap_m > 1.e-8, ["id","expanded_gap_m"]].to_string(index=False))


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("folder", type=Path)
    ap.add_argument("--out", type=Path)
    args = ap.parse_args()
    check(args.folder,args.out or args.folder)
