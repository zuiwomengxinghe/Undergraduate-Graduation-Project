#!/usr/bin/env python3
"""Exploratory feedback and rotor-disk diagnostics on recorded SO(3) odometry.

Reference model in the pinned upstream tree:
uav_simulator/so3_quadrotor_simulator/src/dynamics/Quadrotor.cpp and
uav_simulator/so3_quadrotor_simulator/src/quadrotor_simulator_so3.cpp.
Tests a specified thin-disk geometry at recorded instants only.
"""
import argparse
import itertools
import json
from pathlib import Path

import numpy as np
import pandas as pd
from scipy.spatial.transform import Rotation

from flights import table

ARM = .26
RADIUS = .062
HUBS = ARM*np.array([[1., 0., 0.], [-1., 0., 0.], [0., 1., 0.], [0., -1., 0.]])
HUB_LABELS = ("+x", "-x", "+y", "-y")
EPS = 1.e-10


def rotation(odom):
    quaternion = odom[:, 7:11]
    assert np.max(np.abs(np.linalg.norm(quaternion, axis=1)-1)) < 1.e-6
    rot = Rotation.from_quat(quaternion)
    return rot.as_matrix() if hasattr(rot, "as_matrix") else rot.as_dcm()


def rates(odom):
    """Rate of change of the unit thrust direction, in inverse seconds."""
    t = odom[:, 0]
    omega = odom[:, 11:14]
    assert len(t) > 1 and omega.shape == (len(t), 3) and np.all(np.diff(t) > 0.)
    # R_dot e3 = R (omega cross e3). Rotation preserves vector norms.
    sq = np.sum(omega[:, :2]**2, axis=1)
    integral = np.dot(.5*(sq[:-1]+sq[1:]), np.diff(t))
    return dict(rate_integral=integral, rate_rms=np.sqrt(integral/(t[-1]-t[0])),
                rate_peak=np.sqrt(sq.max()))


def disk_radius_to_box(center, plane, box):
    """Distance in the rotor plane from a hub to the section of an AABB.

    A point on this plane has coordinates center + plane @ u. Its intersection
    with the box is A u <= b. The closest feasible point is the origin,
    a projection onto one of six supporting lines, or a feasible vertex.
    Return +inf if the section is empty.
    """
    A = np.vstack((plane, -plane))
    b = np.r_[box[3:]-center, center-box[:3]]
    if np.all(b >= -EPS):
        return 0.
    candidates = []
    for a, h in zip(A, b):
        n2 = a @ a
        if n2 > 1.e-24:
            candidates.append(a*(h/n2))
    for i, j in itertools.combinations(range(len(b)), 2):
        mat = A[[i, j]]
        if abs(np.linalg.det(mat)) > 1.e-12:
            candidates.append(np.linalg.solve(mat, b[[i, j]]))
    u = np.array(candidates)
    ok = (u @ A.T <= b+EPS).all(axis=1)
    return np.linalg.norm(u[ok], axis=1).min() if ok.any() else np.inf


def disk_check(odom, boxes, witnesses=None):
    r = rotation(odom)
    hubs = odom[:, None, 1:4] + (r @ HUBS.T).transpose(0, 2, 1)
    # The spherical envelope is a fast conservative screen, not a contact test.
    x = hubs[:, :, None, :]
    delta = x-np.clip(x, boxes[:, :3], boxes[:, 3:])
    gap = np.linalg.norm(delta, axis=3) - RADIUS
    i, j, k = np.unravel_index(gap.argmin(), gap.shape)
    hits = []
    candidates = np.argwhere(gap <= EPS)
    for t, rotor, obstacle in candidates:
        distance = disk_radius_to_box(hubs[t, rotor], r[t, :, :2], boxes[obstacle])
        if distance <= RADIUS + EPS:
            hits.append(int(t))
            if witnesses is not None:
                witnesses.append((int(t), int(rotor), int(obstacle)))
    samples = np.array(sorted(set(hits)), dtype=int)
    return dict(envelope_gap=gap[i, j, k], gap_t=odom[i, 0], rotor=HUB_LABELS[j],
                obstacle=int(k), candidate_tests=len(candidates), disk_samples=len(samples),
                first_hit_s=odom[samples[0], 0] if len(samples) else None,
                last_hit_s=odom[samples[-1], 0] if len(samples) else None)


def tests():
    plane = np.eye(3)[:, :2]
    center = np.zeros(3)
    for box, expected in [([-.1, -.1, -.1, .1, .1, .1], 0.),
                          ([.01, .01, .01, .02, .02, .02], np.inf),
                          ([.062, -.02, -.01, .07, .02, .01], .062),
                          ([.03, .04, -.01, .05, .06, .01], .05)]:
        d = disk_radius_to_box(center, plane, np.array(box))
        assert d == expected or abs(d-expected) < EPS
    tilted = np.array([[1.,0.], [0.,1.], [1.,0.]])/np.array([np.sqrt(2.),1.])
    d = disk_radius_to_box(center, tilted, np.array([0.,.03,.04,.10,.08,.12]))
    assert abs(d-np.sqrt(.03**2+2*.04**2)) < EPS
    dummy = np.zeros((4, 14))
    dummy[:, 0] = [0., .1, .3, .5]
    dummy[:, 10] = 1.
    dummy[:, 11:] = [3., 4., 12.]
    assert rates(dummy) == {"rate_integral":12.5, "rate_rms":5., "rate_peak":5.}
    for z, hits in [(0., 4), (.01, 0)]:
        result = disk_check(dummy, np.array([[.30, -.005, z, .31, .005, z+.01]]))
        assert result["candidate_tests"] == 4 and result["disk_samples"] == hits


def analyze(source, dest):
    records = []
    for path in sorted(source.glob("*/mission.json")):
        m = json.loads(path.read_text(encoding="utf-8"))
        if m["capture"]:
            continue
        odom = table(path.parent, "odom")
        assert np.isfinite(odom).all()
        run = path.parent.name
        row = dict(run=run, pair=run.rsplit("_", 1)[0], scene=m["scene"], mode=m["mode"])
        row.update(rates(odom))
        row.update(disk_check(odom, np.array(m["inputs"]["boxes"])))
        records.append(row)
    df = pd.DataFrame(records)
    assert df.groupby("pair")["mode"].apply(lambda x: sorted(x)==["base", "guard"]).all()
    dest.mkdir(exist_ok=True, parents=True)
    df.to_csv(dest/"attitude.csv", index=False, float_format="%.12g")
    summary = []
    for scene in list(dict.fromkeys(df.scene))+["overall"]:
        part = df[df.scene == scene] if scene != "overall" else df
        a, b = (part[part["mode"] == key].set_index("pair") for key in ("base","guard"))
        row = dict(scene=scene, n=len(a))
        for field in ("rate_integral","rate_rms","rate_peak"):
            change = 100*(1-b[field]/a[field])
            row.update({field+"_base": a[field].mean(), field+"_guard": b[field].mean(),
                        field+"_pct": change.mean(), field+"_improved": int((change > 0).sum())})
        for key, group in (("base", a), ("guard", b)):
            row[key+"_envelope_min"] = group.envelope_gap.min()
            row[key+"_disk_runs"] = int((group.disk_samples>0).sum())
        summary.append(row)
    stat = pd.DataFrame(summary)
    stat.to_csv(dest/"attitude_summary.csv", index=False, float_format="%.12g")
    print(stat[["scene","n","rate_rms_base","rate_rms_guard","rate_rms_pct","rate_rms_improved",
                "rate_peak_improved","base_disk_runs","guard_disk_runs"]].round(5).to_string(index=False))
    print(df[df.candidate_tests > 0].to_string(index=False))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()
    tests()
    analyze(args.folder, args.out or args.folder)
