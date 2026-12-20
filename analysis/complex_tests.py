#!/usr/bin/env python3
"""Regression checks for the offline point-cloud audit, using archived data only."""
import json
from pathlib import Path

import numpy as np
import pandas as pd

from attitude import disk_check, tests as attitude_tests
from complex_metrics import CubeMap, HALF, flight, summaries
from flights import flight as box_flight, table
from metrics import distance

ROOT = Path(__file__).resolve().parents[1]/"results"


def nearest_cases():
    # The closest center does not always identify the closest cube.
    m = CubeMap([[.08, 0., 0.], [.06, .06, 0.]])
    (d, _, k), _ = m.nearest(np.zeros((1, 3)))
    assert k == 1 and abs(d-np.sqrt(2.)*.01) < 1.e-12
    # The conservative sphere test must not count a disk separated in z.
    od = np.zeros((2, 14))
    od[:, 10] = 1.
    od[:, 0] = [0., .1]
    for z, hits in [(.06, 0), (.05, 2)]:
        info = CubeMap([[.35, 0., z]]).geometry(od)
        assert info["candidate_tests"] == 2 and info["disk_samples"] == hits


def compare_boxes():
    """Retile exact legacy cuboids as 10 cm cubes and compare both implementations."""
    rows = []
    for name in ("rise_06_base", "rise_06_guard", "slalom_03_base", "slalom_03_guard"):
        path = ROOT/"flights"/name
        m = json.loads((path/"mission.json").read_text(encoding="utf-8"))
        boxes = np.asarray(m["inputs"]["boxes"])
        cubes = []
        for box in boxes:
            axes = [(np.arange(round(x*10), round(y*10))+.5)/10 for x, y in zip(box[:3], box[3:])]
            cubes.append(np.stack(np.meshgrid(*axes, indexing="ij"), axis=-1).reshape(-1, 3))
        row = flight(path, m, CubeMap(np.vstack(cubes)))
        for key, value in box_flight(path).items():
            if isinstance(value, str):
                assert row[key] == value
            else:
                np.testing.assert_allclose(row[key], value, rtol=0., atol=1.e-11, err_msg=key)
        check = disk_check(table(path, "odom"), boxes)
        assert abs(row["envelope_gap"]-check["envelope_gap"]) < 1.e-11
        for key in ("disk_samples", "first_hit_s", "last_hit_s"):
            assert row[key] == check[key]
        rows.append(dict(row, pair=name.rsplit("_", 1)[0]))
    return pd.DataFrame(rows)


def denominators(df):
    # Exercise failure accounting on a private in-memory copy only.
    df = df.copy()
    df.loc[df.run == "slalom_03_guard", ["arrived", "clean_arrived"]] = 0
    g, p = summaries(df)
    all_guard = g[(g.scene == "overall") & (g["mode"] == "guard")].iloc[0]
    assert (all_guard.n, all_guard.arrived, all_guard.missed) == (2, 1, 1)
    overall = p[p.scene == "overall"].iloc[0]
    assert (overall.paired, overall.both_arrived, overall.jerk_pairs, overall.both_clean) == (2, 1, 1, 0)
    assert overall.base_only == 1 and overall.guard_only == 0
    assert np.isnan(p.loc[p.scene == "slalom", "change_pct"].iloc[0])


def stock_scene():
    """Cross-check the pinned Perlin scene without relying on a second KD-tree."""
    path = ROOT/"stock"
    od = table(path, "odom")
    od[:, 0] *= 1.e-9
    with np.load(path/"map.npz") as data:
        ijk = np.argwhere(np.unpackbits(data["bits"]).reshape(data["shape"]))
        xyz = ((ijk+data["origin_dm"])/10.).astype("<f4")
    cloud = CubeMap(xyz)
    saved = json.loads((path/"summary.json").read_text(encoding="utf-8"))
    assert len(xyz) == saved["cloud"]["points"]
    d = cloud.tree.query(od[:, 1:4])[0].min()
    assert abs(d-saved["flight"]["min_odom_to_cloud_m"]) < 1.e-10
    info = cloud.geometry(od)
    # Sorted xyz from argwhere allows range slicing on x. For each time
    # block, exhaustively test every cube in the block's expanded AABB.
    # 0.65 m covers arm + disk + half cube as well as the measured minima.
    x = cloud.xyz
    assert np.all(np.diff(x[:, 0]) >= 0)
    near, gap, hits, tested = np.inf, np.inf, 0, 0
    for start in range(0, len(od), 64):
        block = od[start:start+64]
        p = block[:, 1:4]
        lo, hi = p.min(axis=0)-.65, p.max(axis=0)+.65
        a, b = x[:, 0].searchsorted(lo[0]), x[:, 0].searchsorted(hi[0], side="right")
        part = x[a:b]
        part = part[((part >= lo) & (part <= hi)).all(axis=1)]
        if not len(part):
            continue
        boxes = np.column_stack([part-HALF, part+HALF])
        near = min(near, distance(p, boxes).min())
        stats = disk_check(block, boxes)
        gap = min(gap, stats["envelope_gap"])
        hits += stats["disk_samples"]
        tested += stats["candidate_tests"]
    assert near < .65-HALF and gap < .65-.26-.062-HALF
    np.testing.assert_allclose([near, gap], [info["min_distance"], info["envelope_gap"]], atol=1e-11)
    assert (hits, tested) == (info["disk_samples"], info["candidate_tests"])
    print("Stock scene: %d points, %.9f m center-to-cube, %.9f m envelope, %d hit samples" %
          (len(x), near, gap, hits))


if __name__ == "__main__":
    attitude_tests()
    nearest_cases()
    denominators(compare_boxes())
    stock_scene()
    print("Point-cloud geometry, reference metrics and failure counts agree.")
