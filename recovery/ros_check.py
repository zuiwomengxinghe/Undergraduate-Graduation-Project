#!/usr/bin/env python3
"""Exercise GridMap and UniformBspline against the paired offline recovery data."""
import argparse
import csv
import gzip
import io
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

import numpy as np

from run import ROOT, require, selected_plans
from runtime import master


def extract(source, archive):
    inputs = io.StringIO()
    body = (archive / "extra_trials.csv.gz").exists()
    for scene, reason, guard, final in selected_plans(source, archive, body):
        name = scene["id"]
        old = guard["controls"] if guard else ""
        print(name, reason, *scene["start"], *scene["goal"], *scene["velocity"],
              len(scene["boxes"]), *[p for b in scene["boxes"] for p in b],
              len(old.split())//3, old, final["h"], len(final["controls"].split())//3,
              final["controls"], file=inputs)
    return inputs.getvalue()


def check(binary, source, archive, out):
    dest = out / "grid.csv.gz"
    require(not dest.exists(), "Use a fresh destination")
    out.mkdir(exist_ok=True, parents=True)
    inputs = extract(source, archive)
    with TemporaryDirectory() as work:
        folder = Path(work)
        with master(folder):
            subprocess.run(["rosparam", "load", str(ROOT / "config/planner.yaml"), "/recovery_check"],
                           check=True, timeout=30)
            raw = folder / "grid.csv"
            subprocess.run([str(binary.resolve()), str(raw)], input=inputs.encode("ascii"),
                           check=True, timeout=300, cwd=folder)
        records = list(csv.DictReader(io.StringIO(raw.read_text(encoding="ascii"))))
        require(len(records) == len(inputs.splitlines()), "Incomplete cross-check")
        with gzip.GzipFile(str(dest), "wb", mtime=0) as f:
            f.write(raw.read_bytes())
    fresh = [r for r in records if r["mode"] != "keep"]
    print("GridMap and UniformBspline checks:", len(records), "including", len(fresh), "new splines.")
    for key in ("snapshot_us", "solve_us"):
        print(key, "median for one replay per request", np.median([float(r[key]) for r in fresh]))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    parser.add_argument("archive", type=Path)
    parser.add_argument("--source", type=Path)
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()
    src = args.source or (args.archive if (args.archive / "scenes.json").exists() else ROOT / "results/test")
    check(args.binary, src, args.archive, args.out or args.archive)
