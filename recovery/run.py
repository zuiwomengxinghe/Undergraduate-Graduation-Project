#!/usr/bin/env python3
"""Replay an existing upstream batch or collect a separate 500-case validation batch."""
import argparse
import csv
import gzip
import io
import json
from pathlib import Path
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))


def require(condition, detail):
    if not condition:
        raise ValueError(str(detail))


def rows(path):
    with gzip.open(path, "rt", newline="", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            require(None not in r and None not in r.values(), path)
            yield r


def split_rows(source):
    """Use the existing base eligibility rule. Preserve the first guard record verbatim."""
    scenes = json.loads((source / "scenes.json").read_text(encoding="utf-8"))
    first = {}
    for r in rows(source / "measurements.csv.gz"):
        if r["rep"] == "0" and r["mode"] in ("base", "guard"):
            key = r["id"], r["mode"]
            require(key not in first, key)
            first[key] = r
    for scene in scenes:
        name = scene["id"]
        base = first.pop((name, "base"))
        guard = first.pop((name, "guard"), None)
        if base["status"] == "planner_failed":
            require(guard is None and not base["controls"], name)
            reason = "no_plan"
        else:
            require(guard and guard["controls"] and base["status"] == "planned", name)
            q = np.fromstring(base["controls"], sep=" ").reshape(-1, 3)
            start = (q[0]+4*q[1]+q[2])/6.
            end = (q[-1]+4*q[-2]+q[-3])/6.
            if float(base["band"]) < 0:
                reason = "uncertified"
            elif max(np.linalg.norm(start-scene["start"]), np.linalg.norm(end-scene["goal"])) >= .20:
                reason = "endpoint"
            else:
                require(float(guard["band"]) >= float(base["band"]), name)
                reason = "keep"
        yield scene, reason, base, guard
    require(not first, "Orphan measurements")


def selected_plans(source, archive, body=False):
    """Yield scene, trigger, original guard and selected row. No duplicate curves on disk."""
    saved = {r["id"]: r for r in rows(archive / "trials.csv.gz") if r["rep"] == "0"}
    if body:
        for r in rows(archive / "extra_trials.csv.gz"):
            if r["rep"] == "0":
                require(r["id"] not in saved, r["id"])
                saved[r["id"]] = r
    for scene, reason, _, guard in split_rows(source):
        name = scene["id"]
        if reason == "keep" and name in saved and body:
            reason = "near_body"
        require((name in saved) == (reason != "keep"), name)
        final = saved.pop(name, guard)
        require(final and final["controls"], name)
        yield scene, reason, guard, final
    require(not saved, "Orphan plans")


def collect(out, repeats):
    """Use the unmodified EGO benchmark, fixed configuration and a private ROS master."""
    import benchmark
    import generate_cases
    require(not (out / "measurements.csv.gz").exists(), "Use a fresh output directory")
    generate_cases.SETS["holdout"] = (2001, 100)
    with TemporaryDirectory(dir=out.parent) as folder:
        folder = Path(folder)
        benchmark.execute(argparse.Namespace(split="holdout", folder=folder, repeats=repeats))
        for name in ("scenes.json", "measurements.csv.gz"):
            shutil.copyfile(folder / name, out / name)
        with (folder / "planner.log").open("rb") as f, gzip.open(out / "planner.txt.gz", "wb") as g:
            shutil.copyfileobj(f, g)


def screen(binary, source, out, repeats):
    """The optional body-envelope policy only needs to screen retained outputs."""
    inputs = io.StringIO()
    kept = set()
    for scene, reason, _, guard in split_rows(source):
        if reason != "keep":
            continue
        kept.add(scene["id"])
        q = guard["controls"]
        print(scene["id"], len(q.split())//3, len(scene["boxes"]), q,
              *[p for box in scene["boxes"] for p in box], file=inputs)
    result = subprocess.run([str(binary.resolve()), str(repeats)], check=True,
                            input=inputs.getvalue().encode("ascii"), stdout=subprocess.PIPE)
    records = list(csv.DictReader(io.StringIO(result.stdout.decode("ascii"))))
    require(len(records) == len(kept)*repeats and {r["id"] for r in records} == kept, "Screening set")
    with gzip.GzipFile(str(out / "checks.csv.gz"), "wb", mtime=0) as f:
        f.write(result.stdout)
    return {r["id"] for r in records if r["solid_clear"] == "0"}


def replay(binary, source, out, repeats, extra=None):
    inputs = io.StringIO()
    count = 0
    for scene, reason, _, _ in split_rows(source):
        selected = (reason != "keep") if extra is None else (scene["id"] in extra)
        if not selected:
            continue
        print(scene["id"], *scene["start"], *scene["goal"], *scene["velocity"],
              len(scene["boxes"]), *[p for box in scene["boxes"] for p in box], file=inputs)
        count += 1
    result = subprocess.run([str(binary.resolve()), str(repeats)], check=True,
                            input=inputs.getvalue().encode("ascii"), stdout=subprocess.PIPE)
    records = list(csv.DictReader(io.StringIO(result.stdout.decode("ascii"))))
    require(len(records) == count*repeats, "Incomplete recovery output")
    name = "trials.csv.gz" if extra is None else "extra_trials.csv.gz"
    with gzip.GzipFile(str(out / name), "wb", mtime=0) as f:
        f.write(result.stdout)
    recovered = sum(r["rep"] == "0" and r["status"] == "recovered" for r in records)
    print(f"Recovery returned certified splines for {recovered}/{count} requests, {repeats} timing runs each.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--repeats", type=int, default=7)
    parser.add_argument("--clearance", type=Path, help="Optional clearance_bench executable")
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--source", type=Path, default=ROOT / "results/test")
    group.add_argument("--new-seeds", action="store_true", help="Run EGO for new seeds 2001 to 2100")
    args = parser.parse_args()
    require(args.repeats >= 1 and args.binary.is_file(), "Check repetitions and executable")
    require(not (args.out / "trials.csv.gz").exists(), "Use a fresh output directory")
    args.out.mkdir(parents=True, exist_ok=True)
    if args.new_seeds:
        collect(args.out, args.repeats)
    src = args.out if args.new_seeds else args.source
    replay(args.binary, src, args.out, args.repeats)
    if args.clearance:
        extra = screen(args.clearance, src, args.out, args.repeats)
        replay(args.binary, src, args.out, args.repeats, extra)
