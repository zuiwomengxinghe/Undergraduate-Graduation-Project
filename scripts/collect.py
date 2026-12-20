#!/usr/bin/env python3
"""Export immutable numeric records without ROS machine paths, launch copies or desktop data."""
import argparse
import gzip
import json
import re
import shutil
from pathlib import Path

ESCAPE = re.compile(r"\x1b\[[0-9;]*m")


def compressed(path, data):
    with gzip.GzipFile(str(path), mode="wb", mtime=0) as f:
        f.write(data)


def local(src, dest):
    dest.mkdir(exist_ok=True, parents=True)
    for name in ("scenes.json", "measurements.csv.gz", "metrics.csv", "attempts.csv", "summary.csv",
                 "clearance_audit.csv"):
        shutil.copyfile(src/name, dest/name)
    log = ESCAPE.sub("", (src/"planner.log").read_text(errors="replace"))
    compressed(dest/"planner.txt.gz", log.encode())


def flights(src, dest, complex_maps=False):
    for f in sorted(src.glob("*/mission.json")):
        mission = json.loads(f.read_text())
        if mission["capture"]:
            continue
        out = dest/f.parent.name
        out.mkdir(exist_ok=True, parents=True)
        shutil.copyfile(f, out/f.name)
        for name in ("odom.csv", "cmd.csv"):
            compressed(out/(name+".gz"), (f.parent/name).read_bytes())
        log = ESCAPE.sub("", (f.parent/"simulation.log").read_text(errors="replace"))
        # stdout from roslaunch contains private host names. Keep planner lines only.
        markers = ("[FSM]", "[rebo replan]", "start:", "goal:", "iter(+1)=",
                   "first_optimize_step_success", "final_plan_success", "total time:",
                   "Need to reallocate time.", "[INFO] [smooth]", "[WARN] Suddenly",
                   "[SAFETY]", "[TRIG]", "[STATE]", "This refined trajectory hits",
                   "[INFO] [route]", "[INFO] [resolution]", "[INFO] [route-wait]", "[WARN] [route-wait]")
        lines = [line for line in log.splitlines() if line.startswith(markers)]
        compressed(out/"planner.txt.gz", ("\n".join(lines)+"\n").encode())
    tables = ["flights.csv", "summary.csv", "pairs.csv"]
    if not complex_maps:
        tables.extend(["attitude.csv", "attitude_summary.csv"])
    if complex_maps and (src/"guidance.csv").is_file():
        tables.extend(["guidance.csv", "paired_detail.csv", "motion.csv", "robustness.csv"])
    for name in tables:
        shutil.copyfile(src/name, dest/name)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("kind", choices=("local", "flights", "complex"))
    ap.add_argument("input", type=Path)
    ap.add_argument("output", type=Path)
    args = ap.parse_args()
    if args.kind=="local":
        local(args.input, args.output)
    else:
        flights(args.input, args.output, args.kind=="complex")
