#!/usr/bin/env python3
"""Run fixed-map trials with the genuine upstream EGOPlannerManager."""
import argparse
import csv
import gzip
from pathlib import Path
import shutil
import subprocess

from generate_cases import generate, SETS, FAMILIES
from runtime import master, ROOT, BIN


def execute(args):
    dest = args.folder.resolve()
    if (dest/"measurements.csv.gz").exists():
        raise SystemExit("Result exists. Supply a new output folder.")
    generate(args.split, dest)
    with master(dest):
        subprocess.run(["rosparam", "load", str(ROOT/"config/planner.yaml"), "/ego_benchmark"],
                       check=True, timeout=30)
        executable = str(BIN/"ego_benchmark")
        with (dest/"planner.log").open("w") as log:
            subprocess.run([executable, str(dest/"input.txt"), str(dest/"measurements.csv"),
                            str(args.repeats), args.split], stdout=log, stderr=subprocess.STDOUT,
                           check=True, timeout=900)
    with (dest/"measurements.csv").open() as f:
        data = csv.DictReader(f)
        records = [row for row in data if row["mode"] == "base"]
    assert all(None not in row and None not in row.values() for row in records)
    assert len(records) == args.repeats * len(FAMILIES) * SETS[args.split][1]
    with (dest/"measurements.csv").open("rb") as f, gzip.open(dest/"measurements.csv.gz", "wb") as g:
        shutil.copyfileobj(f, g)
    print(f"{len(records)} upstream calls. {sum(r['status']=='planner_failed' for r in records)} failures.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("split", choices=SETS)
    parser.add_argument("folder", type=Path)
    parser.add_argument("--repeats", type=int, default=7)
    execute(parser.parse_args())
