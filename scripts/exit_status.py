#!/usr/bin/env python3
"""Extract non-identifying teardown outcomes from a WSL ROS recording folder.

Run on the same host and in the same time zone as roslaunch. Uncompressed
per-process logs are deliberately excluded from the published recordings.
"""
import argparse
import csv
from datetime import datetime
import json
from pathlib import Path
import re

EXIT = re.compile(r"process\[([\w-]+)\]: SIGINT killed with return value (-?\d+)")
SENT = re.compile(r"(\d{4}-\d\d-\d\d \d\d:\d\d:\d\d,\d{3}): \[pcl_render_node-\d+\] sending SIGINT")


def extract(path):
    meta = json.loads(path.read_text(encoding="utf-8"))
    if meta.get("capture"):
        return
    folder = path.parent
    text = (folder/"simulation.log").read_text(errors="replace")
    codes = {}
    sent = None
    for log in (folder/"roslog/latest").glob("roslaunch*.log"):
        s = log.read_text(errors="replace")
        for node, value in EXIT.findall(s):
            codes[re.sub(r"-\d+$", "", node)] = int(value)
        stamp = SENT.search(s)
        if stamp:
            sent = datetime.strptime(stamp.group(1), "%Y-%m-%d %H:%M:%S,%f").timestamp()
    if sent is None or "pcl_render_node" not in codes:
        raise ValueError(f"Missing renderer exit information in {folder}")
    end = meta["start_ns"]*1.e-9 + meta["elapsed"]
    return dict(run=folder.name, arrived=int(meta["arrived"]),
                wait_before_shutdown=int(0 <= text.rfind("from EXEC_TRAJ to WAIT_TARGET") <
                                         text.find("killing on exit")),
                sigint_after_last_odom_s=round(sent-end, 6),
                saved_before_sigint=int(sent >= path.stat().st_mtime),
                lock_error_after_sigint=int(0 <= text.find("killing on exit") <
                                            text.find("boost::lock_error")),
                pcl_exit=codes.pop("pcl_render_node"), other_exit_codes=len(codes),
                other_nonzero=sum(v != 0 for v in codes.values()))


def export(folder, output):
    records = [extract(path) for path in sorted(folder.glob("*/mission.json"))]
    records = [row for row in records if row]
    if not records:
        raise ValueError("No formal flight logs")
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, list(records[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(records)
    print(len(records), "flights,", sum(r["pcl_exit"] != 0 for r in records), "nonzero renderer exits")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("folder", type=Path)
    ap.add_argument("output", type=Path)
    args = ap.parse_args()
    export(args.folder, args.output)
