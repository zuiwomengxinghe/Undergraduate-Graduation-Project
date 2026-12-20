#!/usr/bin/env python3
"""Alternate the order of the two controllers; never treat technical retries as new samples."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import time
from runtime import ROOT


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("dest", type=Path)
    parser.add_argument("--repeats", type=int)
    variant = parser.add_mutually_exclusive_group()
    variant.add_argument("--supplement", action="store_true",
                         help="repeat the comparison with the larger guard padding")
    variant.add_argument("--footprint", action="store_true",
                         help="use arm length plus propeller radius for both point-cloud maps")
    args = parser.parse_args()
    settings = json.loads((ROOT/"config/protocol.json").read_text())
    cfg = settings["closed_loop"]
    inflation = settings["footprint"]["inflation_m"] if args.footprint else None
    count = args.repeats or cfg["repeats_per_scene_and_method"]
    for i in range(count):
        for j, scene in enumerate(cfg["scenes"]):
            order = ("base", "guard") if (i+j) % 2 == 0 else ("guard", "base")
            for mode in order:
                folder = args.dest.resolve()/f"{scene}_{i+1:02d}_{mode}"
                pad = settings["supplementary_closed_loop_padding_m"] if args.supplement and mode=="guard" else None
                extra = ["--pad", str(pad)] if pad is not None else []
                if inflation is not None:
                    extra += ["--inflation", str(inflation)]
                if (folder/"mission.json").is_file():
                    item = json.loads((folder/"mission.json").read_text())
                    assert (item["scene"], item["mode"], item["capture"]) == (scene, mode, False)
                    assert item.get("protected_padding_m") == pad, "Separate default and supplemental runs"
                    assert item.get("map_inflation_m") == inflation, "Separate map inflation runs"
                    assert item["splines"] and (folder/"cmd.csv").exists() and (folder/"odom.csv").exists()
                    print(f"Already recorded {folder.name}", flush=True)
                    continue
                print(time.strftime("%H:%M:%S"), folder.name, flush=True)
                subprocess.run(["bash", str(ROOT/"scripts/run.sh"), "flight", scene, mode, str(folder),
                                "--timeout", str(cfg["timeout_s"]), *extra], check=True, timeout=100,
                               env={**os.environ, "PYTHONUNBUFFERED": "1"})


if __name__ == "__main__":
    main()
