#!/usr/bin/env python3
"""Repeat archived upstream-cloud flights serially, in the specified pair order."""
import argparse
import json
from pathlib import Path
from subprocess import run

from runtime import ROOT


def schedule(cfg):
    for i in range(cfg["repeats_per_scene_and_method"]):
        for j, scene in enumerate(cfg["scenes"]):
            modes = ("base", "guard")
            if cfg["alternating"] and (i+j) % 2:
                modes = modes[::-1]
            for mode in modes:
                yield f"{scene}_{i+1:02d}_{mode}", scene, mode


def check(m, scene, mode, cfg, maps):
    guided = cfg["guided"] and mode == "guard"
    expected = "local-cloud-bend" if cfg.get("bend") else "local-cloud"
    if cfg.get("adaptive"):
        expected = "local-cloud-adaptive"
    if cfg.get("terminal"):
        expected = "local-cloud-terminal"
    if cfg.get("envelope_m"):
        expected = "local-cloud-envelope"
    if cfg.get("layer_height_m"):
        expected = "local-cloud-layers"
    reference = json.loads((maps/(scene+".json")).read_text())
    if cfg.get("reverse"):
        reference["start"], reference["goal"] = reference["goal"], reference["start"]
    if not (m["scene"] == scene and m["mode"] == mode and not m["capture"] and
            m.get("map_from_sim_yaw_deg",0) == (180 if cfg.get("reverse") else 0) and
            m["timeout"] == cfg["timeout_s"] and m.get("map_inflation_m") == cfg["inflation_m"] and
            m.get("guidance") == (expected if guided else None) and
            m.get("envelope_m") == (cfg.get("envelope_m") if guided else None) and
            m.get("layer_height_m") == (cfg.get("layer_height_m") if guided else None) and
            m.get("braking") == (cfg.get("braking") if guided else None) and
            m.get("protected_padding_m") == (cfg["guard_padding_m"] if guided and m["splines"] else None)
            and m["inputs"] == reference):
        raise ValueError("Settings differ for " + scene + "/" + mode)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("folder", type=Path, help="use a separate location, e.g. ~/study/complex")
    groups = ap.add_mutually_exclusive_group()
    groups.add_argument("--guide", action="store_true", help="run six maps before the turn improvement")
    groups.add_argument("--pilot", action="store_true", help="run just the four smoothing-only pairs")
    groups.add_argument("--adaptive", action="store_true", help="try a second resolution on two noise maps")
    groups.add_argument("--adaptive-reverse", action="store_true", help="test the second resolution in reverse")
    groups.add_argument("--envelope", action="store_true", help="tracking envelope on eight maps")
    groups.add_argument("--envelope-reverse", action="store_true", help="tracking envelope in reverse")
    groups.add_argument("--layers", action="store_true", help="test the layered envelope on eight maps")
    groups.add_argument("--layers-reverse", action="store_true", help="test the layered envelope in reverse")
    groups.add_argument("--terminal", action="store_true", help="repeat two maps with terminal shortcut checks")
    groups.add_argument("--reverse", action="store_true", help="test the eight flights with exchanged endpoints")
    ap.add_argument("--resume", action="store_true", help="keep and validate already recorded missions")
    args = ap.parse_args()
    group = "complex_pilot" if args.pilot else ("complex_guide" if args.guide else "complex")
    if args.reverse:
        group = "reverse"
    if args.adaptive or args.adaptive_reverse:
        group = "adaptive_reverse" if args.adaptive_reverse else "adaptive"
    if args.terminal:
        group = "terminal"
    if args.envelope or args.envelope_reverse:
        group = "envelope_reverse" if args.envelope_reverse else "envelope"
    if args.layers or args.layers_reverse:
        group = "layers_reverse" if args.layers_reverse else "layers"
    cfg = json.loads((ROOT/"config/protocol.json").read_text())[group]
    maps = ROOT/"results/complex/maps"
    dest = args.folder.resolve()
    if dest == ROOT or ROOT in dest.parents:
        ap.error("Write the recordings outside the archive.")
    order = list(schedule(cfg))
    for i, (flight, scene, mode) in enumerate(order, 1):
        output = dest/flight
        saved = output/"mission.json"
        print(f"[{i:02d}/{len(order)}] {flight}", flush=True)
        if not (args.resume and saved.exists()):
            options = ["--inflation", str(cfg["inflation_m"]), "--timeout", str(cfg["timeout_s"])]
            if cfg.get("reverse"):
                options.append("--reverse")
            if mode == "guard" and cfg["guided"]:
                options += ["--guided", "--pad", str(cfg["guard_padding_m"])]
                if cfg.get("bend"):
                    options.append("--bend")
                if cfg.get("adaptive"):
                    options.append("--adaptive")
                if cfg.get("terminal"):
                    options.append("--terminal")
                if cfg.get("envelope_m"):
                    options.append("--envelope")
                if cfg.get("layer_height_m"):
                    options.append("--layered")
            run(["bash", ROOT/"scripts/run.sh", "flight", scene, mode, output, *options],
                cwd=ROOT, check=True)
        check(json.loads(saved.read_text()), scene, mode, cfg, maps)
    run(["python3", ROOT/"analysis/complex_metrics.py", dest, "--maps", maps], cwd=ROOT, check=True)
    if cfg["guided"]:
        run(["python3", ROOT/"analysis/guidance.py", dest], cwd=ROOT, check=True)
        run(["python3", ROOT/"analysis/robustness.py", dest], cwd=ROOT, check=True)


if __name__ == "__main__":
    main()
