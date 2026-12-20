#!/usr/bin/env python3
"""Retain native RViz source evidence and telemetry separately from the measured flights."""
import argparse
from hashlib import sha256
import gzip
import json
from pathlib import Path
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "analysis"))
from flights import table, reference
import numpy as np

TARGET = ROOT/"results/captures"
# Each pair contains the baseline and improved recordings, in that order.
KINDS = {"slalom": ("slalom", [2,4,6,8], True),
         "forest_stills": ("forest320", [3,9,14,19], False),
         "forest_movie": ("forest320", [], True)}


def capture(kind, roots):
    scene, timestamps, movie = KINDS[kind]
    for mode, src in zip(("base","guard"), roots):
        m = json.loads((src/"mission.json").read_text())
        if not (m["capture"] and m["scene"] == scene and m["mode"] == mode):
            raise ValueError("Unexpected flight identity")
        path = TARGET/(kind+"_"+mode)
        path.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(src/"mission.json", path/"mission.json")
        for name in ["odom.csv","cmd.csv"]:
            with gzip.GzipFile(str(path/(name+".gz")), "wb", mtime=0) as dest:
                dest.write((src/name).read_bytes())
        images = {}
        for second in timestamps:
            file = f"rviz-{second:02d}.png"
            prefix = "rviz_" if scene == "slalom" else "rviz_forest320_"
            name = prefix + f"{mode}_{second:02d}.png"
            data = (src/file).read_bytes()
            if (ROOT/"results/figures"/name).read_bytes() != data:
                raise ValueError("Still image differs: "+name)
            images[name] = sha256(data).hexdigest()
        meta = dict(scene=scene, mode=mode, stills=images)
        if movie:
            film = src/"rviz.mp4"
            show = subprocess.check_output(["ffprobe","-v","error","-select_streams","v:0",
                "-show_entries","stream=width,height,nb_frames,avg_frame_rate,duration,codec_name",
                "-of","json",str(film)])
            meta["rviz"] = json.loads(show)["streams"][0]
            meta["source_sha256"] = sha256(film.read_bytes()).hexdigest()
        (path/"media.json").write_text(json.dumps(meta,indent=2)+"\n")
        print(path.name, m["elapsed"], "s", meta.get("rviz",{}).get("nb_frames","still images"))


def verify():
    for kind, (scene, times, movie) in KINDS.items():
        inputs = None
        for mode in ("base","guard"):
            path = TARGET/(kind+"_"+mode)
            m = json.loads((path/"mission.json").read_text())
            media = json.loads((path/"media.json").read_text())
            assert m["capture"] and m["scene"] == media["scene"] == scene
            assert m["mode"] == media["mode"] == mode
            assert inputs is None or m["inputs"] == inputs
            inputs = m["inputs"]
            if scene == "forest320":
                assert inputs == json.loads((ROOT/"results/complex/maps/forest320.json").read_text())
                assert m.get("guidance") == ("local-cloud-bend" if mode == "guard" else None)
            od = table(path,"odom")
            cmd = table(path,"cmd")
            assert reference(m,cmd)["cmd_reconstruction_max"] < 1e-6
            assert abs(od[-1,0]-m["elapsed"]) < 1e-6
            goal = np.array(inputs["goal"])
            tail = od[od[:,0] > od[-1,0]-.50]
            assert m["arrived"] and np.max(np.linalg.norm(tail[:,1:4]-goal,axis=1)) < .2
            assert np.max(np.linalg.norm(tail[:,4:7],axis=1)) < .15
            assert len(media["stills"]) == len(times)
            for name, digest in media["stills"].items():
                assert sha256((ROOT/"results/figures"/name).read_bytes()).hexdigest() == digest
            if movie:
                v = media["rviz"]
                assert [v["width"],v["height"],v["codec_name"]] == [1600,900,"h264"]
                assert int(v["nb_frames"]) > 0 and abs(float(v["duration"])-m["elapsed"]) < 3.
                assert len(media["source_sha256"]) == 64
    print("三组独立 RViz 录屏与截图的飞行记录、指令和抵达状态通过复核。")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--check", action="store_true")
    ap.add_argument("--pair", choices=KINDS)
    ap.add_argument("--runs", type=Path, nargs=2, metavar=("BASE", "GUARD"))
    args = ap.parse_args()
    if args.check:
        verify()
    elif args.pair and args.runs:
        capture(args.pair,args.runs)
    else:
        ap.error("Use --check or --pair with --runs BASE GUARD")
