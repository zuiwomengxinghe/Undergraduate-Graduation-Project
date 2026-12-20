#!/usr/bin/env python3
"""Diagnose terminal detours in two complete flight series.

The executable is used only offline. It sees every cube of the saved map and
the initial position/velocity/acceleration of each published reference. The
online planner, in contrast, receives just the incremental local clouds.
"""
import argparse
from hashlib import sha256
import json
from pathlib import Path
from subprocess import run

import numpy as np
import pandas as pd

from complex_metrics import CubeMap
from flights import table
from metrics import cubic, path_length, sample, segment_jerk

ROOT = Path(__file__).resolve().parents[1]
CFG = json.loads((ROOT/"config/protocol.json").read_text())["terminal"]


def records(root, batch, scene, mode):
    for k in range(1, CFG["repeats_per_scene_and_method"]+1):
        folder = root / batch / f"{scene}_{k:02d}_{mode}"
        yield folder, json.loads((folder/"mission.json").read_text())


def actual(root):
    rows = []
    for batch in ["complex", "terminal"]:
        for scene in CFG["scenes"]:
            for mode in ["base", "guard"]:
                for folder, m in records(root, batch, scene, mode):
                    od = table(folder, "odom")
                    d = np.linalg.norm(od[:,1:4]-m["inputs"]["goal"], axis=1)
                    finish = [t for t,s in m["events"] if s.startswith("[route]") and "src=finish " in s]
                    assert not finish or (batch == "terminal" and mode == "guard")
                    row = dict(batch=batch, scene=scene, run=folder.name, mode=mode,
                               arrived=int(m["arrived"]), elapsed=m["elapsed"],
                               uses=len(finish), first_s=finish[0] if finish else None)
                    for radius,label in [(3.8,"38"),(2.,"20")]:
                        where = np.flatnonzero(d <= radius)
                        if not len(where):
                            continue
                        i = where[0]
                        row.update({"enter_"+label:od[i,0], "time_"+label:m["elapsed"]-od[i,0],
                                    "path_"+label:path_length(od[i:,1:4]), "max_"+label:d[i:].max()})
                    rows.append(row)
    return pd.DataFrame(rows)


def states(root, scene):
    entries = []
    for folder, m in records(root, "complex", scene, "guard"):
        for s in m["splines"]:
            p,v,a,_ = cubic(s["controls"],s["knots"][4],[0.])
            state = np.concatenate((p[0],v[0],a[0]))
            d = np.linalg.norm(p[0]-m["inputs"]["goal"])
            lo,hi = CFG["approach_m"]
            if lo <= d <= hi:
                entries.append(dict(run=folder.name, id=s["traj_id"], t=s["t"], d=float(d),
                                    state=state.tolist()))
    return entries


def generate(binary, xyz, scene, entries):
    lines = [" ".join(map(str, x["state"])) for x in entries]
    header = [len(xyz), *scene["size"], *scene["goal"]]
    payload = (" ".join(map(str,header))+"\n").encode() + xyz.tobytes()
    output = run([binary], input=payload+("\n".join(lines)+"\n").encode(),
                 check=True, capture_output=True).stdout.decode().splitlines()
    assert len(output) == len(entries)
    for item, line in zip(entries, output):
        data = np.fromstring(line,sep=" ")
        if data[0] > 0:
            item.update(h=data[0], controls=data[1:].reshape(-1,3).tolist())
        else:
            assert line == "0"
    return entries


def independent(entries, test, cloud, goal):
    assert len(entries) == len(test)
    rows = []
    for entry, record in zip(entries,test):
        for k,v in entry.items():
            if k in ("state", "d"):
                np.testing.assert_allclose(record[k],v,rtol=1.e-10,atol=1.e-10)
            else:
                assert record[k] == v
        row = {k:v for k,v in entry.items() if k != "state"}
        row.update(feasible=int("controls" in record))
        if row["feasible"]:
            q,h = np.asarray(record["controls"]),record["h"]
            t,p,v,a,_ = sample(q,h,max_dt=.0005)
            np.testing.assert_allclose(np.r_[p[0],v[0],a[0]],entry["state"],rtol=0.,atol=1.e-8)
            np.testing.assert_allclose(np.r_[p[-1],v[-1],a[-1]],np.r_[goal,np.zeros(6)],atol=1.e-8)
            for derivative,key in enumerate("vaj",1):
                b = np.linalg.norm(np.diff(q,n=derivative,axis=0)/h**derivative,axis=1).max()
                assert b < CFG["guide_limits"][key] + 2.e-6
                row[key+"_bound"] = b
            (gap,_,_),_ = cloud.nearest(p)
            # Euclidean distance to the union of closed cubes is 1-Lipschitz.
            # The nearest sample is at most half a time step away. The speed
            # bound on the entire spline gives a separate continuous check.
            lower = gap - row["v_bound"]*np.diff(t).max()/2.
            assert lower >= CFG["clearance_m"]
            row.update(duration=t[-1], length=path_length(p), min_distance=gap,
                       gap_lower_bound=lower, jerk=segment_jerk(q,h))
        rows.append(row)
    return rows


def probe(root, out, binary):
    all_rows = []
    archive = {}
    if binary is None:
        archive = json.loads((root/"terminal/probe.json").read_text())
        assert set(archive) == set(CFG["scenes"])
    for name in CFG["scenes"]:
        scene = json.loads((root/f"complex/maps/{name}.json").read_text())
        xyz = np.asarray(np.load(root/f"complex/maps/{name}.npz")["xyz"],dtype="<f4",order="C")
        assert sha256(xyz.tobytes()).hexdigest() == scene["xyz_f32le_sha256"]
        entries = states(root,name)
        if binary is not None:
            archive[name] = generate(binary,xyz,scene,[item.copy() for item in entries])
        all_rows.extend(independent(entries,archive[name],CubeMap(xyz),scene["goal"]))
    if binary is not None:
        (out/"probe.json").write_text(json.dumps(archive,ensure_ascii=False,indent=2)+"\n")
    if not all_rows:
        pd.DataFrame(columns=["run","id","t","d","feasible"]).to_csv(out/"probe.csv",index=False)
        print("本轮没有落在短路径试算范围内的样条起始状态。")
        return
    evidence = pd.DataFrame(all_rows)
    evidence.to_csv(out/"probe.csv",index=False,float_format="%.12g")
    print(evidence.groupby("run").feasible.agg(["count","sum"]))
    print(evidence[evidence.feasible == 1].groupby("run").first().round(4).to_string())


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--root",type=Path,default=ROOT/"results")
    ap.add_argument("--out",type=Path)
    ap.add_argument("--probe",type=Path,help="regenerate the offline diagnostic with terminal_probe")
    ap.add_argument("--only-probe",action="store_true")
    args = ap.parse_args()
    out = args.out or args.root/"terminal"
    out.mkdir(parents=True,exist_ok=True)
    probe(args.root,out,args.probe)
    if not args.only_probe:
        data = actual(args.root)
        data.to_csv(out/"approach.csv",index=False,float_format="%.12g")
        fields = ["arrived","uses","time_38","time_20","max_20","path_20","elapsed"]
        print(data.groupby(["scene","mode","batch"])[[k for k in fields if k in data]].mean().round(4))
