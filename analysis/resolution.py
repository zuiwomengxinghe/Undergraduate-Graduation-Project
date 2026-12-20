#!/usr/bin/env python3
"""Check search decisions with identical archived states, then inspect the online ROS logs."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
from subprocess import run

import numpy as np
import pandas as pd

from guidance import fields
from metrics import cubic, path_length

ROOT = Path(__file__).resolve().parents[1]
PROTOCOL = json.loads((ROOT/"config/protocol.json").read_text())
TURN = np.array([-1.,-1.,1.])
LIMITS = PROTOCOL["adaptive_reverse"]["compare_limits"]


def selected(d,c,f):
    test = d<=LIMITS["radius"] and c>=LIMITS["ratio"]*d and c>=d+LIMITS["excess"]
    return test, test and 0.<f<=LIMITS["accept_ratio"]*c


def observations(m):
    out = []
    for s in m["splines"]:
        p,v,_,_ = cubic(s["controls"],s["knots"][4],[0.])
        if np.linalg.norm(p[0]-m["inputs"]["goal"])<=LIMITS["radius"]:
            out.append(dict(t=s["t"], id=s["traj_id"], p=p[0].tolist(), v=v[0].tolist()))
    return out


def probe(root, binary, out):
    """Two complete-map searches from each recorded reference state in the critical flight."""
    m = json.loads((root/"reverse/perlin127_01_guard/mission.json").read_text())
    assert m["map_from_sim_yaw_deg"]==180
    scene = m["inputs"]
    goal = np.array(scene["goal"])
    states = observations(m)
    if binary:
        # The point cloud and states are rotated into the same coordinate system
        # that was used by the ROS nodes. Save the paths in archived map axes.
        xyz = np.ascontiguousarray(np.load(root/"complex/maps/perlin127.npz")["xyz"],dtype="<f4")
        assert sha256(xyz.tobytes()).hexdigest()==scene["xyz_f32le_sha256"]
        xyz[:,:2] *= -1
        txt = [" ".join(map(str,[*(s["p"]*TURN),*(s["v"]*TURN)])) for s in states]
        header = " ".join(map(str,[len(xyz),*scene["size"],*(goal*TURN)]))+"\n"
        data = header.encode()+xyz.tobytes()+("\n".join(txt)+"\n").encode()
        lines = run([binary],input=data,stdout=-1,check=True).stdout.decode().splitlines()
        assert len(lines)==3*len(states)
        result = []
        for j,s in enumerate(states):
            test,change = map(int,lines[3*j].split())
            item = dict(s,tested=test,changed=change)
            for i,name in enumerate(["coarse","fine"],1):
                values = np.fromstring(lines[3*j+i],sep=" ")
                path = values[1:].reshape(-1,3)*TURN
                assert values[0]==len(path)
                item[name] = path.tolist()
            result.append(item)
        (out/"resolution.json").write_text(json.dumps(result,separators=(",",":"))+"\n")
    else:
        result = json.loads((root/"engineering/resolution.json").read_text())
    assert len(states)==len(result)
    rows = []
    for s,item in zip(states,result):
        assert s["id"]==item["id"] and s["t"]==item["t"]
        for k in ("p","v"):
            np.testing.assert_allclose(s[k],item[k],rtol=1.e-10,atol=1.e-10)
        row = dict(id=s["id"],t=s["t"],distance=np.linalg.norm(s["p"]-goal),
                   tested=item["tested"],changed=item["changed"])
        for name,step in (("coarse",.2),("fine",.1)):
            path = np.array(item[name])
            row[name] = 0.
            if not len(path):
                continue
            np.testing.assert_allclose(path[0],s["p"],atol=1.e-9)
            np.testing.assert_allclose(path[-1],goal,atol=1.e-9)
            # End transitions start/end at the exact state rather than at a cell center.
            inner = np.abs(np.diff(path[1:-1],axis=0))
            assert np.all((inner<1.e-7) | (np.abs(inner-step)<1.e-7))
            row[name] = path_length(path)
            row[name+"_backtrack_x"] = max(path[:,0])-path[0,0]
        assert selected(row["distance"],row["coarse"],row["fine"]) == (item["tested"],item["changed"])
        rows.append(row)
    if not rows:
        pd.DataFrame(columns=["id","t","distance","tested","changed","coarse","fine"]).to_csv(
            out/"resolution.csv", index=False)
        print("本轮轨迹没有进入近目标试算范围。")
        return
    df = pd.DataFrame(rows)
    df.to_csv(out/"resolution.csv",index=False,float_format="%.12g")
    print(f"离线试算 {len(df)} 次，触发 {df.tested.sum()} 次，采用细搜索 {df.changed.sum()} 次。")
    print(df[df.id.isin([36,37,38])].round(5).to_string(index=False))


def verify_choices(root, out):
    all_rows = []
    for batch in ("adaptive_reverse","adaptive","envelope_reverse","envelope","layers_reverse","layers"):
        assert PROTOCOL[batch]["compare_limits"]==LIMITS
        for f in sorted((root/batch).glob("*_guard/mission.json")):
            m = json.loads(f.read_text())
            assert m["guidance"]==("local-cloud-layers" if PROTOCOL[batch].get("layer_height_m")
                                     else "local-cloud-envelope" if PROTOCOL[batch].get("envelope_m")
                                     else "local-cloud-adaptive")
            pending = None
            for t,text in m["events"]:
                if text.startswith("[resolution]"):
                    assert pending is None
                    a = fields(text)
                    d,c,v = [float(a[key]) for key in ("distance","coarse","fine")]
                    assert 0.<d<=LIMITS["radius"]+1.e-7 and c>0. and v>=0.
                    test,swap = selected(d,c,v)
                    assert test and swap == bool(int(a["changed"]))
                    pending = dict(batch=batch, run=f.parent.name, t=t, distance=d, coarse=c, fine=v,
                                   changed=int(swap), saving=c-v if swap else 0.)
                elif pending and text.startswith(("[route]", "[route-wait]")):
                    plan = fields(text)
                    pending.update(issued=plan.get("id",0),src=plan.get("src","wait"),us=plan["us"])
                    all_rows.append(pending)
                    pending = None
            assert pending is None, f
    if not all_rows:
        pd.DataFrame(columns=["batch","run","t","distance","coarse","fine","changed","saving","issued","src","us"]).to_csv(
            out/"decisions.csv", index=False)
        print("本轮没有触发变步长比较。")
        return
    df = pd.DataFrame(all_rows)
    df.to_csv(out/"decisions.csv",index=False,float_format="%.12g")
    print(df.groupby(["batch","run"]).changed.agg(["count","sum"]))


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--root",type=Path,default=ROOT/"results")
    ap.add_argument("--out",type=Path)
    ap.add_argument("--probe",type=Path,help="regenerate the archived graph paths with route_probe")
    ap.add_argument("--only-probe",action="store_true")
    args = ap.parse_args()
    out = args.out or args.root/"engineering"
    out.mkdir(parents=True,exist_ok=True)
    probe(args.root,args.probe,out)
    if not args.only_probe:
        verify_choices(args.root,out)
