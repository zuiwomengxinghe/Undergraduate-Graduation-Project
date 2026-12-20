#!/usr/bin/env python3
"""Replay two failure cases using complete clouds, separately from the ROS trials."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
from subprocess import run

import numpy as np
import pandas as pd

from complex_metrics import CubeMap
from metrics import cubic, path_length, sample
from retries import intervals

ROOT = Path(__file__).resolve().parents[1]
TURN = np.array([-1.,-1.,1.])
HIT = "perlin305_02_guard"
DELAYS = list(range(0,301,10))


def cloud(root, name):
    p = root/"complex/maps"
    meta = json.loads((p/(name+".json")).read_text())
    raw = np.ascontiguousarray(np.load(p/(name+".npz"))["xyz"],dtype="<f4")
    assert sha256(raw.tobytes()).hexdigest() == meta["xyz_f32le_sha256"]
    return meta,raw


def probe(binary, mode, name, root, states):
    meta,xyz = cloud(root,name)
    goal = np.array(meta["start"])*TURN
    header = " ".join(map(str,[len(xyz),*meta["size"],*goal]))+"\n"
    xyz[:,:2] *= -1
    text = "".join(" ".join(map(str,row))+"\n" for row in states)
    packet = header.encode()+xyz.tobytes()+text.encode()
    ret = run([binary,"--"+mode],input=packet,stdout=-1,check=True).stdout
    if mode.endswith("-mask"):
        return np.frombuffer(ret,dtype=np.uint8).reshape(np.rint(np.array(meta["size"])*10).astype(int))
    return [np.fromstring(s,sep=" ") for s in ret.decode().splitlines()]


def detour(root, binary, name, mode):
    meta,_ = cloud(root,name)
    state = [*list(np.array(meta["goal"])*TURN),0.,0.,0.]
    result, = probe(binary,"study-"+mode,name,root,[state])
    path = result[2:].reshape(-1,3)
    assert len(path) == result[1] and len(path)>1
    assert 0<result[0]<=900000
    mask = probe(binary,mode+"-mask",name,root,[])
    i = np.floor((path-[-20.,-20.,-.01])*10).astype(int)
    # As in RouteGrid, enclose each edge in the axis-aligned index prism.
    for a,b in zip(i[:-1],i[1:]):
        low,high = np.minimum(a,b),np.maximum(a,b)
        assert (low>=0).all() and (high<mask.shape).all()
        assert (high-low<=2).all()
        assert not mask[tuple(slice(x,y+1) for x,y in zip(low,high))].any()
    return dict(popped=int(result[0]), path=(path*TURN).tolist(),
                mask_sha256=sha256(mask.tobytes()).hexdigest())


def initial(root):
    m = json.loads((root/"envelope_reverse"/HIT/"mission.json").read_text())
    assert m["map_from_sim_yaw_deg"]==180 and not m["arrived"]
    k,alerts,new = next(intervals(m))
    assert k==3 and new is None and len(alerts)==38
    old = m["splines"][k-1]
    t0 = alerts[0]-old["t"]
    h = old["knots"][4]-old["knots"][3]
    dt = t0+np.asarray(DELAYS)*.001
    assert dt.min()>=0 and dt.max()<=h*(len(old["controls"])-3)
    p,v,a,_ = cubic(old["controls"],h,dt)
    return alerts[0], np.c_[p,v,a]


def regenerate(root, binary, states):
    res = {}
    for name in ("perlin127","perlin305"):
        res[name] = {k:detour(root,binary,name,k) for k in ("envelope","layers")}
    raw = probe(binary,"brake","perlin305",root,states*np.tile(TURN,3))
    assert len(raw)==len(states)
    out = []
    for delay,row in zip(DELAYS,raw):
        ctrl = row[2:].reshape(-1,3)*TURN
        assert len(ctrl)==row[1] and ((row[0]==.05 and len(ctrl)>=6) or (row[0]==0 and not len(ctrl)))
        out.append(dict(delay_ms=delay, h=row[0], controls=ctrl.tolist()))
    return dict(search=res,braking=out)


def review(root, out, binary):
    out.mkdir(parents=True,exist_ok=True)
    t0,states = initial(root)
    if binary:
        record = regenerate(root,binary,states)
        (out/"intervention.json").write_text(json.dumps(record,separators=(",",":"))+"\n")
    else:
        record = json.loads((root/"engineering/intervention.json").read_text())
    rows = []
    for scene in ("perlin127","perlin305"):
        meta,_ = cloud(root,scene)
        for mode in ("envelope","layers"):
            item = record["search"][scene][mode]
            path = np.array(item["path"])
            np.testing.assert_allclose(path[[0,-1]],[meta["goal"],meta["start"]],atol=1.e-9)
            d = np.abs(np.diff(path[1:-1],axis=0))
            assert ((d<1.e-8) | (abs(d-.2)<1.e-8)).all()
            rows.append(dict(scene=scene, mode=mode, nodes=len(path), popped=item["popped"],
                             length_m=path_length(path), low_y=path[:,1].min(), high_y=path[:,1].max(),
                             mask_sha256=item["mask_sha256"]))
    df = pd.DataFrame(rows)
    df.to_csv(out/"layer_search.csv",index=False,float_format="%.12g")
    print(df.drop(columns="mask_sha256").round(4).to_string(index=False))

    _,xyz = cloud(root,"perlin305")
    cubes = CubeMap(xyz)
    rows = []
    assert [b["delay_ms"] for b in record["braking"]]==DELAYS
    for state,recording in zip(states,record["braking"]):
        delay,h = recording["delay_ms"],recording["h"]
        q = np.array(recording["controls"])
        row = dict(delay_ms=delay, start_s=t0+.001*delay, feasible=int(len(q)>0),
                   speed_mps=np.linalg.norm(state[3:6]),acceleration_mps2=np.linalg.norm(state[6:]))
        if len(q):
            assert h==.05
            times,p,v,a,j = sample(q,h,max_dt=.0005)
            np.testing.assert_allclose(np.r_[p[0],v[0],a[0]],state,rtol=1.e-9,atol=1.e-9)
            np.testing.assert_allclose(np.r_[v[-1],a[-1]],0.,atol=1.e-9)
            bounds = [np.linalg.norm(np.diff(q,n=i,axis=0)/(h**i),axis=1).max() for i in (1,2,3)]
            assert (np.array(bounds) <= np.array([2.,3.,9.])*1.000002).all()
            gap = cubes.nearest(p)[0][0]
            lower = gap-bounds[0]*np.max(np.diff(times))/2.
            assert lower>.322
            row.update(duration_s=times[-1], distance_m=path_length(p),
                       stop_x=p[-1,0],stop_y=p[-1,1],stop_z=p[-1,2],
                       min_center_m=gap,lower_m=lower,
                       v_bound=bounds[0],a_bound=bounds[1],j_bound=bounds[2])
        else:
            assert h==0.
        rows.append(row)
    df = pd.DataFrame(rows)
    df.to_csv(out/"braking.csv",index=False,float_format="%.12g")
    print(df[df.delay_ms.isin([0,50,100,110,120,150])].round(5).to_string(index=False))


def interventions(root,out):
    """Check each online brake command over its actual active interval."""
    from flights import table
    from guidance import fields
    incidents={}
    for group in ("layers_reverse","layers"):
        folder=root/group
        n=0
        for file in sorted(folder.glob("*_guard/mission.json")):
            m=json.loads(file.read_text())
            src=[fields(x) for _,x in m["events"] if x.startswith("[route]")]
            assert len(src)==len(m["splines"])
            for i,e in enumerate(src):
                if e["src"]=="brake":
                    assert 0<i<len(src)-1 and int(e["id"])==i+1
                    incidents.setdefault(m["scene"],[]).append((group,file.parent,m,src,i))
                    n+=1
        if (folder/"guidance.csv").is_file():
            logs=pd.read_csv(folder/"guidance.csv").set_index("scene")
            assert n==logs.loc["overall","brake"]
    rows=[]
    for name,cases in sorted(incidents.items()):
        cmap=CubeMap(cloud(root,name)[1])
        for group,folder,m,src,i in cases:
            s=m["splines"][i]
            end=m["splines"][i+1]["t"]
            q=np.array(s["controls"])
            h=s["knots"][4]
            assert abs(h-.05)<1.e-9 and np.ptp(q[-3:],axis=0).max()<1.e-8
            v=cubic(q,h,[0.,end-s["t"]])[1]
            od=table(folder,"odom")
            cmd=table(folder,"cmd")
            sample=cmd[cmd[:,-1]==i+1,0]
            assert len(sample) and np.all(sample>=s["t"]-.001)
            track=od[(od[:,0]>=s["t"])&(od[:,0]<end)]
            dyn=cmap.geometry(track)
            rows.append(dict(group=group,run=folder.name,id=i+1,t=s["t"],prior=src[i-1]["src"],
                             followed_by=src[i+1]["src"],duration=h*(len(q)-3),active=end-s["t"],
                             first_cmd=sample[0],last_cmd=sample[-1],speed_in=np.linalg.norm(v[0]),
                             speed_out=np.linalg.norm(v[-1]),first_odom_speed=np.linalg.norm(track[0,4:7]),
                             last_odom_speed=np.linalg.norm(track[-1,4:7]),min_gap=dyn["envelope_gap"],
                             disk_samples=dyn["disk_samples"],us=src[i]["us"],arrived=int(m["arrived"])))
    if rows:
        df=pd.DataFrame(rows)
        df.to_csv(out/"brake_events.csv",index=False,float_format="%.12g")
        print(df[["group","run","id","t","active","followed_by","min_gap","disk_samples","arrived"]].round(4).to_string(index=False))


if __name__=="__main__":
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--root",type=Path,default=ROOT/"results")
    ap.add_argument("--out",type=Path)
    ap.add_argument("--probe",type=Path,help="recompute graph paths and control points with route_probe")
    args=ap.parse_args()
    review(args.root,args.out or args.root/"engineering",args.probe)
    interventions(args.root,args.out or args.root/"engineering")
