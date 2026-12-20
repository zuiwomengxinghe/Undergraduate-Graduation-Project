#!/usr/bin/env python3
"""Reconstruct the tracking envelope, the rotor contact and the connected component test."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
from subprocess import run

import numpy as np
import pandas as pd
from scipy.ndimage import label

from attitude import ARM, RADIUS, HUBS, HUB_LABELS, rotation, disk_radius_to_box
from flights import table
from metrics import cubic

ROOT = Path(__file__).resolve().parents[1]
CONFIG = json.loads((ROOT/"config/protocol.json").read_text())
HORIZONTAL, VERTICAL = CONFIG["envelope_reverse"]["envelope_m"]


def errors(folder):
    """Interpolate odometry and the sine of inclination at command timestamps."""
    od = table(folder,"odom")
    cmd = table(folder,"cmd")
    follow = np.stack([np.interp(cmd[:,0],od[:,0],u) for u in od[:,1:4].T],axis=-1)
    offset = follow-cmd[:,1:4]
    sine = np.linalg.norm(rotation(od)[:,2,:2],axis=1)
    inc = np.interp(cmd[:,0],od[:,0],sine)
    return np.c_[np.linalg.norm(offset[:,:2],axis=1), np.abs(offset[:,2]),
                 np.abs(offset[:,2])+(ARM+RADIUS)*inc]


def calibration(root,out):
    frames = {}
    for folder in sorted((root/"complex").glob("*_guard")):
        frames.setdefault(folder.name.split("_")[0],[]).append(errors(folder))
    assert set(frames)==set(CONFIG["complex"]["scenes"])
    assert all(len(a)==CONFIG["complex"]["repeats_per_scene_and_method"] for a in frames.values())
    frames["overall"] = [a for rows in frames.values() for a in rows]
    rows=[]
    for scene,group in frames.items():
        a=np.vstack(group)
        for q in (.50,.90,.95,.975,.99,.995,.999,1.):
            h,v,total=np.quantile(a,q,axis=0)
            rows.append(dict(scene=scene,n=len(a),quantile=q,lateral=h,vertical=v,bound_z=total))
    df=pd.DataFrame(rows)
    df.to_csv(out/"offsets.csv",index=False,float_format="%.12g")
    whole=df[df.scene=="overall"].set_index("quantile")
    print(whole.round(6).to_string())
    selected=[ARM+RADIUS+np.ceil(100*whole.at[.99,"lateral"])/100,
              np.ceil(100*whole.at[1.,"bound_z"])/100]
    print("Measured design dimensions (m)",selected)
    return selected


def witness(root,out):
    """Use a common time and cube for the command, measured hub and rotor section."""
    folder=root/"adaptive_reverse"
    key="perlin127_03_guard"
    row=pd.read_csv(folder/"flights.csv").set_index("run").loc[key]
    path=folder/key
    m=json.loads((path/"mission.json").read_text())
    od=table(path,"odom")
    ix=int(np.argmin(abs(od[:,0]-row.gap_t)))
    sample=od[ix]
    t=sample[0]
    s=max((s for s in m["splines"] if s["t"]<=t),key=lambda s:s["t"])
    h=s["knots"][4]-s["knots"][3]
    p=cubic(s["controls"],h,[t-s["t"]])[0][0]
    rot=rotation(od[ix:ix+1])[0]
    rotor=HUB_LABELS.index(row.rotor)
    hub=sample[1:4]+rot@HUBS[rotor]
    with np.load(root/"complex/maps/perlin127.npz",allow_pickle=False) as table_map:
        cube=table_map["xyz"][int(row.obstacle)].astype(float)
    distance=lambda q:np.linalg.norm(np.maximum(0.,np.abs(q-cube)-.05))
    gap=distance(hub)-RADIUS
    disk=disk_radius_to_box(hub,rot[:,:2],np.r_[cube-.05,cube+.05])
    report=dict(run=key,t=t,id=s["traj_id"],rotor=row.rotor,cube_index=int(row.obstacle),
                reference_distance=distance(p),actual_distance=distance(sample[1:4]),
                envelope_gap=gap,disk_gap=disk-RADIUS,offset_y=sample[2]-p[1])
    for name,point in (("reference",p),("center",sample[1:4]),("hub",hub),("cube",cube)):
        for axis,value in zip("xyz",point):
            report[name+"_"+axis]=value
    assert abs(gap-row.envelope_gap)<1.e-7 and disk<RADIUS
    # Test whether the recorded command could be issued with the new envelope.
    lateral=np.linalg.norm(np.maximum(0.,np.abs(p[:2]-cube[:2])-.05))
    assert lateral<HORIZONTAL and abs(p[2]-cube[2])<.05+VERTICAL
    pd.DataFrame([report]).to_csv(out/"contact.csv",index=False,float_format="%.12g")
    print(key,round(t,6),"hub gap",round(gap,6),"disk gap",round(disk-RADIUS,6))
    # Counterfactual screening of all published references with the obstacle
    # fixed. Include the exact publication switch in the position grid.
    traces=[]
    for j,span in enumerate(m["splines"]):
        knots=span["knots"]
        dt=knots[4]-knots[3]
        duration=(len(span["controls"])-3)*dt
        end=m["splines"][j+1]["t"] if j+1<len(m["splines"]) else m["elapsed"]
        active=min(duration,end-span["t"])
        ts=np.unique(np.r_[np.linspace(0.,duration,1+int(np.ceil(duration/.001))),active])
        coords=cubic(span["controls"],dt,ts)[0]
        shift=np.maximum(np.abs(coords-cube)-.05,0.)
        dxy=np.linalg.norm(shift[:,:2],axis=1)
        d=np.linalg.norm(shift,axis=1)
        hit=(dxy<=HORIZONTAL) & (shift[:,2]<=VERTICAL)
        traces.append(dict(id=span["traj_id"],published=span["t"],duration=duration,active=active,
                           full_distance=d.min(),executed_distance=d[ts<=active].min(),
                           enters=int(hit.any()),first_offset=ts[hit][0] if hit.any() else None,
                           advance_s=row.first_hit_s-span["t"]))
    check=pd.DataFrame(traces)
    check.to_csv(out/"lookahead.csv",index=False,float_format="%.12g")
    print(check[check.enters==1].round(5).to_string(index=False))


def grids(root,out,binary):
    """Independent six-neighbor flood fill on all cells output by the C++ rasterizer."""
    records=[]
    for scene in CONFIG["complex"]["scenes"]:
        meta=json.loads((root/f"complex/maps/{scene}.json").read_text())
        for reverse in (0,1):
            xyz=np.ascontiguousarray(np.load(root/f"complex/maps/{scene}.npz")["xyz"],dtype="<f4")
            assert sha256(xyz.tobytes()).hexdigest()==meta["xyz_f32le_sha256"]
            origin=np.r_[-.5*np.array(meta["size"][:2]),-.01]
            dims=tuple(np.rint(np.array(meta["size"])*10).astype(int))
            start,goal=map(np.array,[meta["start"],meta["goal"]])
            if reverse:
                xyz[:,:2]*=-1.
                start,goal=goal*[-1.,-1.,1.],start*[-1.,-1.,1.]
            header=" ".join(map(str,[len(xyz),*meta["size"],*goal]))+"\n"
            data=run([binary,"--envelope-mask"],input=header.encode()+xyz.tobytes(),stdout=-1,check=True).stdout
            mask=np.frombuffer(data,dtype=np.uint8).reshape(dims)
            assert mask.max()==1
            areas,count=label(mask==0)
            cell=lambda p:tuple(np.floor((p-origin)*10.).astype(int))
            src,dst=areas[cell(start)],areas[cell(goal)]
            connected=bool(src>0 and src==dst)
            records.append(dict(scene=scene,reverse=reverse,free=int((mask==0).sum()),
                                components=count,connected=int(connected),
                                goal_component=int((areas==dst).sum()) if dst else 0,
                                bytes_sha256=sha256(data).hexdigest()))
    df=pd.DataFrame(records)
    df.to_csv(out/"envelope_maps.csv",index=False)
    print(f"Connected {df.connected.sum()} / {len(df)}")
    assert df.connected.all()


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--root",type=Path,default=ROOT/"results")
    ap.add_argument("--out",type=Path)
    ap.add_argument("--probe",type=Path,help="also test connectivity using the built route_probe")
    args=ap.parse_args()
    out=args.out or args.root/"engineering"
    out.mkdir(parents=True,exist_ok=True)
    sizes=calibration(args.root,out)
    if args.root.resolve()==ROOT/"results":
        np.testing.assert_allclose(sizes,[HORIZONTAL,VERTICAL],atol=1.e-10)
        assert CONFIG["envelope"]["envelope_m"]==[HORIZONTAL,VERTICAL]
    witness(args.root,out)
    if args.probe:
        grids(args.root,out,args.probe)


if __name__=="__main__":
    main()
