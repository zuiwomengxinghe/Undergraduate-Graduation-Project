#!/usr/bin/env python3
"""Replay periods in which a newly occupied cell led to an unsuccessful update."""
import argparse
import json
from pathlib import Path

import numpy as np
import pandas as pd

from complex_metrics import CubeMap
from flights import table
from guidance import fields
from metrics import cubic

ROOT = Path(__file__).resolve().parents[1]
GUIDED = ("complex_guide", "complex", "reverse", "terminal", "adaptive_reverse", "adaptive", "envelope_reverse", "envelope", "layers_reverse", "layers")


def intervals(mission):
    """One window per affected spline, including any intervening ordinary retries."""
    active = 0
    alerts = []
    for t, text in mission["events"]:
        if text.startswith("[route-wait]") and int(fields(text)["danger"]):
            assert active>0
            alerts.append(t)
        elif text.startswith("[route]"):
            new = int(fields(text)["id"])
            assert new == active+1
            if alerts:
                yield active, alerts, new
            active = new
            alerts = []
    if alerts:
        yield active, alerts, None


def measure(folder, m, cloud, k, alerts, new):
    flight = m["splines"]
    old = flight[k-1]
    t = alerts[0]
    assert old["traj_id"] == k and old["t"]<=t
    cmd = table(folder,"cmd")
    od = table(folder,"odom")
    end = float(m["elapsed"])
    changed = cmd[cmd[:,-1]>k]
    issued = flight[new-1]["t"] if new else end
    first = changed[0,0] if len(changed) else end
    assert t<=alerts[-1]<=issued and t<=first
    # Include the samples on both sides of the timestamp boundaries.
    lo = max(0, np.searchsorted(od[:,0],t,side="right")-1)
    hi = min(len(od),np.searchsorted(od[:,0],first)+1)
    assert hi>lo
    current = cloud.geometry(od[lo:hi])
    horizon = cloud.geometry(od[lo:min(len(od),np.searchsorted(od[:,0],first+.50)+1)])
    # Re-evaluate only the spline that was active at the first warning. This
    # diagnostic uses the full, archived cloud, not the onboard rolling map.
    q = np.array(old["controls"])
    h = old["knots"][4]-old["knots"][3]
    start = t-old["t"]
    stop = max(start,min(start+1.15,h*(len(q)-3)))
    times = np.linspace(start,stop,1+max(1,int(np.ceil((stop-start)/.001))))
    pos = cubic(q,h,times)[0]
    (gap,j,_),_ = cloud.nearest(pos)
    return dict(run=folder.name, active_id=k, notices=len(alerts), first_s=t,
                last_s=alerts[-1], new_id=new or 0, issued_s=issued if new else None,
                next_cmd_s=first if len(changed) else None,
                delay_s=first-t, duration_s=end, old_reference_gap_m=gap,
                old_min_after_s=times[j]-start, samples=hi-lo,
                center_m=current["min_distance"], envelope_m=current["envelope_gap"],
                hit_samples=current["disk_samples"], envelope_plus_500ms_m=horizon["envelope_gap"],
                hits_plus_500ms=horizon["disk_samples"])


def review(root, out):
    jobs = {}
    for batch in GUIDED:
        path = root/batch
        total = 0
        for f in sorted(path.glob("*_guard/mission.json")):
            m = json.loads(f.read_text())
            for k,alerts,new in intervals(m):
                total += len(alerts)
                jobs.setdefault(m["scene"],[]).append((batch,f.parent,m,k,alerts,new))
        expected = pd.read_csv(path/"guidance.csv").set_index("scene").at["overall","danger_waits"]
        assert total == expected,(batch,total,expected)
    rows = []
    for scene,group in sorted(jobs.items()):
        with np.load(root/"complex/maps"/(scene+".npz"),allow_pickle=False) as m:
            cloud = CubeMap(m["xyz"])
        for batch,folder,mission,k,alerts,new in group:
            rows.append(dict(batch=batch,**measure(folder,mission,cloud,k,alerts,new)))
    report = pd.DataFrame(rows)
    out.mkdir(exist_ok=True,parents=True)
    report.to_csv(out/"retries.csv",index=False,float_format="%.12g")
    if len(rows):
        print(report[["batch","run","active_id","notices","first_s","delay_s",
                      "center_m","envelope_m","hit_samples","envelope_plus_500ms_m"]].round(5).to_string(index=False))


if __name__=="__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root",type=Path,default=ROOT/"results")
    parser.add_argument("--out",type=Path)
    args=parser.parse_args()
    review(args.root,args.out or args.root/"engineering")
