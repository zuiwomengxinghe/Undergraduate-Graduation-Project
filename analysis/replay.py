#!/usr/bin/env python3
"""Construct the comparison film from archived runs. No synthetic trajectories."""
import argparse
import gzip
import io
import json
from pathlib import Path

import numpy as np
import pandas as pd

from figures import ROOT, NAMES, FLIGHTS, data, track, controls


def recovery_profile(root, scenes):
    task = "forest_1031"
    base = root/"recovery/test"
    archive = pd.read_csv(base/"trials.csv.gz")
    entry = archive[(archive.id == task) & (archive.rep == 0)].iloc[0]
    cases = pd.read_csv(base/"cases.csv").set_index("id")
    r = cases.loc[task]
    assert r.reason == "no_plan" and r.status == "recovered"
    from metrics import sample
    arr = np.column_stack(sample(controls(entry), float(entry.h), .005))
    path = "profiles/"+task+"_recovery.csv.gz"
    text = io.StringIO()
    np.savetxt(text,arr,fmt="%.12g",delimiter=",",comments="",
               header="t,x,y,z,vx,vy,vz,ax,ay,az,jx,jy,jz")
    with gzip.GzipFile(str(root/path),mode="wb",mtime=0) as file:
        file.write(text.getvalue().encode("ascii"))
    groups = []
    for k,title in [("test","正式集"),("holdout","新种子")]:
        stats = pd.read_csv(root/"recovery"/k/"summary.csv").set_index("group")
        group = stats.loc["all"]
        groups.append(dict(title=title,n=int(group.requested),valid=int(group["valid"]),
                           kept=int(group.kept),full_min=float(stats.loc["clearance_policy","min_clearance_m"])))
    a,b = groups
    assert a["valid"] == b["valid"] == a["n"] == b["n"] == 500
    n = a["n"]+b["n"]-a["kept"]-b["kept"]
    return dict(id=task,path=path,dt=float(entry.h),gap=float(r.clearance_m),groups=groups,
                guide=np.fromstring(entry.guide,sep=" ").reshape(-1,3).tolist(),
                caption=f"两组合计补齐 {n} 项。启用机身净空筛选后，全部 1 000 条轨迹的最小中心净距均达到 0.33 m。",
                **subset(scenes[task]))


def dense_entry(root,group,scene,title,index=1,speed=1.65,method="点云引导与转弯拟合"):
    folder = root/group
    pair = f"{scene}_{index:02d}"
    ids = [f"{pair}_{k}" for k in ("base","guard")]
    runs = pd.read_csv(folder/"flights.csv").set_index("run")
    a,b = (runs.loc[k] for k in ids)
    left,right = (json.loads((folder/k/"mission.json").read_text()) for k in ids)
    assert left["inputs"] == right["inputs"] and left["scene"] == right["scene"] == scene
    assert not left["capture"] and not right["capture"]
    info = left["inputs"]
    if group == "complex_guide":
        assert a.arrived == 0 and b.clean_arrived == 1
        used = left["splines"][-1]["t"]
        note = (f"原版在 {used:.2f} s 发布末条轨迹，试验结束时距目标 {a.terminal_error:.2f} m。"
                f"短程引导版在 {b.elapsed:.2f} s 抵达。")
    elif group == "terminal":
        end = right["splines"][-1]
        assert a.arrived == 0 and b.clean_arrived == 1
        assert any("src=finish" in msg for _,msg in right["events"])
        note = (f"改进版在 {end['t']:.2f} s 接入终点短路径，{b.elapsed:.2f} s 抵达。"
                f"原版记录到 {int(a.emergency)} 次紧急停止警告，至时限仍距目标 {a.terminal_error:.2f} m。")
    elif a.arrived and b.arrived:
        note = (f"位置跟踪均方根误差    原版 {100*a.tracking_rmse:.2f} cm"
                f"    /    改进版 {100*b.tracking_rmse:.2f} cm。"
                f"  参考轨迹分段积分    {a.reference_jerk:.1f} → {b.reference_jerk:.1f} m²/s⁵。")
    else:
        note = f"终点误差    原版 {a.terminal_error:.2f} m    /    改进版 {b.terminal_error:.2f} m。"
    return dict(name=f"{title}    /    第 {index} 对",method=method,speed=speed,
                cloud=f"complex/maps/{scene}.npz",start=info["start"],goal=info["goal"],
                baseline=f"{group}/{ids[0]}/odom.csv.gz",improved=f"{group}/{ids[1]}/odom.csv.gz",
                arrival=[bool(a.arrived),bool(b.arrived)],note=note)


def approach_entry(root):
    scene,run,index = "perlin305","perlin305_03_guard",43
    reference = pd.read_csv(root/"terminal/probe.csv")
    r = reference[(reference.run == run)&(reference.id == index)].iloc[0]
    assert r.feasible
    mission = json.loads((root/"complex"/run/"mission.json").read_text())
    return dict(scene=scene,run=run,id=index,cloud="complex/maps/perlin305.npz",
                actual=f"complex/{run}/odom.csv.gz",probe="terminal/probe.json",
                goal=mission["inputs"]["goal"],length=float(r.length),min_distance=float(r.min_distance),
                caption=f"在第 {index} 次规划时，距目标还有 {r.d:.2f} m。沿初速方向提前转弯，可以缩短最后一段路线。")


def brake_entry(root):
    run="perlin305_01_guard"
    folder=root/"layers_reverse"
    m=json.loads((folder/run/"mission.json").read_text())
    events=[dict(s.split("=",1) for s in line.split()[1:]) for _,line in m["events"]
            if line.startswith("[route]")]
    key=next(int(e["id"]) for e in events if e["src"]=="brake")
    assert m["guidance"]=="local-cloud-layers" and m["map_from_sim_yaw_deg"]==180
    assert m["arrived"] and not m["capture"] and key==5 and events[key]["src"]=="ego"
    begin=m["splines"][key-1]["t"]
    end=m["splines"][key]["t"]
    path="layers_reverse/"+run
    return dict(cloud="complex/maps/perlin305.npz",actual=path+"/odom.csv.gz",
                cmd=path+"/cmd.csv.gz",run=run,id=key,begin=begin,end=end,
                elapsed=m["elapsed"],source=path+"/mission.json")


def cloud_results(root):
    folder = root/"complex"
    summary = pd.read_csv(folder/"summary.csv")
    overall = summary[summary.scene == "overall"].set_index("mode")
    base, guard = (overall.loc[mode] for mode in ["base","guard"])
    agg = pd.read_csv(folder/"pairs.csv").set_index("scene").loc["overall"]
    n, pairs = int(base.n), int(agg.both_arrived)
    assert n == guard.n == agg.paired
    rows = []
    for caption,key in (("达到终点","arrived"),("抵达且通过几何检查","clean_arrived")):
        a,b = int(base[key]),int(guard[key])
        rows.append([caption, f"{a} / {n}", f"{b} / {n}", f"{b-a:+d}" if a != b else "0"])
    # Time, tracking and integral must share an identical paired population.
    df = pd.read_csv(folder/"flights.csv")
    both = df.groupby("pair").arrived.sum()
    df = df[df.pair.isin(both[both==2].index)]
    assert len(df)==pairs*2
    for caption,metric,c in [("平均抵达时间  (s)","elapsed",1.),
                             ("位置跟踪均方根误差  (cm)","tracking_rmse",100.),
                             ("参考轨迹分段 J 均值  (m²/s⁵)","reference_jerk",1.)]:
        a,b = [df[df["mode"]==m][metric].mean()*c for m in ("base","guard")]
        rows.append([caption,f"{a:.2f}",f"{b:.2f}",f"{b-a:+.2f}"])
    scope = (f"4 张三维噪声地图，4 张随机柱环地图。每张飞行 4 对，共 {n} 对，使用相同的起终点与点云。"
             if pairs==n else f"8 张地图，每张飞行 4 对。前两行统计全部 {n} 对，后三行统计双方均抵达的 {pairs} 对。")
    return dict(title="复杂点云    /    八图对照",method="点云引导与转弯拟合",rows=rows,
                scope=scope,
                conclusion=f"对每次飞行的有效参考区间积分，再逐对计算相对变化。分段积分平均降低 {agg.change_pct:.2f}%。",
                detail=f"按里程计记录的姿态检查四个桨盘。原版有 {int(base.disk_runs)} 次飞行出现相交样点，改进版为 {int(guard.disk_runs)} 次。")


def subset(scene):
    return {k: scene[k] for k in ("start", "goal", "boxes")}


def make_replay(root):
    a, b, delta, choices, scenes, raw = data(root)
    stat = pd.read_csv(root/"test/summary.csv").set_index("group").loc["overall"]
    fly = pd.read_csv(root/"flights/summary.csv")
    logged = pd.read_csv(root/"flights/flights.csv").set_index("run")
    base, improved = (fly[(fly.scene == "overall") & (fly["mode"] == mode)].iloc[0]
                      for mode in ["base", "guard"])
    paired = pd.read_csv(root/"flights/pairs.csv").set_index("scene").loc["overall"]
    assert int(base.n) == int(improved.n) == paired.paired and len(a) == int(stat["valid"])
    local_n = len(pd.read_csv(root/"test/attempts.csv"))
    entries = []
    for case, name in FLIGHTS.items():
        source = []
        for mode in ["base", "guard"]:
            p = root/"flights"/f"{case}_01_{mode}"
            info = json.loads((p/"mission.json").read_text(encoding="utf-8"))
            assert info["scene"] == case and info["mode"] == mode and not info["capture"]
            source.append(info["inputs"])
        assert source[0] == source[1]
        left, right = (logged.loc[f"{case}_01_{m}"] for m in ("base", "guard"))
        ratio = 100.*(1.-right.reference_jerk/left.reference_jerk)
        notes = {
            "slalom": f"以目标发布时间对齐。本对参考轨迹的分段积分降低 {ratio:.1f}%。",
            "passage": (f"本对最小中心净距从 {left.min_distance:.3f} m 变为 "
                        f"{right.min_distance:.3f} m，留意第二道门附近的轨迹。"),
            "rise": (f"两侧最小中心净距分别为 {left.min_distance:.3f} m 和 "
                     f"{right.min_distance:.3f} m。")}
        entries.append(dict(name=name+"    /    第 1 对", kind="ros",
                            baseline=f"flights/{case}_01_base/odom.csv.gz",
                            improved=f"flights/{case}_01_guard/odom.csv.gz",
                            origin="goal", note=notes[case], speed=1., **subset(source[0])))
    (root/"profiles").mkdir(exist_ok=True)
    for family in ("pillar", "vertical"):
        task = choices[family]
        assert a.at[task, "time"] == b.at[task, "time"]
        paths = []
        for mode in ["base", "guard"]:
            arr = np.column_stack(track(raw, task, mode, dt=.005))
            out = f"profiles/{task}_{mode}.csv.gz"
            stream = io.StringIO()
            np.savetxt(stream, arr, fmt="%.12g", delimiter=",", comments="",
                       header="t,x,y,z,vx,vy,vz,ax,ay,az,jx,jy,jz")
            with gzip.GzipFile(str(root/out), mode="wb", mtime=0) as file:
                file.write(stream.getvalue().encode("ascii"))
            paths.append(out)
        entries.append(dict(name=NAMES[family]+"    /    "+task.split("_")[1],
                            kind="local", baseline=paths[0], improved=paths[1],
                            dt=float(raw[task, "base"]["h"]), speed=.65,
                            vertical=(family == "vertical"),
                            jerk_cost=[float(raw[task, m]["jerk"]) for m in ("base", "guard")],
                            note="选取降幅最接近本类中位数的任务，固定时长与端点状态。",
                            **subset(scenes[task])))
    movies = [[f"figures/rviz_{mode}_{i:02d}.png" for i in [2, 4, 6, 8]]
              for mode in ["base", "guard"]]
    for name in sum(movies, []):
        if not (root/name).is_file():
            raise FileNotFoundError(root/name)
    count = int(stat["valid"])
    demo = dict(baseline=controls(raw[choices["pillar"],"base"]).tolist(),
                improved=controls(raw[choices["pillar"],"guard"]).tolist())
    rescue = recovery_profile(root,scenes)
    rows = [
        ["等时平滑的合格输入",f"{count} / {local_n}",f"{int(stat.kept_valid)} / {local_n}","保持"],
        ["局部轨迹 J 均值  (m²/s⁵)",f"{stat.jerk_base:.2f}",f"{stat.jerk_new:.2f}",f"{stat.jerk_diff:+.2f}"],
        ["典型场景抵达次数", f"{int(base.arrived)} / {int(base.n)}",
         f"{int(improved.arrived)} / {int(improved.n)}", f"{int(improved.arrived-base.arrived):d}"],
        ["参考轨迹分段 J 均值  (m²/s⁵)", f"{base.reference_jerk:.2f}",
         f"{improved.reference_jerk:.2f}", f"{improved.reference_jerk-base.reference_jerk:+.2f}"],
        ["典型场景最小中心净距均值  (cm)",f"{base.min_distance*100:.2f}",
         f"{improved.min_distance*100:.2f}",f"{100*(improved.min_distance-base.min_distance):+.2f}"]]
    detail = pd.read_csv(root/"footprint/pairs.csv").set_index("scene").loc["overall"]
    doc = dict(title="基于 EGO-Planner 的无人机轨迹规划仿真与改进",method="等时约束平滑",
               intro="在密集点云中选择通道，在连续转弯处保持速度。以同一份地图、起点和目标对照两种规划方法。",
               rviz_pair=movies,rviz_interval=2.8,scenes=entries,controls=demo,recovery=rescue,
               summary=dict(title="等时平滑    /    局部与典型场景",
                            scope=f"等时平滑比较 {count} 对合格轨迹。典型场景的闭环主试验共 3 张地图、{int(base.n)} 对飞行。",
                            rows=rows,conclusion=f"逐对计算后取平均，局部轨迹的加加速度平方积分降低 {delta.mean():.2f}%，闭环参考轨迹的分段积分降低 {paired.change_pct:.2f}%。",
                            detail=f"两组均将水平膨胀增至 4 格后，另 {int(detail.paired)*2} 次飞行全部抵达，分段积分逐对平均降低 {detail.change_pct:.2f}%。"))
    forest = [[f"figures/rviz_forest320_{mode}_{i:02d}.png" for i in (3,9,14,19)] for mode in ("base","guard")]
    if all((root/file).is_file() for file in sum(forest, [])):
        doc["rviz_forest"] = forest
    if (root/"complex_guide/flights.csv").exists():
        doc["diagnostic"] = dense_entry(root,"complex_guide","perlin127","通道阻塞    /    短程引导",3,2.2,"短程引导版")
        doc["diagnostic"]["begin_s"] = 11.
        doc["diagnostic"]["end_s"] = 41.
    if (root/"complex/summary.csv").exists():
        doc["clouds"] = [dense_entry(root,"complex",scene,title,1,speed) for scene,title,speed in
                         [("forest360","随机柱环 360",1.55),("perlin127","上游噪声地图 127",1.55),
                          ("perlin305","三维噪声地图 305",1.7)]]
        doc["cloud_summary"] = cloud_results(root)
    if (root/"terminal/probe.csv").exists():
        doc["approach"] = approach_entry(root)
    if (root/"terminal/flights.csv").exists():
        item = dense_entry(root,"terminal","perlin305","终点短路径复验    /    噪声 305",1,1.,"转弯引导与终点短接")
        item.update(begin_s=16.,change_s=26.5,end_speed=8.)
        doc["finish"] = item
    if (root/"layers_reverse/perlin305_01_guard/mission.json").exists():
        doc["braking"] = brake_entry(root)
    (root/"replay.json").write_text(json.dumps(doc, indent=2, ensure_ascii=False)+"\n", encoding="utf-8")
    print(json.dumps(doc["summary"], ensure_ascii=False, indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--root", type=Path, default=ROOT/"results")
    make_replay(parser.parse_args().root)
