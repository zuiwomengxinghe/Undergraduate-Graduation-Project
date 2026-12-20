#!/usr/bin/env python3
"""Publication figures and representative profiles, regenerated only from archived data."""
import argparse
import csv
import gzip
import json
import os
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
from matplotlib import font_manager
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Rectangle, FancyArrowPatch, Polygon
from matplotlib.ticker import MaxNLocator
import numpy as np
import pandas as pd

from metrics import sample, cubic, controls, distance
from flights import table

ROOT = Path(__file__).resolve().parents[1]
BASE, GUARD, RAW = "#B65524", "#00786C", "#7555A2"
INK, GRAY, LINE, FILL = "#172E43", "#506478", "#C9D4DE", "#E0E7EF"
NAMES = {"open": "开阔通道", "pillar": "单柱绕行", "gates": "错位双门",
         "vertical": "垂向绕障", "forest": "随机柱林"}
FLIGHTS = {"slalom": "交错立柱", "passage": "双门通道", "rise": "低墙越障"}


def theme():
    font = os.environ.get("UGP_CJK_FONT", "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
    if not Path(font).exists():
        raise SystemExit("Set UGP_CJK_FONT to a Chinese font file.")
    family = font_manager.FontProperties(fname=font).get_name()
    plt.rcParams.update({"font.family": family, "font.size": 11, "text.color": INK,
                         "mathtext.fontset": "stix", "axes.unicode_minus": False,
                         "axes.spines.right": False, "axes.spines.top": False,
                         "axes.labelcolor": INK, "axes.edgecolor": GRAY, "axes.linewidth": .85,
                         "axes.titlesize": 12, "axes.titleweight": "bold",
                         "xtick.color": GRAY, "ytick.color": GRAY,
                         "xtick.labelsize": 10, "ytick.labelsize": 10,
                         "grid.color": LINE, "grid.linewidth": .65, "grid.alpha": .72,
                         "legend.frameon": False, "legend.fontsize": 10,
                         "figure.facecolor": "white", "savefig.facecolor": "white",
                         "lines.linewidth": 1.8})


def save(fig, dest, name):
    dest.mkdir(parents=True, exist_ok=True)
    fig.savefig(dest/(name+".png"), dpi=300, bbox_inches="tight", pad_inches=.065)
    plt.close(fig)


def legend(include_raw=False):
    parts = [Line2D([0],[0],color=BASE, ls="--", lw=2, label="原版 EGO-Planner"),
             Line2D([0],[0],color=GUARD, lw=2, label="等时约束平滑")]
    if include_raw:
        parts.append(Line2D([0],[0],color=RAW, ls=":", lw=2, label="无约束直接平滑"))
    return parts


def data(root):
    df = pd.read_csv(root/"test/metrics.csv")
    base = df[(df["mode"]=="base") & (df.valid == 1)].set_index("id")
    ours = df[df["mode"]=="guard"].set_index("id").loc[base.index]
    percent = (1-ours.jerk/base.jerk)*100
    choices = {}
    for family in NAMES:
        group = percent[base.family == family]
        choices[family] = (group-group.median()).abs().idxmin()
    scene = {s["id"]:s for s in json.loads((root/"test/scenes.json").read_text())}
    with gzip.open(root/"test/measurements.csv.gz", "rt") as f:
        raw = {(r["id"], r["mode"]):r for r in csv.DictReader(f) if r["rep"]=="0" and r["controls"]}
    return base, ours, percent, choices, scene, raw


def track(raw, key, mode="guard", dt=.005):
    r = raw[key, mode]
    return sample(controls(r), float(r["h"]), dt)


def obstacles(ax, scene, col, inflate=False):
    for box in np.array(scene["boxes"]):
        x0, y0 = box[0], box[col]
        dx, dy = box[3]-x0, box[col+3]-y0
        if inflate:
            ry = .2 if col == 1 else .1
            ax.add_patch(Rectangle((x0-.2,y0-ry),dx+.4,dy+2*ry,facecolor="#FCE7D4",
                                   edgecolor="#D08A5A",lw=.75,ls="--",zorder=1))
        ax.add_patch(Rectangle((x0,y0),dx,dy,facecolor=FILL,edgecolor=GRAY,lw=.9,zorder=2))


def routes(ax, scene, col, arrays, local=True, inflate=False):
    obstacles(ax, scene, col, inflate)
    ax.set_axisbelow(True)
    ax.grid()
    for x,color,style in arrays:
        ax.plot(x[:,0],x[:,col],ls=style,c=color,lw=1.8,zorder=4)
    for key,marker in [("start","o"),("goal","*")]:
        a=scene[key]
        ax.plot(a[0],a[col],marker=marker,mec=INK,mew=.9,mfc="white" if key=="start" else INK,
                ms=6 if key=="start" else 9,zorder=6)
    ax.set_xlim((-4.,4.) if local else (-6.45,6.45))
    ax.set_xlabel(r"$x$ / m",labelpad=1)
    ax.set_ylabel((r"$y$" if col==1 else r"$z$")+" / m",labelpad=1)
    ax.set_ylim((0,3.65) if col==2 else (-3.45,3.45))
    ax.yaxis.set_major_locator(MaxNLocator(4, integer=True))


def maps(dest, choices, scene, raw):
    fig, axes = plt.subplots(3,2,figsize=(8.5,7.7))
    fig.subplots_adjust(wspace=.22,hspace=.57)
    for i, (family, name) in enumerate(NAMES.items()):
        ax=axes.flat[i]
        k=choices[family]
        col = 2 if family=="vertical" else 1
        routes(ax, scene[k], col, [(track(raw,k,"base")[1],BASE,"--"),
                                  (track(raw,k,"guard")[1],GUARD,"-")])
        ax.set_title(f"（{'abcde'[i]}）{name}   {scene[k]['seed']}",loc="left",pad=5)
    ax=axes.flat[-1]
    ax.axis("off")
    handles=legend()+[Line2D([0],[0],marker="o",mfc="white",mec=INK,ms=6,ls="",label="起点"),
                      Line2D([0],[0],marker="*",c=INK,ms=9,ls="",label="目标点"),
                      Rectangle((0,0),1,1,facecolor=FILL,edgecolor=GRAY,label="实体障碍物")]
    ax.legend(handles=handles,loc="center",fontsize=11,labelspacing=.7)
    save(fig,dest,"scenes")


def paired(dest, base, ours, percent):
    fig, axes=plt.subplots(1,2,figsize=(8.6,3.8))
    fig.subplots_adjust(wspace=.38)
    a,b=axes
    a.grid()
    a.set_axisbelow(True)
    a.plot([0,560],[0,560],color=GRAY,lw=1.2,ls="--")
    a.scatter(base.jerk,ours.jerk, s=13,c=GUARD,edgecolors="none",alpha=.65,zorder=3)
    a.set(xlim=(0,560),ylim=(0,560),xlabel=r"原版 $J$ / (m$^2\,$s$^{-5}$)",
          ylabel=r"改进版 $J$ / (m$^2\,$s$^{-5}$)")
    a.set_xticks([0,100,200,300,400,500])
    a.text(.06,.90,"虚线表示两者相等",transform=a.transAxes,fontsize=10,color=GRAY)
    a.set_title("（a）有效任务的配对结果",loc="left")
    groups=[percent[base.family==f].values for f in NAMES]
    bp=b.boxplot(groups,whis=1.5,widths=.56,vert=False,patch_artist=True,
                 flierprops=dict(markersize=3,mec=GRAY,marker="o",mfc="none"),
                 boxprops=dict(lw=1,ec=GUARD,fc="#C0E5DF"),
                 whiskerprops=dict(color=GUARD),capprops=dict(color=GUARD),
                 medianprops=dict(color=INK,lw=1.6))
    b.set_yticklabels(list(NAMES.values()))
    b.set_xlabel("单任务积分降幅 / %")
    b.grid(axis="x")
    b.set_axisbelow(True)
    b.invert_yaxis()
    b.set_title("（b）各类任务的降幅分布",loc="left")
    save(fig,dest,"paired")


def local_detail(dest, key, scene, raw, specific=False):
    fig,axes=plt.subplots(3,1,figsize=(8.25,6.4),gridspec_kw={"height_ratios":[1.32,1.,1.]})
    fig.subplots_adjust(hspace=.60,top=.90)
    curves = [track(raw,key,mode) for mode in ("base","guard")]
    styles=[(BASE,"--"),(GUARD,"-")]
    col=2 if scene[key]["family"]=="vertical" else 1
    routes(axes[0],scene[key],col,[(curve[1],*style) for curve,style in zip(curves,styles)],inflate=True)
    if not specific:
        axes[0].set_ylim((0.,3.2) if col==2 else (-1.9,1.9))
    for ax in axes[1:]:
        ax.grid()
        ax.set_axisbelow(True)
        ax.set_xlim(0,curves[0][0][-1])
        ax.set_xlabel(r"时间 $t$ / s",labelpad=2)
    axes[1].set_ylabel(r"速率 / (m$\,$s$^{-1}$)")
    axes[2].set_ylabel(r"加加速度模长"+"\n"+r"/ (m$\,$s$^{-3}$)")
    for (t,x,v,a,j),(color,style) in zip(curves,styles):
        axes[1].plot(t,np.linalg.norm(v,axis=1),color=color,ls=style,lw=1.75)
        axes[2].step(t,np.linalg.norm(j,axis=1),color=color,ls=style,where="post",lw=1.65)
    for ax in axes[1:]:
        ax.set_ylim(bottom=0.)
        ax.yaxis.set_major_locator(MaxNLocator(4))
    fig.legend(handles=legend()+[Rectangle((0,0),1,1,facecolor="#FCE7D4",edgecolor="#D08A5A",
                                             ls="--",label="膨胀区域")],
               loc="upper center",ncol=3)
    if specific:
        fig.subplots_adjust(top=.84)
        axes[0].set_title(f"{NAMES[scene[key]['family']]}   {key}    /    位置投影", loc="left")
    save(fig,dest,"detail_"+(key if specific else scene[key]["family"]))


def one_problem(root, dest, name):
    """Read a single task from the formal set and explain any missing comparison."""
    from metrics import describe
    scene = {s["id"]: s for s in json.loads((root/"test/scenes.json").read_text())}
    if name not in scene:
        raise SystemExit("未找到正式任务，请使用如 pillar_1054 的任务编号。")
    with gzip.open(root/"test/measurements.csv.gz","rt") as f:
        raw = {(r["id"],r["mode"]):r for r in csv.DictReader(f)
               if r["id"] == name and r["rep"] == "0"}
    print(name, NAMES[scene[name]["family"]], scene[name]["start"], "→", scene[name]["goal"])
    if raw[name,"base"]["status"] == "planner_failed":
        print("原版未返回轨迹，无控制点可绘制。此任务已计入总尝试数。")
        return
    original, updated = [describe(raw[name,m], scene[name]) for m in ("base","guard")]
    for title, r in [("原版",original), ("改进",updated)]:
        print(f"{title}  {r['status']}  控制点 {r['n']}  时长 {r['time']:.5f} s  "
              f"J {r['jerk']:.5f} m²/s⁵  最小中心净距 {r['min_distance']:.5f} m")
    if original["valid"] and original["jerk"] > 0:
        print(f"积分降低 {100*(1-updated['jerk']/original['jerk']):.3f}%")
    else:
        print("该输入未列入合格对照组。")
    theme()
    local_detail(dest, name, scene, raw, specific=True)
    print("输出",dest/("detail_"+name+".png"))


def regularization(root,dest):
    m=pd.read_csv(root/"pilot/summary.csv")
    u=m[m.group.str.startswith("sweep")].copy()
    u["w"]=[float(t.split("_")[1]) for t in u.group]
    u=u.sort_values("w")
    xs=np.arange(len(u))
    fig,(a,b)=plt.subplots(1,2,figsize=(8.5,3.5))
    fig.subplots_adjust(wspace=.31)
    a.plot(xs,u.jerk_change_pct,"o-",color=GUARD,markersize=5)
    a.fill_between(xs,u.ci_low.values,u.ci_high.values,color="#C8E9E3")
    a.set_ylabel("平均积分降幅 / %")
    b.plot(xs,-100*u.min_distance_diff,"o-",color=BASE,markersize=5)
    b.set_ylabel("平均净距损失 / cm")
    for ax in (a,b):
        ax.grid(axis="y")
        ax.set_axisbelow(True)
        ax.set_xticks(xs)
        ax.set_xticklabels([f"{w:g}" for w in u.w],rotation=22,fontsize=9.5)
        ax.set_xlabel(r"正则权重 $\lambda$")
        ax.set_ylim(bottom=0.)
        ax.axvline(2,color=INK,ls="--",lw=.9)
    a.set_title("（a）逐对降幅与 95% 置信区间",loc="left")
    b.set_title("（b）中心净距的变化",loc="left")
    save(fig,dest,"weight")


def risk(dest,base,ours,scene,raw):
    fig,(a,b)=plt.subplots(1,2,figsize=(8.55,3.5))
    fig.subplots_adjust(wspace=.34)
    delta=(ours.min_distance-base.min_distance).sort_values()*100.
    a.plot(np.arange(1,len(delta)+1), delta.to_numpy(),c=GUARD,lw=1.8)
    a.axhline(0,color=GRAY,ls="--",lw=.9)
    a.set(xlabel="按净距变化升序排列的任务序号",ylabel="最小中心净距变化 / cm")
    a.set_title("（a）全部有效任务",loc="left")
    a.set_axisbelow(True)
    a.grid(axis="y")
    k=delta.idxmin()
    routes(b,scene[k],2,[(track(raw,k,"base")[1],BASE,"--"),
                         (track(raw,k,"guard")[1],GUARD,"-")],inflate=False)
    b.set_ylim(.0,1.92)
    b.set_xlim(-2,1.55)
    b.yaxis.set_major_locator(MaxNLocator(4))
    b.set_title(f"（b）净距降幅最大   垂向绕障 {scene[k]['seed']}",loc="left")
    b.legend(handles=legend(),loc="lower center",fontsize=9)
    save(fig,dest,"clearance")


def component(dest,scene,raw):
    key="gates_1002"
    fig, (a,b)=plt.subplots(1,2,figsize=(8.6,3.5))
    fig.subplots_adjust(wspace=.29,top=.78)
    curves=[(track(raw,key,m),col,ls) for m,col,ls in
            [("base",BASE,"--"),("guard",GUARD,"-"),("raw",RAW,":")]]
    routes(a,scene[key],1,[(r[1],c,s) for r,c,s in curves],inflate=True)
    a.set(xlim=(-2.7,1.8),ylim=(-1.35,1.45))
    a.yaxis.set_major_locator(MaxNLocator(5))
    for r,c,s in curves:
        b.plot(r[0],r[2][:,0],c=c,ls=s,lw=2.)
    b.axhline(2.,ls="-.",lw=1.1,c=GRAY)
    b.set(xlim=(0,4.2),ylim=(0,2.42),xlabel=r"时间 $t$ / s",ylabel=r"轴向速度 $v_x$ / (m$\,$s$^{-1}$)")
    b.grid()
    b.set_axisbelow(True)
    a.set_title("（a）双门处的局部放大",loc="left")
    b.set_title("（b）速度分量的变化",loc="left")
    fig.legend(handles=legend(True),loc="upper center",ncol=3)
    save(fig,dest,"counterexample")


def costs(root,dest):
    t=pd.read_csv(root/"test/attempts.csv")
    t=t[t.valid==1]
    fig, panels=plt.subplots(1,2,figsize=(8.5,3.45))
    fig.subplots_adjust(wspace=.32)
    for ax, keys, labels, colors in [(panels[0],["plan_us","total_us"],["原版求解","含平滑总耗时"],[BASE,GUARD]),
                                     (panels[1],["extra_us"],["平滑附加耗时"],[GUARD])]:
        for key,label,col in zip(keys,labels,colors):
            x=np.sort(t[key].to_numpy())/1000.
            ax.step(x,np.arange(1,len(x)+1)/len(x)*100,color=col,label=label,where="post")
        ax.axhline(95,color=GRAY,ls="--",lw=.9)
        ax.set(xlim=(0,None),ylim=(0,103),xlabel="单次耗时中位数 / ms",ylabel="累计任务比例 / %")
        ax.grid()
        ax.set_axisbelow(True)
        ax.legend(loc="lower right",fontsize=9.5)
    panels[0].set_title("（a）原版求解与合计估算",loc="left")
    panels[1].set_title("（b）仅新增模块",loc="left")
    save(fig,dest,"costs")


def closed(root, dest):
    source = root/"flights"
    all_data=pd.read_csv(source/"flights.csv")
    scenes=json.loads((ROOT/"config/flights.json").read_text())
    fig,axes=plt.subplots(3,1,figsize=(8.25,7.4))
    fig.subplots_adjust(hspace=.70,top=.90)
    for a,(key,label) in zip(axes,FLIGHTS.items()):
        col = 2 if key=="rise" else 1
        runs=[]
        for mode, color, style in [("base",BASE,"--"),("guard",GUARD,"-")]:
            run=source/f"{key}_01_{mode}"
            runs.append((table(run,"odom")[:,1:4],color,style))
        geometry = scenes[key]
        if col == 2:
            # The two flanking pillars stand far off the plane of the flight.
            geometry = dict(geometry, boxes=[b for b in geometry["boxes"] if b[1] <= 0 <= b[4]])
            label += "（障碍物取 y = 0 m 截面）"
        routes(a,geometry,col,runs,local=False)
        a.set_ylim((0.,2.65) if col==2 else (-3.1,3.1))
        a.set_title(label,loc="left",pad=4)
    fig.legend(handles=legend(),loc="upper center",ncol=2)
    save(fig,dest,"flights")
    fig,axes=plt.subplots(1,3,figsize=(8.6,3.55),sharey=True)
    fig.subplots_adjust(wspace=.17)
    for a,(key,label) in zip(axes,FLIGHTS.items()):
        part = all_data[all_data.scene==key]
        a.grid(axis="y")
        a.set_axisbelow(True)
        for pair in sorted(set(part.pair)):
            v=part[part.pair==pair].set_index("mode").reference_jerk
            a.plot([0,1],[v["base"],v["guard"]],c=GRAY,alpha=.6,lw=1.05)
            a.scatter([0,1],[v["base"],v["guard"]],s=30,c=[BASE,GUARD],
                      edgecolor="white",lw=.6,zorder=4)
        a.set_xticks([0,1])
        a.set_xticklabels(["原版","改进版"])
        a.set_title(label,loc="center")
        a.set_xlim(-.28,1.28)
    axes[0].set_ylabel(r"参考轨迹分段积分 / (m$^2\,$s$^{-5}$)")
    save(fig,dest,"flight_pairs")
    fig,axes=plt.subplots(2,1,figsize=(8.55,4.8),sharex=True)
    fig.subplots_adjust(hspace=.25,top=.86)
    for mode,col,ls in [("base",BASE,"--"),("guard",GUARD,"-")]:
        task = source/f"passage_01_{mode}"
        od,cmd=table(task,"odom"),table(task,"cmd")
        t=od[:,0]
        interp=np.array([np.interp(cmd[:,0],t,od[:,i]) for i in range(1,4)]).T
        err=np.linalg.norm(cmd[:,1:4]-interp,axis=1)
        axes[0].plot(t,distance(od[:,1:4],scenes["passage"]["boxes"]),c=col,ls=ls)
        axes[1].plot(cmd[:,0],100*err,c=col,ls=ls)
    axes[0].axhline(.33,color=GRAY,lw=1,ls=":")
    axes[0].set_ylabel("中心净距 / m")
    axes[1].set_ylabel("跟踪误差 / cm")
    for a in axes:
        a.grid()
        a.set_axisbelow(True)
        a.set_ylim(bottom=0)
        a.set_xlim(left=0.)
    axes[1].set_xlabel("目标发布后的时间 / s")
    fig.legend(handles=legend()+[Line2D([0],[0],color=GRAY,ls=":",label="0.33 m 参考值")],
               loc="upper center",ncol=3)
    save(fig,dest,"passage_tracking")


def stock(root, dest):
    """Top view at 1 m, plus a 3D distance diagnostic on the original launch."""
    from scipy.spatial import cKDTree
    folder = root/"stock"
    with np.load(folder/"map.npz") as data:
        origin = data["origin_dm"]
        grid = np.unpackbits(data["bits"]).reshape(data["shape"])
        cloud = ((np.argwhere(grid)+origin)/10.).astype("<f4")
    m = json.loads((folder/"summary.json").read_text())
    od = table(folder,"odom")
    times = od[:,0] * 1.e-9
    track = od[:,1:4]
    nearest = cKDTree(cloud).query(track)[0]
    assert abs(m["flight"]["min_odom_to_cloud_m"]-nearest.min())<1.e-7
    with gzip.open(folder/"splines.json.gz","rt") as f:
        changes = np.array([item["t_ns"] for item in json.load(f)])*1.e-9
    fig,(a,b) = plt.subplots(2,1,figsize=(8.6,5.65),
                            gridspec_kw=dict(height_ratios=[1.35,1]))
    fig.subplots_adjust(hspace=.61,top=.89)
    from matplotlib.colors import ListedColormap
    xy = grid[:,:,10-origin[2]]
    bounds = np.array([origin[:2]-.5, origin[:2]+np.array(xy.shape)-.5]).T.ravel()/10.
    a.imshow(xy.T,origin="lower",extent=bounds,cmap=ListedColormap(["#FFFFFF","#BFCDD7"]),
             interpolation="nearest",aspect="auto")
    start, goal = map(np.array,[m["flight"]["start_m"],m["goal_m"]])
    a.plot([start[0],goal[0]],[start[1],goal[1]],ls="--",color=GRAY,lw=1.35)
    a.plot(*track[:,:2].T,color=BASE,lw=2.1)
    a.plot(*start[:2],"o",ms=7,mec=INK,mfc="white")
    a.plot(*goal[:2],"*",ms=10,color=INK)
    a.set(xlabel=r"$x$ / m",ylabel=r"$y$ / m",xlim=(-19,1.),ylim=(-4.,2.))
    a.grid(alpha=.42)
    a.set_xticks(np.arange(-18,1,3))
    a.set_yticks(np.arange(-4,3))
    b.plot(times,nearest,color=BASE)
    b.vlines(changes,0.,nearest.max()*1.04,color=GRAY,alpha=.55,lw=.85,ls=":")
    i=nearest.argmin()
    b.scatter(times[i],nearest[i],s=28,color=BASE,zorder=4)
    b.annotate(f"最小值 {nearest[i]:.3f} m",(times[i],nearest[i]),
               xytext=(times[i]+1.,nearest.max()*.45),fontsize=10.,
               arrowprops=dict(arrowstyle="->",color=GRAY,lw=.85))
    b.set(xlabel="目标发布后的时间 / s",ylabel="到最近云点的距离 / m",
          xlim=(0,times[-1]),ylim=(0,None))
    b.set_axisbelow(True);b.grid(axis="y",alpha=.55)
    fig.legend(handles=[Line2D([0],[0],color=BASE,label="上游原版飞行"),
                        Line2D([0],[0],ls="--",color=GRAY,label="起终点连线"),
                        Rectangle((0,0),1,1,facecolor="#BFCDD7",label="1 m 高度点云截面"),
                        Line2D([0],[0],ls=":",color=GRAY,label="样条起始时刻")],
               loc="upper center",ncol=4,columnspacing=1.2)
    save(fig,dest,"stock")


def supplement(root,dest):
    fig,axes=plt.subplots(1,2,figsize=(8.75,4.05),sharex=True,sharey=True)
    fig.subplots_adjust(top=.78,wspace=.11)
    for ax, (folder,title) in zip(axes,[("flights","（a）主试验   0.23 m"),
                                      ("reserve","（b）补充试验   0.43 m")]):
        data=pd.read_csv(root/folder/"flights.csv")
        left,right=[data[data["mode"]==m].set_index("pair") for m in ("base","guard")]
        distance_delta=(right.min_distance-left.min_distance)*100.
        gain=100*(1.-right.reference_jerk/left.reference_jerk)
        ax.axhline(0.,color=GRAY,ls="--",lw=1.)
        ax.axvline(0.,color=GRAY,ls="--",lw=1.)
        ax.grid(alpha=.45)
        ax.set_axisbelow(True)
        for (scene,name),col,marker in zip(FLIGHTS.items(),[GUARD,BASE,RAW],["o","^","s"]):
            sel=left.scene==scene
            ax.scatter(distance_delta[sel],gain[sel],s=49,label=name,marker=marker,c=col,
                       edgecolor="white",lw=.75,zorder=4)
        ax.set(xlim=(-26.,16.),ylim=(-23.,44.),xlabel="最小中心净距变化 / cm")
        ax.set_title(title,loc="left")
    axes[0].set_ylabel("参考轨迹分段积分降幅 / %")
    handles,labels=axes[0].get_legend_handles_labels()
    fig.legend(handles=handles,labels=labels,loc="upper center",ncol=3)
    save(fig,dest,"supplement")


def reference_trace(m):
    """Evaluate the exact piecewise linear cumulative integral at all active knots."""
    spans = m["splines"]
    times, values, switches = [0.], [0.], []
    for i, spline in enumerate(spans):
        start = spline["t"]
        stop = spans[i+1]["t"] if i+1 < len(spans) else m["elapsed"]
        h = spline["knots"][4] - spline["knots"][3]
        jerk = np.diff(np.asarray(spline["controls"]), n=3, axis=0) / h**3
        times.append(start)
        values.append(values[-1])
        switches.append(len(times)-1)
        for j, square in enumerate(np.sum(jerk**2, axis=1)):
            right = min(stop, start+(j+1)*h)
            if right <= times[-1]:
                break
            values.append(values[-1] + square * (right-times[-1]))
            times.append(right)
        # Trajectory server holds the final position after a spline ends.
        times.append(stop)
        values.append(values[-1])
    return np.array(times), np.array(values), np.array(switches)


def reversal(root, dest):
    folder = root/"reserve"
    df = pd.read_csv(folder/"flights.csv").set_index("run")
    fig, (a, b) = plt.subplots(2, 1, figsize=(8.55, 5.25), sharex=True,
                                gridspec_kw={"height_ratios": [1.25, 1.]})
    fig.subplots_adjust(hspace=.21, top=.88)
    for mode, col, ls in [("base", BASE, "--"), ("guard", GUARD, "-")]:
        path = folder/("rise_03_"+mode)
        t, J, k = reference_trace(json.loads((path/"mission.json").read_text()))
        assert abs(J[-1] - df.loc[path.name, "reference_jerk"]) < 1.e-7
        a.plot(t, J, c=col, ls=ls)
        a.scatter(t[k], J[k], facecolor="white", edgecolor=col, s=24, zorder=3)
        od = table(path, "odom")
        b.plot(od[:, 0], od[:, 2], c=col, ls=ls)
    for ax in (a, b):
        ax.grid()
        ax.set_axisbelow(True)
        ax.set_xlim(-.08, 10.55)
        ax.set_xticks(range(11))
    a.set_ylim(-6., 211.)
    a.set_yticks([0, 50, 100, 150, 200])
    a.set_ylabel("参考轨迹累计积分\n"+r"/ (m$^2\,$s$^{-5}$)")
    b.set_ylabel(r"里程计横向位置 $y$ / m")
    b.set_ylim(-.3, 2.9)
    b.set_xlabel("目标发布后的时间 / s")
    fig.legend(handles=legend()+[Line2D([0], [0], marker="o", ms=5, mfc="white",
               mec=GRAY, ls="", label="新样条起始时刻")], loc="upper center", ncol=3)
    save(fig, dest, "reversal")


def rotor_example(root, dest):
    from attitude import HUBS, HUB_LABELS, RADIUS, disk_radius_to_box, rotation
    source = root/"flights"
    results = pd.read_csv(source/"attitude.csv").set_index("run")
    if "rise_06_base" not in results.index:
        return
    entry = results.loc["rise_06_base"]
    # The zoom is specific to the wall corner in the archived example.
    if not entry.disk_samples or entry.obstacle != 1 or not 6.11 <= entry.gap_t <= 6.52:
        print("当前记录未重现原版墙角案例，略过该图。")
        return
    folder = source/entry.name
    od = table(folder, "odom")
    box = np.array(json.loads((folder/"mission.json").read_text())["inputs"]["boxes"][entry.obstacle])
    r = rotation(od)
    centers = od[:, 1:4] + r @ HUBS[HUB_LABELS.index(entry.rotor)]
    gap = np.linalg.norm(centers-np.clip(centers, box[:3], box[3:]), axis=1) - RADIUS
    idx = gap.argmin()
    assert abs(od[idx, 0]-entry.gap_t) < 1.e-8
    touches = [j for j in np.flatnonzero(gap<=1.e-10)
               if disk_radius_to_box(centers[j], r[j, :, :2], box) <= RADIUS+1.e-10]
    if len(touches) != entry.disk_samples:
        return
    fig,(a,b) = plt.subplots(1,2,figsize=(8.85,3.62),gridspec_kw={"width_ratios":[1.1,1.4]})
    fig.subplots_adjust(wspace=.32)
    # At this sample the entire rotor lies within the vertical extent of the wall.
    theta = np.linspace(0, 2*np.pi, 501)
    rim = centers[idx] + RADIUS*np.array([np.cos(theta),np.sin(theta)]).T @ r[idx,:,:2].T
    if not (box[2] < rim[:,2].min() and rim[:,2].max() < box[5]):
        plt.close(fig)
        print("桨盘经过墙体上沿，水平截面无法表示本轮接触，略过该图。")
        return
    a.set_aspect("equal")
    a.add_patch(Rectangle(box[:2],box[3]-box[0],box[4]-box[1],facecolor=FILL,edgecolor=GRAY,lw=1.1))
    a.fill(rim[:,0],rim[:,1],color=BASE,alpha=.23)
    a.plot(rim[:,0],rim[:,1],color=BASE)
    a.plot([od[idx,1],centers[idx,0]],[od[idx,2],centers[idx,1]],c=INK,lw=2.)
    a.scatter(*centers[idx,:2],color=INK,s=21,zorder=5)
    a.text(1.804,2.731,"桨盘",ha="center",va="center",fontsize=10,color=BASE)
    a.text(1.848,2.652,"低墙",ha="center",va="center",fontsize=10)
    a.set(xlim=(1.68,1.89),ylim=(2.625,2.835),xlabel=r"$x$ / m",ylabel=r"$y$ / m")
    a.set_xticks([1.7,1.75,1.8,1.85])
    a.set_yticks([2.65,2.7,2.75,2.8])
    a.set_title("（a）"+f"{od[idx,0]:.3f} s 时的俯视图",loc="left")
    b.plot(od[:,0],gap*100.,color=BASE,label="桨盘包围球余量",lw=1.75)
    b.scatter(od[touches,0],gap[touches]*100.,c=RAW,s=11,zorder=4,label="桨盘相交样点")
    b.axhline(0.,color=GRAY,ls="--",lw=1.)
    b.set(xlim=(6.11,6.52),ylim=(-4.,15.),xlabel="目标发布后的时间 / s",ylabel="余量 / cm")
    b.set_xticks([6.15,6.25,6.35,6.45])
    b.set_title("（b）接近第二道墙的过程",loc="left")
    b.legend(loc="upper right")
    for ax in (a,b):
        ax.grid(alpha=.6)
        ax.set_axisbelow(True)
    save(fig, dest, "rotor")


BATCHES = (("flights", "主试验"), ("reserve", "扩大保护余量"),
           ("replication", "独立复跑"), ("footprint", "增加水平膨胀"))


def batch_values(root):
    """Keep pairs within a batch. Show the per-flight minima, including both signs."""
    records = []
    for series, title in BATCHES:
        flights = pd.read_csv(root/series/"flights.csv")
        attitude = pd.read_csv(root/series/"attitude.csv")
        ref = flights.pivot(index="pair",columns="mode",values="reference_jerk").sort_index()
        gap = attitude.pivot(index="pair",columns="mode",values="envelope_gap").sort_index()
        assert list(ref.index) == list(gap.index) and len(gap) == 18
        changes = 100*(1-ref["guard"]/ref["base"])
        records.append(dict(name=title, key=series, arrived=int(flights.arrived.sum()),
                            changes=changes.round(7).tolist(),
                            gaps=[(gap[mode]*100).round(7).tolist() for mode in ("base","guard")],
                            hits=int((attitude.disk_samples>0).sum())))
    return records


def batches(root, dest):
    values = batch_values(root)
    fig, (a,b) = plt.subplots(1,2,figsize=(8.85,2.68),gridspec_kw={"wspace":.14})
    for index, row in enumerate(values):
        y = 3-index
        x = np.array(row["changes"])
        jitter = np.linspace(-.17,.17,len(x))
        a.scatter(x,y+jitter,c=INK,alpha=.66,s=15,linewidths=0,zorder=3)
        a.scatter(x.mean(),y,marker="D",c=RAW,edgecolors="white",linewidths=.7,s=55,zorder=4)
        for j, samples in enumerate(row["gaps"]):
            b.scatter(samples, y+(.17 if j == 0 else -.17)+jitter*.58, marker=("^","o")[j],
                      s=18,c=(BASE,GUARD)[j],alpha=.80,linewidths=0,zorder=3)
    for ax in (a,b):
        ax.set_ylim(-.52,3.48)
        ax.set_yticks([3,2,1,0])
        ax.tick_params(axis="y",length=0,pad=6)
        ax.axvline(0.,color=GRAY,ls="--",lw=.95)
        ax.grid(axis="x")
        ax.set_axisbelow(True)
        for i in (1,3):
            ax.axhspan(i-.49,i+.49,color=FILL,alpha=.38,zorder=0)
    a.set_yticklabels([r["name"] for r in values])
    b.set_yticklabels([])
    a.set_title("（a）参考轨迹分段积分降幅 / %",loc="left")
    b.set_title("（b）最小包围球余量 / cm",loc="left")
    def key(c,m,text):
        return Line2D([0],[0],color=c,marker=m,ms=6,linestyle="None",label=text)
    a.legend(handles=[key(INK,"o","各任务对"),key(RAW,"D","逐对平均")],
             loc="upper center",bbox_to_anchor=(.50,-.14),ncol=2)
    b.legend(handles=[key(BASE,"^","原版"),key(GUARD,"o","改进版")],
             loc="upper center",bbox_to_anchor=(.50,-.14),ncol=2)
    save(fig,dest,"batches")


def plots(root, dest):
    theme()
    base,ours,percent,choices,scene,raw = data(root)
    maps(dest,choices,scene,raw)
    paired(dest,base,ours,percent)
    for f in ("pillar","vertical"):
        local_detail(dest,choices[f],scene,raw)
    regularization(root,dest)
    risk(dest,base,ours,scene,raw)
    component(dest,scene,raw)
    costs(root,dest)
    print(choices)
    if (root/"flights/summary.csv").exists():
        closed(root,dest)
    if (root/"flights/attitude.csv").exists():
        rotor_example(root,dest)
    if (root/"stock/summary.json").exists():
        stock(root,dest)
    if (root/"reserve/summary.csv").exists():
        supplement(root,dest)
        reversal(root,dest)
    if all((root/series/"attitude.csv").exists() for series, _ in BATCHES):
        batches(root,dest)


if __name__ == "__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("--root",type=Path,default=ROOT/"results")
    ap.add_argument("--out",type=Path)
    ap.add_argument("--case", help="inspect one formal task, e.g. pillar_1054")
    args=ap.parse_args()
    if args.case:
        one_problem(args.root, args.out or ROOT/"runs", args.case)
    else:
        plots(args.root,args.out or args.root/"figures")
