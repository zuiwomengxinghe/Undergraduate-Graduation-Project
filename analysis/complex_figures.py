#!/usr/bin/env python3
"""Chinese figures from the exact upstream XYZ arrays and ROS trajectory samples."""
import argparse
import json

from figures import (ROOT, BASE, GUARD, RAW, GRAY, INK, LINE, FILL, Path,
                     Line2D, Rectangle, theme, save, plt, np, pd)
from flights import table
from matplotlib import patheffects
from matplotlib.colors import ListedColormap
from matplotlib.ticker import MaxNLocator


NAMES = {"perlin127": "噪声 127", "perlin181": "噪声 181", "perlin211": "噪声 211", "perlin305": "噪声 305",
         "forest200": "柱环 200", "forest260": "柱环 260", "forest320": "柱环 320", "forest360": "柱环 360"}
CLOUD = "#486786"
ALTITUDE = "#CFDAE7"
HALO = [patheffects.withStroke(linewidth=3.6, foreground="white")]


def points(root, name):
    return np.load(root/"maps"/(name+".npz"), allow_pickle=False)["xyz"]


def raster(xyz):
    # A one-decimeter raster shows both the entire projection and the slice at flight height.
    image = np.zeros((400,400), dtype=np.uint8)
    xy = np.floor(10*xyz[:,:2]+200+.0001).astype(int)
    planar = ((xy>=0)&(xy<400)).all(axis=1) & (xyz[:,2]>=0.)
    for value, valid in [(1,planar), (2,planar & (np.abs(xyz[:,2]-1.)<=.050001))]:
        x, y = xy[valid].T
        image[y,x] = value
    return image


def backdrop(ax, xyz):
    ax.imshow(raster(xyz), origin="lower", extent=(-20,20,-20,20), interpolation="nearest",
              cmap=ListedColormap(["#F9FBFD",ALTITUDE,CLOUD]), vmin=0,vmax=2)
    for sp in ax.spines.values():
        sp.set_visible(True)
        sp.set_color("#ADBCCD")
        sp.set_linewidth(.7)
    ax.tick_params(length=2.4,pad=3)
    ax.set_xticks([-20,-10,0,10,20])
    ax.set_yticks([-20,-10,0,10,20])


def mark(ax, meta):
    for k, marker, shade in [("start","o", GUARD),("goal","*",BASE)]:
        ax.plot(*meta[k][:2], ls="", marker=marker, color=shade, mec="white", mew=.8,
                ms=7 if marker=="o" else 12, zorder=7, clip_on=False)


def clearance_trade(root, dest):
    fig, axes = plt.subplots(1,2,figsize=(9.4,3.95))
    fig.subplots_adjust(wspace=.31,bottom=.18)
    for i, (split,title) in enumerate((("test","正式集"),("holdout","新种子"))):
        folder = root/"recovery"/split
        b = pd.read_csv(folder/"additional.csv").set_index("id")
        a = pd.read_csv(folder/"cases.csv").set_index("id").loc[b.index]
        x = b.duration_s - a.duration_s
        y = (b.clearance_m-a.clearance_m)*100.
        style = dict(s=21, linewidths=.9, alpha=.82, clip_on=True)
        if i == 0:
            style.update(facecolors=GUARD,edgecolors="white",marker="o")
        else:
            style.update(facecolors="none",edgecolors=RAW,marker="^")
        for ax in axes:
            ax.set_axisbelow(True)
            ax.grid(True)
        axes[0].scatter(100*a.clearance_m,100*b.clearance_m,label=f"{title}  {len(a)} 项",**style)
        axes[1].scatter(x,y,**style)
    a,b=axes
    a.set_title("(a)  机身筛选前后的净距",pad=10)
    a.set_xlim(10,34)
    a.set_ylim(31,73)
    a.set_xlabel("筛选前的最小中心净距 / cm")
    a.set_ylabel("筛选后的最小中心净距 / cm")
    a.axhline(33, color=BASE,ls="--",lw=1.2)
    a.text(10.5,34.4,"33 cm 阈值",color=BASE,fontsize=10)
    a.legend(loc="upper left",ncol=2,columnspacing=.55,handletextpad=.1,borderpad=.18,fontsize=9)
    b.set_title("(b)  飞行时间与净距的增量",pad=10)
    b.set_xlim(.2,5.1)
    b.set_ylim(14,41)
    b.set_xlabel("增加的轨迹时长 / s")
    b.set_ylabel("最小中心净距增量 / cm")
    save(fig,dest,"clearance_trade")


def gallery(root, dest):
    fig, axes = plt.subplots(2,4,figsize=(10.7,6.45))
    fig.subplots_adjust(left=.060,right=.979,top=.925,bottom=.165,hspace=.29,wspace=.208)
    for i,(key, name) in enumerate(NAMES.items()):
        ax = axes.flat[i]
        scene = json.loads((root/"maps"/(key+".json")).read_text())
        backdrop(ax, points(root,key))
        p = np.array([scene["start"],scene["goal"]])
        ax.plot(p[:,0], p[:,1], color=BASE, lw=1.25, dashes=(3,2), path_effects=HALO)
        mark(ax, scene)
        ax.set_title(f"({chr(97+i)})  {name}    {scene['points']:,} 点", pad=7, fontsize=10.5)
        if i % 4 == 0:
            ax.set_ylabel(r"$y$ / m")
        if i>=4:
            ax.set_xlabel(r"$x$ / m",labelpad=1)
    handles=[Rectangle((0,0),1,1, fc=CLOUD, label="1 m 高度处的障碍"),
             Rectangle((0,0),1,1, fc=ALTITUDE,label="其他高度的投影"),
             Line2D([],[], color=BASE,ls="--",label="起终点连线"),
             Line2D([],[], color=GUARD,ls="",marker="o",label="起点"),
             Line2D([],[], color=BASE,ls="",marker="*",ms=10,label="终点")]
    fig.legend(handles=handles,ncol=5,loc="lower center",bbox_to_anchor=(.512,.002),
               columnspacing=1.6,handlelength=1.8,handletextpad=.45)
    dest.mkdir(exist_ok=True,parents=True)
    fig.savefig(dest/"complex_maps.png",dpi=300)
    plt.close(fig)


def stopped_pair(folder, maps, dest):
    # A paired timeout and completion, including the original flight after the last replan.
    scene = "perlin127"
    meta = json.loads((maps/"maps"/(scene+".json")).read_text())
    records = [folder/(scene+"_03_"+mode) for mode in ("base","guard")]
    odoms = [table(path,"odom") for path in records]
    messages = [json.loads((path/"mission.json").read_text()) for path in records]
    assert not messages[0]["arrived"] and messages[1]["arrived"]
    xyz = points(maps,scene)
    fig, axes = plt.subplots(2,1,figsize=(9.6,6.4),
                             gridspec_kw={"height_ratios":[1.16,1]})
    fig.subplots_adjust(left=.105,right=.977,top=.905,bottom=.116,hspace=.54)
    ax,at = axes
    backdrop(ax,xyz)
    ax.set_xlim(-18,18)
    ax.set_ylim(-7.3,4.)
    ax.set_yticks([-6,-4,-2,0,2,4])
    ax.set_xticks(np.arange(-15,16,5))
    ax.set_xlabel(r"$x$ / m",labelpad=0)
    ax.set_ylabel(r"$y$ / m")
    at.grid(True)
    at.set_axisbelow(True)
    at.set_xlabel("相对目标发布时间 / s",labelpad=1)
    at.set_ylabel("距目标的距离 / m")
    at.set_xlim(0,60)
    at.set_ylim(-1,35)
    at.set_yticks([0,10,20,30])
    for path, od, color, ls in zip(records,odoms,[BASE,GUARD],["--","-"]):
        ax.plot(od[:,1],od[:,2],lw=2.,color=color,ls=ls,path_effects=HALO)
        distances = np.linalg.norm(od[:,1:4]-meta["goal"],axis=1)
        at.plot(od[:,0],distances,color=color,ls=ls,lw=2.)
        at.plot(od[-1,0],distances[-1],marker="o",color=color,mec="white",mew=.7,ms=6)
    mark(ax,meta)
    last = odoms[0][-1,1:4]
    gap = np.linalg.norm(last-meta["goal"])
    ax.scatter(*last[:2],s=74,marker="X",color=BASE,edgecolor="white",zorder=8)
    ax.annotate("原版停留位置",xy=last[:2],xytext=(6.5,2.),ha="center",color=BASE,
                arrowprops=dict(arrowstyle="->",color=BASE,lw=1.6),
                bbox=dict(boxstyle="round,pad=.22",fc="white",ec="none",alpha=.96))
    t = messages[0]["splines"][-1]["t"]
    at.axvline(t,color=GRAY,lw=1.,ls=":")
    at.text(t+.7,30,f"原版末次发布  {t:.2f} s",color=GRAY,va="center",fontsize=10)
    at.annotate(f"原版终点误差  {gap:.2f} m",xy=(54,gap),xytext=(42,16.8),ha="left",
                arrowprops=dict(arrowstyle="->",color=BASE),color=BASE,fontsize=10)
    t = odoms[1][-1,0]
    at.annotate(f"引导版抵达  {t:.2f} s",xy=(t,.2),xytext=(27.8,18.3),ha="left",
                arrowprops=dict(arrowstyle="->",color=GUARD),color=GUARD,fontsize=10)
    handles=[Line2D([0],[0],color=BASE,ls="--",lw=2,label="原版 EGO-Planner"),
             Line2D([0],[0],color=GUARD,lw=2,label="短程引导版"),
             Rectangle((0,0),1,1,fc=CLOUD,label="1 m 高度处的障碍"),
             Rectangle((0,0),1,1,fc=ALTITUDE,label="其他高度的投影")]
    fig.legend(handles=handles,ncol=4,loc="upper center",bbox_to_anchor=(.52,1.008),
               columnspacing=1.7,handlelength=1.8,handletextpad=.5)
    fig.savefig(dest/"guide_timeout.png",dpi=300)
    plt.close(fig)


def traces(root, dest):
    fig, axes = plt.subplots(3,2,figsize=(9.6,6.95), gridspec_kw={"height_ratios":[2.1,1,1]})
    fig.subplots_adjust(hspace=.50, wspace=.19, left=.077, right=.981, top=.873, bottom=.087)
    for i, key in enumerate(("perlin127","forest320")):
        scene = json.loads((root/"maps"/(key+".json")).read_text())
        xyz = points(root,key)
        ax,az,av = axes[:,i]
        backdrop(ax,xyz)
        records = [table(root/(key+"_01_"+mode),"odom") for mode in ("base","guard")]
        for od, color, ls in zip(records,[BASE,GUARD],["--","-"]):
            ax.plot(od[:,1],od[:,2],color=color,lw=1.6,ls=ls,path_effects=HALO)
            az.plot(od[:,0],od[:,3],color=color,lw=1.6,ls=ls)
            av.plot(od[:,0],np.linalg.norm(od[:,4:7],axis=1),color=color,lw=1.6,ls=ls)
        mark(ax,scene)
        ax.set_title("("+chr(97+i)+")  "+NAMES[key]+"    /    第 1 对",pad=8)
        ax.set_xlim(-20,20)
        ax.set_ylim(-9,9)
        ax.set_yticks([-8,-4,0,4,8])
        ax.set_xlabel(r"$x$ / m",labelpad=1)
        for a in [az,av]:
            a.grid(True)
            a.set_xlim(0,max(d[-1,0] for d in records))
            a.xaxis.set_major_locator(MaxNLocator(nbins=7,integer=True))
            a.yaxis.set_major_locator(MaxNLocator(nbins=3))
        az.set_ylim(0,max(3.1, max(np.max(od[:,3]) for od in records)*1.07))
        av.set_ylim(0,max(3.2, max(np.linalg.norm(od[:,4:7],axis=1).max() for od in records)*1.07))
        av.set_xlabel("相对目标发布时间 / s",labelpad=1)
        if not i:
            ax.set_ylabel(r"$y$ / m")
            az.set_ylabel("高度 / m")
            av.set_ylabel("速率 / (m/s)")
    handles=[Line2D([], [], color=BASE,ls="--",label="原版 EGO-Planner"),
             Line2D([], [], color=GUARD,label="局部点云引导与约束平滑")]
    fig.legend(handles=handles,ncol=2,loc="upper center",bbox_to_anchor=(.51,.999),columnspacing=2.6)
    fig.savefig(dest/"complex_traces.png",dpi=300)
    plt.close(fig)


def pairs(root,dest):
    source = pd.read_csv(root/"paired_detail.csv")
    fig,axes = plt.subplots(1,3,figsize=(9.55,4.35))
    fig.subplots_adjust(left=.105,right=.983,top=.885,bottom=.272,wspace=.175)
    for i,(ax, field, title, label) in enumerate(zip(axes,
            ["change_pct","seconds","tracking_cm"],
            ["参考轨迹分段积分降幅","抵达时间变化","跟踪均方根误差变化"],
            ["降幅 / %","改进版 − 原版 / s","改进版 − 原版 / cm"])):
        ax.set_ylim(7.6,-.6)
        ax.set_yticks(range(8))
        ax.set_yticklabels(list(NAMES.values()) if i==0 else [""]*8)
        ax.set_title(f"({chr(97+i)})  {title}",fontsize=11,pad=9)
        ax.set_axisbelow(True)
        ax.grid(axis="x")
        ax.axhspan(-.5,3.5,fc="#F0F5FA",zorder=-2)
        ax.axvline(0, color=GRAY, ls="--", lw=1.1)
        ax.set_xlabel(label,labelpad=4)
        ax.xaxis.set_major_locator(MaxNLocator(5))
        ax.tick_params(axis="y",length=0,pad=6)
        ax.spines["left"].set_visible(False)
        for y,k in enumerate(NAMES):
            part = source[source.scene == k]
            vals = part[field].to_numpy()
            if not len(vals):
                continue
            ax.hlines(y, min(vals), max(vals), color=GRAY, lw=.9)
            offsets = np.linspace(-.21,.21,len(vals)) if len(vals)>1 else [0.]
            for v,dy,clean in zip(vals,offsets,part.clean):
                ax.scatter(v,y+dy,s=29,facecolor=GUARD if clean else "white",
                           edgecolor=GUARD if clean else BASE,linewidth=1.,zorder=3)
            ax.scatter(np.mean(vals),y,s=36,marker="D",c=INK,edgecolor="white",lw=.7,zorder=4)
        ax.margins(x=.11)
    legends=[Line2D([],[],color=GUARD,marker="o",ls="",label="双方抵达且通过几何复核"),
             Line2D([],[],color=BASE,mfc="white",marker="o",ls="",label="抵达但出现几何相交"),
             Line2D([],[],color=INK,marker="D",ls="",label="地图内均值")]
    if source.clean.all():
        legends.pop(1)
    fig.legend(handles=legends,ncol=len(legends),loc="lower center",bbox_to_anchor=(.5,.002),
               columnspacing=1.9,handletextpad=.35)
    fig.savefig(dest/"complex_pairs.png",dpi=300)
    plt.close(fig)


def envelope_at_samples(od, cloud):
    """Distance to the nearest voxel box, minus blade radius, minimized over four hubs."""
    from attitude import HUBS, RADIUS, rotation
    from complex_metrics import HALF, HALF_DIAGONAL, EPS
    hubs = (od[:,None,1:4] + (rotation(od) @ HUBS.T).transpose(0,2,1)).reshape(-1,3)
    result = []
    for j in range(0,len(hubs),1024):
        x = hubs[j:j+1024]
        _, k = cloud.tree.query(x)
        # Use a separate upper bound at each hub, even far away from the nearest obstacle.
        best = np.linalg.norm(np.maximum(np.abs(cloud.xyz[k]-x)-HALF,0.),axis=1)
        groups = cloud.tree.query_ball_point(x,best+HALF_DIAGONAL+2*EPS)
        lengths = np.array([len(g) for g in groups])
        assert min(lengths)>0
        y = cloud.xyz[np.concatenate(groups)]
        gap = np.maximum(np.abs(np.repeat(x,lengths,axis=0)-y)-HALF,0.)
        d = np.linalg.norm(gap,axis=1)
        result.extend(np.minimum.reduceat(d,np.cumsum(lengths)-lengths))
    return np.asarray(result).reshape(-1,4).min(axis=1)-RADIUS


def near_goal(root, dest):
    from complex_metrics import CubeMap
    key = "perlin305"
    scene = json.loads((root/"maps"/(key+".json")).read_text())
    xyz = points(root,key)
    cloud = CubeMap(xyz)
    stats = pd.read_csv(root/"flights.csv").set_index("run")
    case = key+"_03_"
    names = [case+m for m in ("base","guard")]
    records = [table(root/name,"odom") for name in names]
    fig = plt.figure(figsize=(9.75,6.95))
    gs = fig.add_gridspec(2,2,height_ratios=[1.27,1],left=.086,right=.976,
                          wspace=.267,hspace=.64,top=.907,bottom=.092)
    ax = fig.add_subplot(gs[0,:])
    detail, dt = [fig.add_subplot(gs[1,i]) for i in range(2)]
    backdrop(ax,xyz)
    ax.set_xlim(-20,20)
    ax.set_ylim(-1.8,8.99)
    ax.set_xticks(np.arange(-20,21,5))
    ax.set_yticks([0,2,4,6,8])
    ax.set_xlabel(r"$x$ / m",labelpad=0)
    ax.set_ylabel(r"$y$ / m")
    for a in (detail,dt):
        a.grid(True)
        a.set_axisbelow(True)
    detail.axhline(0.,color=GRAY,lw=.9,ls="--")
    detail.set_title(r"(a)  中段  $x=3.6$ m 附近",fontsize=11)
    detail.set_xlabel(r"$x$ / m", labelpad=1)
    detail.set_ylabel("最小包围球余量 / cm")
    detail.set_xlim(2.65,4.55)
    detail.set_xticks([2.8,3.2,3.6,4.,4.4])
    dt.set_title("(b)  飞行后段的剩余距离",fontsize=11)
    dt.set_ylabel("距目标的距离 / m")
    dt.set_xlim(19.5,37)
    dt.set_xticks([20,24,28,32,36])
    dt.set_xlabel("相对目标发布时间 / s",labelpad=1)
    mark(ax,scene)
    for i,(od,c,ls,k) in enumerate(zip(records,[BASE,GUARD],["--","-"],names)):
        ax.plot(od[:,1],od[:,2],color=c,lw=1.95,ls=ls,path_effects=HALO)
        part=od[(od[:,1]>=2.61)&(od[:,1]<=4.59)]
        gaps=envelope_at_samples(part,cloud)
        detail.plot(part[:,1],100*gaps,color=c,lw=2.,ls=ls)
        if i==0:
            row=stats.loc[k]
            assert abs(gaps.min()-row.envelope_gap)<1e-8
            hit=(part[:,0]>=row.first_hit_s-1e-8)&(part[:,0]<=row.last_hit_s+1e-8)
            assert int(hit.sum())==int(row.disk_samples)
            detail.axvspan(part[hit,1].min(),part[hit,1].max(),color=BASE,alpha=.11)
            j=gaps.argmin()
            detail.plot(part[j,1],100*gaps[j],marker="X",color=c,ms=7,mec="white",mew=.7)
            ax.scatter(part[j,1],part[j,2],s=96,marker="X",color=c,edgecolors="white",zorder=9)
            ax.annotate("原版桨盘相交位置",xy=part[j,1:3],xytext=(2.,6.5),
                        arrowprops=dict(arrowstyle="->",color=c,lw=1.4),color=c,ha="center",
                        bbox=dict(boxstyle="round,pad=.18",fc="white",ec="none",alpha=.98))
        else:
            j=od[:,2].argmax()
            ax.annotate("终点附近绕行",xy=od[j,1:3],xytext=(10.0,7.2),
                        arrowprops=dict(arrowstyle="->",color=c,lw=1.4),color=c,ha="center",
                        bbox=dict(boxstyle="round,pad=.22",fc="white",ec="none",alpha=.98))
        dist=np.linalg.norm(od[:,1:4]-scene["goal"],axis=1)
        dt.plot(od[:,0],dist,color=c,lw=2.,ls=ls)
        dt.plot(od[-1,0],dist[-1],marker="o",color=c,ms=6,mec="white",mew=.7)
    dt.set_ylim(-.5,max(np.linalg.norm(od[od[:,0]>=19.5,1:4]-scene["goal"],axis=1).max()
                         for od in records)*1.08)
    handles=[Line2D([],[],color=BASE,ls="--",lw=2,label="原版 EGO-Planner"),
             Line2D([],[],color=GUARD,lw=2,label="转弯引导版"),
             Rectangle((0,0),1,1,fc=CLOUD,label="1 m 高度处的障碍"),
             Rectangle((0,0),1,1,fc=ALTITUDE,label="其他高度的投影")]
    fig.legend(handles=handles,ncol=4,loc="upper center",bbox_to_anchor=(.516,.998),
               columnspacing=1.5,handlelength=1.9,handletextpad=.48)
    fig.savefig(dest/"near_goal.png",dpi=300)
    plt.close(fig)


def terminal(root, dest):
    """Keep the full-map geometric replay separate from new local-cloud flights."""
    from metrics import sample
    trial = root/"terminal"
    table_all = pd.read_csv(trial/"approach.csv")
    table_all = table_all[(table_all.scene=="perlin305") & (table_all["mode"]=="guard")]
    diag = json.loads((trial/"probe.json").read_text())["perlin305"]
    row = next(z for z in diag if z["id"]==43 and z["run"]=="perlin305_03_guard")
    _,p,_,_,_ = sample(row["controls"],row["h"])
    scene = json.loads((root/"complex/maps/perlin305.json").read_text())
    od = table(root/"complex"/row["run"],"odom")
    od = od[od[:,0]>=row["t"]]
    fig, (left,right) = plt.subplots(1,2,figsize=(9.85,4.32),gridspec_kw=dict(width_ratios=[1.,1.16]))
    fig.subplots_adjust(left=.06,right=.981,top=.856,bottom=.165,wspace=.277)
    special = "#733DA1"
    backdrop(left,points(root/"complex","perlin305"))
    left.set_xlim(13.3,20.)
    left.set_ylim(1.35,7.7)
    left.set_xticks([14,15,16,17,18,19,20])
    left.set_yticks([2,3,4,5,6,7])
    left.set_xlabel(r"$x$ / m",labelpad=0)
    left.set_ylabel(r"$y$ / m",labelpad=1)
    left.plot(od[:,1],od[:,2],color=GUARD,lw=2.15,path_effects=HALO)
    left.plot(p[:,0],p[:,1],color=special,lw=2.6,ls="--",path_effects=HALO)
    left.scatter(*p[0,:2],s=58,facecolor=GUARD,edgecolor="white",zorder=5)
    left.scatter(*p[-1,:2],s=155,marker="*",facecolor=BASE,edgecolor="white",zorder=5)
    left.set_title("(a)  第 3 次飞行的原始路线与离线试算",fontsize=10.6,pad=9)
    for label,xy,xytext,c in [
            ("已飞路线",od[od[:,2].argmax(),1:3],(15.72,6.7),GUARD),
            ("第 43 条起点",p[0,:2],(14.91,4.64),GUARD),
            ("短路径",p[len(p)//2,:2],(14.72,2.17),special)]:
        left.annotate(label,xy=xy,xytext=xytext,color=c,ha="center",fontsize=9.4,
                      arrowprops=dict(arrowstyle="->",color=c,lw=1.1),
                      bbox=dict(boxstyle="round,pad=.16",fc="white",ec="none",alpha=.94))
    left.text(16.95,1.9,"终点",fontsize=9.5,color=BASE,
              bbox=dict(boxstyle="round,pad=.10",fc="white",ec="none",alpha=.92))
    right.set_title("(b)  两轮在线飞行进入 3.8 m 范围后的剩余距离",fontsize=10.6,pad=9)
    right.set_axisbelow(True)
    right.grid(True)
    right.axhline(2.,ls=":",lw=.85,color=GRAY)
    for batch,color,style,caption in (("complex",GUARD,"-","转弯引导"),("terminal",special,"--","增加终点短接")):
        part=table_all[table_all.batch==batch]
        for i,r in enumerate(part.itertuples(index=False)):
            data=table(root/batch/r.run,"odom")
            data=data[data[:,0]>=r.enter_38-1.e-7]
            distance=np.linalg.norm(data[:,1:4]-scene["goal"],axis=1)
            t=data[:,0]-data[0,0]
            right.plot(t,distance,ls=style,lw=1.65,alpha=.92,color=color,label=caption if i==0 else None)
            right.scatter(t[-1],distance[-1],s=21,color=color,zorder=4,edgecolor="white",linewidth=.45)
    right.set_xlabel("进入后的时间 / s",labelpad=1)
    right.set_xlim(left=0.)
    right.set_ylim(bottom=-.12)
    right.set_ylabel("距目标的距离 / m",labelpad=2)
    right.legend(loc="upper left",frameon=False,fontsize=9.4)
    fig.savefig(dest/"terminal.png",dpi=300)
    plt.close(fig)


def resolution(root, dest):
    """The two graphs see the same point set, starting reference and direction."""
    rows = json.loads((root/"engineering/resolution.json").read_text())
    e = next(x for x in rows if x["id"]==37)
    data = pd.read_csv(root/"engineering/resolution.csv").set_index("id")
    fig = plt.figure(figsize=(9.7,6.64))
    gs = fig.add_gridspec(2,2,height_ratios=[1.27,1],left=.083,right=.974,
                          wspace=.29,hspace=.55,top=.917,bottom=.103)
    plan = fig.add_subplot(gs[0,:])
    height, distance = [fig.add_subplot(gs[1,i]) for i in range(2)]
    backdrop(plan,points(root/"complex","perlin127"))
    plan.set_xlim(-16.6,-4.75)
    plan.set_ylim(-3.17,1.98)
    plan.set_xticks([-16,-14,-12,-10,-8,-6])
    plan.set_yticks([-3,-2,-1,0,1])
    plan.set_xlabel(r"$x$ / m",labelpad=1)
    plan.set_ylabel(r"$y$ / m",labelpad=1)
    for ax in (height,distance):
        ax.grid(True)
        ax.set_axisbelow(True)
    height.set_title("(a)  第 37 条样条起始状态的引导折线",fontsize=10.3,pad=6)
    height.set_xlabel("沿折线的累计弧长 / m",labelpad=1)
    height.set_ylabel("高度 / m",labelpad=2)
    height.set_ylim(.5,2.5)
    distance.set_title("(b)  折返前后各次试算的路径长度",fontsize=10.3,pad=6)
    distance.set_xlabel("样条编号",labelpad=1)
    distance.set_ylabel("引导折线长度 / m",labelpad=2)
    distance.axvline(37.,color=GRAY,lw=.9,ls=":")
    distance.set_xticks([32,35,37,40,43,45])
    distance.set_xlim(31.65,45.35)
    distance.set_ylim(8,24)
    handles=[]
    for key,c,ls,title,marker in [("coarse",BASE,"--","0.2 m 步长","s"),("fine",GUARD,"-","0.1 m 步长","o")]:
        p=np.array(e[key])
        handles.append(Line2D([],[],color=c,lw=2.,ls=ls,marker=marker,ms=5,label=title))
        plan.plot(p[:,0],p[:,1],color=c,ls=ls,lw=2.05,path_effects=HALO)
        arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(p,axis=0),axis=1))]
        height.plot(arc,p[:,2],color=c,lw=2.,ls=ls)
        height.scatter(arc[-1],p[-1,2],s=33,color=c,marker=marker,zorder=4)
        values=data.loc[32:45,key]
        assert (values>0.).all()
        distance.plot(values.index,values,color=c,ls=ls,lw=1.7,ms=4.6,marker=marker,mec="white",mew=.5)
    for xy,text,xytext,shape,c in [(p[0,:2],"共同起点",(-10.70,.37),"o",INK),
                                     (p[-1,:2],"目标",(-15.53,-.48),"*",BASE)]:
        plan.scatter(*xy,s=130 if shape=="*" else 60,marker=shape,color=c,zorder=5,edgecolor="white")
        plan.annotate(text,xy=xy,xytext=xytext,ha="center",color=c,
                      arrowprops=dict(arrowstyle="->",lw=1.,color=c),
                      bbox=dict(boxstyle="round,pad=.15",fc="white",ec="none",alpha=.95))
    handles.extend([Rectangle((0,0),1,1,fc=CLOUD,label="1 m 高度处的障碍"),
                    Rectangle((0,0),1,1,fc=ALTITUDE,label="其他高度的投影")])
    fig.legend(handles=handles,ncol=4,loc="upper center",bbox_to_anchor=(.517,1.),
               columnspacing=1.45,handletextpad=.62,handlelength=2.15)
    fig.savefig(dest/"resolution.png",dpi=300)
    plt.close(fig)


def applied_step(root, dest):
    """Pair the route comparisons from one ROS run with both archived odometry tracks."""
    import matplotlib.patheffects as fx
    key="perlin127_01_guard"
    trial=root/"adaptive_reverse"/key
    scene=json.loads((trial/"mission.json").read_text())["inputs"]
    events=pd.read_csv(root/"engineering/decisions.csv")
    events=events[(events.batch=="adaptive_reverse") & (events.run==key)].copy()
    events=events[events.fine>0].sort_values("t")
    applied=events.changed==1
    large=events.loc[events.saving.idxmax()]
    special="#733DA1"
    fig,(plan,chart)=plt.subplots(1,2,figsize=(9.96,4.19),gridspec_kw={"width_ratios":[1.12,1.]})
    fig.subplots_adjust(left=.063,right=.986,top=.818,bottom=.159,wspace=.241)
    backdrop(plan,points(root/"complex","perlin127"))
    plan.set_xlim(-16.8,-4.8)
    plan.set_ylim(-3.,5.89)
    plan.set_xticks([-16,-14,-12,-10,-8,-6])
    plan.set_yticks([-2,0,2,4])
    plan.set_xlabel(r"$x$ / m",labelpad=0)
    plan.set_ylabel(r"$y$ / m",labelpad=2)
    plan.set_title("(a)  两轮反向飞行在折返处的实际路线",fontsize=10.7,pad=8)
    for folder,color,style,label in [("reverse",GUARD,"-","转弯引导"),("adaptive_reverse",special,"--","变步长引导")]:
        record=table(root/folder/key,"odom")
        part=record[record[:,0]>=17.]
        plan.plot(part[:,1],part[:,2],ls=style,lw=2.10,color=color,label=label,
                  path_effects=[fx.withStroke(linewidth=3.8,foreground="white")])
        if folder=="adaptive_reverse":
            i=np.argmin(abs(record[:,0]-large.t))
            p=record[i,1:3]
            plan.scatter(*p,s=40,facecolor=color,edgecolor="white",lw=.85,zorder=6)
            plan.annotate(f"{large.t:.2f} s",xy=p,xytext=(-8.64,-1.45),ha="center",
                          color=special,fontsize=9.3,arrowprops=dict(arrowstyle="->",color=color,lw=.9),
                          bbox=dict(boxstyle="round,pad=.14",fc="white",ec="none",alpha=.93))
    plan.scatter(*scene["goal"][:2],s=142,marker="*",facecolor=BASE,edgecolor="white",lw=.85,zorder=5)
    plan.text(-15.37,-2.23,"终点",fontsize=9.2,color=BASE,
              bbox=dict(boxstyle="round,pad=.10",fc="white",ec="none",alpha=.95))
    chart.set_title("(b)  变步长引导中每次重搜的折线长度",fontsize=10.7,pad=8)
    chart.set_axisbelow(True)
    chart.grid(axis="y")
    chart.set_xlabel("飞行时间 / s",labelpad=1)
    chart.set_ylabel("引导折线长 / m",labelpad=1)
    chart.set_xlim(events.t.min()-.7,events.t.max()+.73)
    chart.set_ylim(2,25)
    chart.set_yticks([5,10,15,20,25])
    for e in events.itertuples(index=False):
        chart.plot([e.t,e.t],[e.coarse,e.fine],c="#8A74B1" if e.changed else "#96A9B9",lw=1.25)
    chart.scatter(events.t,events.coarse,marker="s",s=24,facecolor=BASE,edgecolor="white",lw=.5,zorder=4)
    for flag,col in [(True,special),(False,"white")]:
        subset=events[applied==flag]
        chart.scatter(subset.t,subset.fine,s=24,facecolor=col,edgecolor=special,lw=1.,zorder=5)
    for y,offset,c in [(large.coarse,(7,-1),BASE),(large.fine,(-9,-16),special)]:
        chart.annotate(f"{y:.2f}",xy=(large.t,y),xytext=offset,textcoords="offset points",fontsize=9.2,
                       ha="left" if offset[0]>0 else "right",va="center",color=c,
                       path_effects=[fx.withStroke(linewidth=2.1,foreground="white")])
    handles=[*plan.lines,Line2D([],[],marker="s",ms=5,ls="",color=BASE,label="粗搜索"),
             Line2D([],[],marker="o",ms=5,ls="",color=special,label="采用细搜索"),
             Line2D([],[],marker="o",ms=5,ls="",color=special,mfc="white",label="保留粗搜索")]
    fig.legend(handles=handles,ncol=5,loc="upper center",bbox_to_anchor=(.514,1.008),
               columnspacing=1.48,handletextpad=.47,handlelength=1.8)
    fig.savefig(dest/"adaptive.png",dpi=300)
    plt.close(fig)


def departure(root,dest):
    """Reconstruct the first ten seconds of a failed departure and its paired arrival."""
    from complex_metrics import CubeMap
    trial=root/"adaptive_reverse"
    key="perlin305_01"
    rows=pd.read_csv(root/"engineering/retries.csv")
    w=rows[(rows.batch=="adaptive_reverse") & (rows.run==key+"_guard")].iloc[0]
    cloud=CubeMap(points(root/"complex","perlin305"))
    fig,(plan,gap)=plt.subplots(1,2,figsize=(9.86,4.45),gridspec_kw={"width_ratios":[.96,1.15]})
    fig.subplots_adjust(left=.059,right=.982,top=.820,bottom=.165,wspace=.269)
    backdrop(plan,cloud.xyz)
    special="#733DA1"
    alert="#A5343C"
    plan.set_title("(a)  起点附近的路线",fontsize=10.8,pad=8)
    plan.set_xlim(9.2,18.2)
    plan.set_ylim(-4.8,3.95)
    plan.set_xticks([10,12,14,16,18])
    plan.set_yticks([-4,-2,0,2])
    plan.set_xlabel(r"$x$ / m",labelpad=0)
    plan.set_ylabel(r"$y$ / m",labelpad=0)
    gap.set_title("(b)  任务开始后 10 s 内的桨毂包围球余量",fontsize=10.8,pad=8)
    gap.set_axisbelow(True)
    gap.grid(axis="y")
    gap.set_xlabel("飞行时间 / s",labelpad=1)
    gap.set_ylabel("最小包围球余量 / cm",labelpad=2)
    gap.set_xlim(0,10)
    gap.set_ylim(-10,68)
    gap.set_yticks([0,15,30,45,60])
    gap.axvspan(w.first_s,w.next_cmd_s,fc="#DED4EB",zorder=-2)
    gap.axhline(0,color=GRAY,lw=.85)
    for mode,color,style in [("guard",special,"-"),("base",BASE,"--")]:
        path=trial/(key+"_"+mode)
        od=table(path,"odom")
        part=od[od[:,0]<=10.]
        plan.plot(part[:,1],part[:,2],color=color,ls=style,lw=1.95,path_effects=HALO)
        clearance=envelope_at_samples(part,cloud)*100.
        gap.plot(part[:,0],clearance,color=color,ls=style,lw=1.55)
        if mode=="guard":
            i=np.flatnonzero((part[:,0]>=w.first_s)&(part[:,0]<=w.next_cmd_s))
            plan.plot(part[i,1],part[i,2],color=special,lw=3.4)
            plan.scatter(part[i[[0,-1]],1],part[i[[0,-1]],2],s=28,facecolor="white",edgecolor=special,lw=1.25,zorder=5)
            plan.scatter(*part[0,1:3],s=42,facecolor=GUARD,edgecolor="white",zorder=7)
            plan.text(16.58,3.31,"起点",color=GUARD,fontsize=9.3,
                      bbox=dict(boxstyle="round,pad=.1",fc="white",ec="none",alpha=.92))
            plan.annotate("重试路段",xy=part[i[len(i)//2],1:3],xytext=(13.68,.29),
                          ha="center",fontsize=9.3,color=special,
                          arrowprops=dict(arrowstyle="->",color=special,lw=1.),
                          bbox=dict(boxstyle="round,pad=.13",fc="white",ec="none",alpha=.95))
        else:
            hit=cloud.geometry(part)
            assert hit["disk_samples"]
            i=np.argmin(clearance)
            plan.scatter(*part[i,1:3],s=50,facecolor=alert,marker="X",lw=.75,edgecolor="white",zorder=6)
            plan.annotate("桨盘相交",xy=part[i,1:3],xytext=(12.7,2.57),ha="center",
                          color=alert,fontsize=9.3,
                          arrowprops=dict(arrowstyle="->",color=alert,lw=1.1),
                          bbox=dict(boxstyle="round,pad=.13",fc="white",ec="none",alpha=.95))
            gap.axvspan(hit["first_hit_s"],hit["last_hit_s"],fc="#FAE1DE",zorder=-2)
    handles=[Line2D([],[],c=BASE,ls="--",lw=1.9,label="原版 EGO-Planner"),
             Line2D([],[],c=special,lw=1.9,label="变步长引导"),
             Rectangle((0,0),1,1,color="#DED4EB",label="改进版重试时段"),
             Rectangle((0,0),1,1,color="#FAE1DE",label="原版桨盘相交时段")]
    fig.legend(handles=handles,ncol=4,loc="upper center",bbox_to_anchor=(.511,1.003),
               columnspacing=1.55,handletextpad=.52,handlelength=1.9)
    fig.savefig(dest/"departure.png",dpi=300)
    plt.close(fig)


def tracking_envelope(root,dest):
    """A common-time horizontal projection and empirical order statistics."""
    from attitude import rotation, RADIUS
    from envelope import errors
    row=pd.read_csv(root/"engineering/contact.csv").iloc[0]
    od=table(root/"adaptive_reverse"/row.run,"odom")
    i=int(np.argmin(abs(od[:,0]-row.t)))
    basis=rotation(od[i:i+1])[0,:2,:2]
    a=np.linspace(0.,np.pi*2,257)
    rim=RADIUS*(basis @ np.vstack([np.cos(a),np.sin(a)]))
    c=np.array([row.center_x,row.center_y])
    h=np.array([row.hub_x,row.hub_y])
    p=np.array([row.reference_x,row.reference_y])
    q=np.array([row.cube_x,row.cube_y])
    # Express the drawing relative to the commanded position in centimetres.
    shift=lambda x:100*(x-p)
    xy=np.array([shift(v) for v in (p,c,h,q)])
    fig,(body,chart)=plt.subplots(1,2,figsize=(9.7,4.43),gridspec_kw={"width_ratios":[.95,1.19]})
    fig.subplots_adjust(left=.071,right=.981,top=.889,bottom=.16,wspace=.34)
    special="#733DA1"
    alert="#AB3533"
    body.set_title("(a)  28.482 s 时相交桨盘的水平投影",fontsize=10.7,pad=9)
    body.set_aspect("equal",adjustable="box")
    body.set_xlim(-31,24)
    body.set_ylim(-5.5,52.)
    body.set_xlabel(r"相对参考位置的 $x$ / cm",labelpad=1)
    body.set_ylabel(r"相对参考位置的 $y$ / cm",labelpad=1)
    body.set_xticks([-30,-20,-10,0,10,20])
    body.set_axisbelow(True)
    body.grid()
    body.add_patch(Rectangle(xy[3]-5.,10.,10.,fc="#CFDAE7",ec=CLOUD,lw=1.3))
    body.plot(*xy[1:3].T,c=INK,lw=2.7)
    body.plot(*xy[:2].T,c=BASE,lw=1.3,ls="--")
    body.scatter(*xy[:3].T,c=[BASE,GUARD,special],edgecolor="white",lw=.7,s=49,zorder=6)
    body.fill(*(xy[2,:,None]+100*rim),color=special,alpha=.15,zorder=4)
    body.plot(*(xy[2,:,None]+100*rim),c=special,lw=1.65,zorder=4)
    body.text(-14.3,43.42,"障碍体素",color=CLOUD,fontsize=9.6,ha="right")
    body.text(6,29.3,"桨盘",color=special,fontsize=9.6)
    body.text(6,-1.7,"参考位置",color=BASE,fontsize=9.6)
    body.text(-6.5,5.3,"机体中心",color=GUARD,ha="right",fontsize=9.6)
    body.annotate("相交处",xy=xy[2]+[-2.0,5.8],xytext=(8.6,43.8),color=alert,
                  arrowprops=dict(arrowstyle="->",color=alert,lw=1.1),ha="left",fontsize=9.6)
    samples=np.vstack([errors(f) for f in sorted((root/"complex").glob("*_guard"))])
    x=np.arange(1,len(samples)+1)/len(samples)*100
    chart.set_title("(b)  八图对照中跟踪偏差的累积分布",fontsize=10.7,pad=9)
    chart.set_axisbelow(True)
    chart.grid(axis="y")
    chart.set_xlim(0,20)
    chart.set_ylim(0,104)
    chart.set_xticks([0,4,8,12,16,20])
    chart.set_xlabel("距离 / cm",labelpad=1)
    chart.set_ylabel("样本累计比例 / %",labelpad=1)
    for key,c,line,name in [(0,GUARD,"-","水平位置误差"),(2,special,"--","垂向偏差与倾斜投影之和")]:
        chart.plot(np.sort(100*samples[:,key]),x,c=c,ls=line,lw=2.,label=name)
    for key,qt,c,y,text in [(0,.99,GUARD,67,"水平 99% 分位"),(2,1.,special,43,"垂向最大值")]:
        v=100*np.quantile(samples[:,key],qt)
        chart.plot([v,v],[y+7,qt*100],lw=.95,ls=":",c=c)
        chart.scatter(v,qt*100,s=38,color=c,edgecolor="white",lw=.65,zorder=6)
        chart.text(v,y,text+"\n"+f"{v:.2f} cm",fontsize=9.1,color=c,ha="center",va="center",
                   bbox=dict(boxstyle="round,pad=.12",fc="white",ec="none",alpha=.96))
    chart.legend(loc="lower right",frameon=False,fontsize=9.3)
    fig.savefig(dest/"envelope.png",dpi=300)
    plt.close(fig)


def layers(root,dest):
    """Match the same archived endpoints and stationary initial state."""
    rec=json.loads((root/"engineering/intervention.json").read_text())["search"]
    fig,(ax,side)=plt.subplots(1,2,figsize=(9.74,3.95),gridspec_kw={"width_ratios":[1.88,1.]})
    fig.subplots_adjust(left=.060,right=.984,top=.809,bottom=.192,wspace=.285)
    ax.set_title("(a)  完整点云上的 0.2 m 步长引导线",fontsize=10.9,pad=9)
    backdrop(ax,points(root/"complex","perlin127"))
    ax.set_xlim(-17.8,18.55)
    ax.set_ylim(-10.55,5.95)
    ax.set_xticks([-15,-10,-5,0,5,10,15])
    ax.set_yticks([-10,-5,0,5])
    ax.set_xlabel(r"$x$ / m",labelpad=0)
    ax.set_ylabel(r"$y$ / m",labelpad=0)
    for mode,line,c,name in [("envelope","-",RAW,"整格"),("layers","--",GUARD,"分层")]:
        path=np.array(rec["perlin127"][mode]["path"])
        length=np.linalg.norm(np.diff(path,axis=0),axis=1).sum()
        ax.plot(*path[:,:2].T,line,c=c,lw=2.45,path_effects=HALO,label=f"{name}   {length:.2f} m")
    ax.scatter(*path[0,:2],s=52,c=INK,edgecolors="white",zorder=7)
    ax.scatter(*path[-1,:2],s=90,c=BASE,marker="*",edgecolors="white",zorder=7)
    for i,name in zip((0,-1),("起点","终点")):
        ax.text(path[i,0]*.96,path[i,1]+1.0,name,fontsize=9.8,color=INK,ha="center",path_effects=HALO)
    ax.legend(loc="upper center",bbox_to_anchor=(.5,1.32),ncol=2,frameon=False)
    side.set_title("(b)  同一网格内可用的高度",fontsize=10.9,pad=9)
    side.set_ylim(.987,1.093)
    side.set_yticks([.99,1.015,1.04,1.065,1.09])
    side.set_ylabel(r"$z$ / m",labelpad=1)
    side.set_xlim(-.72,1.72)
    side.set_xticks([0,1])
    side.set_xticklabels(["整格判定","分层判定"])
    side.tick_params(axis="x",length=0,pad=6)
    side.set_axisbelow(True)
    side.grid(axis="y")
    for x in [0,1]:
        for i in range(20):
            y=.99+i*.005
            side.add_patch(Rectangle((x-.396,y),.792,.005,ec="white" if x else "none",
                                     lw=.43,fc="#EDC8B6" if (not x or i<9) else "#A7DDD1"))
    side.text(0,1.017,"占据",ha="center",c="#843A21",fontsize=10.4)
    side.text(1,1.012,"占据",ha="center",c="#843A21",fontsize=10.4)
    side.text(1,1.071,"可用",ha="center",c="#005449",fontsize=10.4)
    side.axhline(1.04,color=INK,lw=1.,ls="--")
    side.scatter(1,1.04,s=29,c=INK,zorder=5)
    side.text(0,1.045,"中心高度",ha="center",c=INK,fontsize=9.6)
    fig.savefig(dest/"layers.png",dpi=300)
    plt.close(fig)

def braking(root,dest):
    """Replay braking with delayed takeovers from one unchanged incoming flight."""
    from metrics import cubic
    from intervention import HIT
    source=root/"envelope_reverse"/HIT
    meta=json.loads((source/"mission.json").read_text())
    doc=json.loads((root/"engineering/intervention.json").read_text())["braking"]
    summary=pd.read_csv(root/"engineering/braking.csv")
    controls=meta["splines"][2]
    height=controls["knots"][4]
    issue=controls["t"]
    first=summary.start_s.iloc[0]
    times=np.linspace(issue,2.76,750)
    old=cubic(controls["controls"],height,times-issue)[0]
    od=table(source,"odom")
    fig,(a,b)=plt.subplots(1,2,figsize=(9.7,3.99),gridspec_kw={"width_ratios":[1.1,.99]})
    fig.subplots_adjust(left=.07,right=.982,top=.89,bottom=.165,wspace=.263)
    a.set_axisbelow(True)
    a.grid(axis="y")
    a.set_title("(a)  原轨迹与两种接管时刻的参考位置",fontsize=10.6,pad=8)
    a.set_xlim(.693,2.79)
    a.set_ylim(1.68,4.45)
    a.set_yticks([2,2.5,3,3.5,4])
    a.set_xticks([.75,1.25,1.75,2.25,2.75])
    a.set_xlabel("任务时间 / s",labelpad=.4)
    a.set_ylabel(r"$y$ / m",labelpad=.4)
    a.plot(times,old[:,1],c=BASE,lw=1.9)
    a.plot(od[:,0],od[:,2],c=GRAY,lw=1.2,ls="--")
    a.text(2.18,4.13,"原参考轨迹",c=BASE,fontsize=9.4)
    a.text(2.43,3.61,"里程计",c=GRAY,fontsize=9.4)
    a.axvline(first,c=GRAY,ls=":",lw=1.2)
    a.text(first+.035,3.91,"首次告警",c=GRAY,fontsize=9.4)
    for sel,color,style,label in [(0,GUARD,"-","立即制动"),(10,RAW,"--","延迟 100 ms")]:
        rec=doc[sel]
        start=first+.001*rec["delay_ms"]
        t=np.linspace(start,times[-1],420)
        alt=cubic(rec["controls"],rec["h"],t-start)[0]
        a.plot(t,alt[:,1],c=color,lw=2.25,ls=style)
        a.scatter(start+rec["h"]*(len(rec["controls"])-3),alt[-1,1],color=color,
                  s=37,edgecolor="white",zorder=7)
        a.text(2.72,alt[-1,1]+(.09 if sel else -.25),label,color=color,fontsize=9.5,ha="right")
    part=summary[summary.feasible==1]
    b.set_axisbelow(True)
    b.grid(axis="y")
    b.set_title("(b)  接管延迟与制动段最小中心净距",fontsize=10.6,pad=8)
    b.set_xlim(-5,156)
    b.set_ylim(28,57)
    b.set_yticks([30,35,40,45,50,55])
    b.set_xticks([0,30,60,90,120,150])
    b.set_xlabel("接管延迟 / ms",labelpad=.4)
    b.set_ylabel("最小中心净距 / cm",labelpad=.4)
    b.plot(part.delay_ms,100*part.min_center_m,marker="o",ms=5.7,mec="white",mew=.65,lw=2.0,c=GUARD)
    b.axvspan(120,156,fc="#F7E9DF",lw=0)
    b.text(138,43.5,"未找到\n合格\n候选",ha="center",va="center",color=BASE,fontsize=9.5)
    for ix in (0,5,11):
        row=part.iloc[ix]
        b.text(row.delay_ms,100*row.min_center_m+1.40,f"{100*row.min_center_m:.2f}",
               ha="left" if ix==0 else "center",color=GUARD,fontsize=9.4,path_effects=HALO)
    fig.savefig(dest/"braking.png",dpi=300)
    plt.close(fig)

def takeover(root,dest):
    """Observed change in progress on 127 and the online handoff on 305."""
    fig,(a,b)=plt.subplots(1,2,figsize=(9.7,4.14),gridspec_kw={"width_ratios":[1.05,1.]})
    fig.subplots_adjust(left=.068,right=.981,top=.880,bottom=.165,wspace=.276)
    a.set_title("(a)  噪声 127 各次反向飞行的剩余距离",fontsize=10.6,pad=8)
    a.set_xlabel("任务时间 / s",labelpad=.5)
    a.set_ylabel("距目标的距离 / m",labelpad=.5)
    a.set_axisbelow(True)
    a.grid(axis="y")
    a.set_xlim(0,60)
    a.set_ylim(-1.5,41)
    a.set_xticks(np.arange(0,61,10))
    a.set_yticks(np.arange(0,41,10))
    for folder,name,c,line in [("envelope_reverse","整格包络",RAW,"-"),("layers_reverse","垂向分层与制动",GUARD,"--")]:
        for i in range(1,5):
            src=root/folder/f"perlin127_{i:02d}_guard"
            m=json.loads((src/"mission.json").read_text())
            od=table(src,"odom")
            d=np.linalg.norm(od[:,1:4]-m["inputs"]["goal"],axis=1)
            a.plot(od[:,0],d,c=c,ls=line,lw=1.3,label=name if i==1 else None,alpha=.90)
            a.scatter(od[-1,0],d[-1],s=28,c=c,marker="o" if m["arrived"] else "x",zorder=6)
    a.legend(loc="upper right",bbox_to_anchor=(1.02,1.02),fontsize=9.0,frameon=True,
             framealpha=.94,edgecolor="none",borderpad=.3)
    a.text(57.5,1.3,"时限",ha="right",va="center",fontsize=9.4,c=RAW)
    b.set_title("(b)  噪声 305 第 1 次分层飞行的制动",fontsize=10.6,pad=8)
    b.set_xlabel("任务时间 / s",labelpad=.5)
    b.set_ylabel("速率 / (m/s)",labelpad=.5)
    b.set_axisbelow(True)
    b.grid(axis="y")
    b.set_xlim(.69,2.74)
    b.set_ylim(0,1.60)
    b.set_xticks([.7,1.2,1.7,2.2,2.7])
    b.set_yticks([0,.3,.6,.9,1.2,1.5])
    src=root/"layers_reverse/perlin305_01_guard"
    m=json.loads((src/"mission.json").read_text())
    t0,t1=[m["splines"][i]["t"] for i in (4,5)]
    b.axvspan(t0,t1,color="#ECE2F7",lw=0)
    b.text((t0+t1)/2,1.365,"制动生效",ha="center",va="center",c=RAW,fontsize=9.3)
    for label,key,line,c in [("指令","cmd","--",CLOUD),("里程计","odom","-",GUARD)]:
        track=table(src,key)
        b.plot(track[:,0],np.linalg.norm(track[:,4:7],axis=1),line,lw=1.85,c=c,label=label)
    b.text(t1-.055,.13,"接续",ha="right",fontsize=9.3,c=RAW)
    b.axvline(t1,ls=":",lw=1.1,c=RAW)
    b.legend(loc="upper right",fontsize=9.1,frameon=True,framealpha=.96,edgecolor="none",borderpad=.3)
    fig.savefig(dest/"takeover.png",dpi=300)
    plt.close(fig)

def swept(root, dest, source=None):
    """Disk-plane projection at the closest sample and per-flight lower bounds."""
    from attitude import rotation, HUBS, HUB_LABELS, RADIUS
    from scipy.spatial import ConvexHull
    from itertools import product
    from matplotlib.patches import Circle, Polygon

    summary = pd.read_csv(root/"complex/flights.csv").set_index("run")
    checks = pd.read_csv(source or root/"engineering/swept.csv")
    trials = checks.loc[checks.group=="complex"].set_index("run").loc[summary.index]
    run = "perlin211_02_base"
    r = summary.loc[run]
    od = table(root/"complex"/run, "odom")
    idx = np.argmin(abs(od[:, 0]-r.gap_t))
    rot = rotation(od[idx:idx+1])[0]
    hub = od[idx, 1:4] + rot @ HUBS[HUB_LABELS.index(r.rotor)]
    center = points(root/"complex", r.scene)[int(r.obstacle)].astype(float)
    local = rot.T @ (center-hub)
    axis = rot[:, :2] @ local[:2] / np.linalg.norm(local[:2])
    projection = np.stack([axis, rot[:, 2]], axis=1)
    corners = center + .05*np.array(list(product([-1,1], repeat=3)))
    polygon = 100*(corners-hub) @ projection
    low = polygon[polygon[:, 1].argmin()]
    if low[1] <= 0 or r.envelope_gap >= 0 or r.disk_samples:
        raise ValueError("The selected example must separate the disk and sphere tests")

    fig, (a,b) = plt.subplots(1, 2, figsize=(10.2, 3.65), gridspec_kw={"width_ratios":[.86,1.36]})
    fig.subplots_adjust(left=.08, right=.983, bottom=.197, top=.872, wspace=.29)
    a.set_title("(a)  噪声 211 第 2 对原版的桨盘侧视投影", fontsize=11, pad=10)
    b.set_title("(b)  八图转弯引导试验的包围球余量下界", fontsize=11, pad=10)
    a.set_aspect("equal")
    a.set_xlim(-9,15)
    a.set_ylim(-7.5,17.8)
    a.add_patch(Circle((0.,0.),100*RADIUS,facecolor="#FCF0E6",edgecolor=BASE,lw=1.15,ls="--"))
    a.add_patch(Polygon(polygon[ConvexHull(polygon).vertices],facecolor="#CCDCEA",edgecolor=CLOUD,alpha=.92))
    a.plot([-100*RADIUS,100*RADIUS],[0,0],lw=3,c=GUARD,solid_capstyle="round")
    a.scatter(0,0,c=INK,s=22,zorder=5)
    a.text(4.2,10.0,"障碍体素",c=INK,ha="center",va="center",fontsize=9.8)
    a.text(.0,-3.0,"包围球",c=BASE,ha="center",fontsize=9.3)
    a.text(7.3,0.,"桨盘",c=GUARD,va="center",fontsize=9.3)
    a.plot([-5.6,low[0]], [low[1],low[1]],c=GRAY,ls=":",lw=1)
    a.annotate("",(-5.4,0.),(-5.4,low[1]),arrowprops=dict(arrowstyle="<->",lw=1.1,
               color=INK,shrinkA=0,shrinkB=0,mutation_scale=8))
    a.text(-5.9,low[1]+1.95,f"{low[1]:.2f} cm",ha="center",c=INK,fontsize=9.1)
    a.set_xlabel("沿桨盘方向的投影 / cm")
    a.set_ylabel("沿桨盘法向的投影 / cm")
    a.set_xticks([-5,0,5,10,15])
    a.set_yticks([-5,0,5,10,15])
    order=trials.loc[trials['mode']=="base"].sort_values("sphere_lower_m").index
    x=np.arange(1,len(order)+1)
    a0=100*trials.loc[order,"sphere_lower_m"].to_numpy()
    b0=100*trials.loc[[k[:-4]+"guard" for k in order],"sphere_lower_m"].to_numpy()
    for xx, yy, zz in zip(x,a0,b0):
        b.plot([xx,xx],[yy,zz],c=LINE,lw=.95,zorder=1)
    b.set_axisbelow(True)
    b.grid(axis="y")
    b.axhspan(-9,0,color="#FDF2EA",zorder=-1)
    b.axhline(0,color=GRAY,lw=.9)
    b.scatter(x,a0,edgecolors=BASE,facecolors="white",s=26,lw=1.2,label="原版",zorder=4)
    b.scatter(x,b0,c=GUARD,s=24,marker="D",lw=.8,label="转弯引导",zorder=4)
    i=b0.argmin()
    b.annotate(f"最小值 {b0[i]:.2f} cm",(x[i],b0[i]),(x[i]+4,-5.6),
               color=GUARD,fontsize=9.4,arrowprops=dict(arrowstyle="->",lw=1,color=GUARD))
    b.set_xlabel("按原版下界从小到大排列的配对序号")
    b.set_ylabel("包围球余量下界 / cm")
    b.set_xlim(.1,len(x)+.9)
    b.set_ylim(-9, max(b0.max(),a0.max())+4.8)
    b.set_xticks([1,5,10,15,20,25,30])
    b.legend(loc="upper left",ncol=2,columnspacing=.8,handletextpad=.15,fontsize=9.4)
    fig.savefig(dest/"swept.png",dpi=300)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--root",type=Path,default=ROOT/"results")
    ap.add_argument("--out",type=Path)
    ap.add_argument("--maps-only",action="store_true")
    args = ap.parse_args()
    theme()
    folder = args.root/"complex"
    dest = args.out or args.root/"figures"
    gallery(folder,dest)
    clearance_trade(args.root,dest)
    if not args.maps_only:
        stopped_pair(args.root/"complex_guide",folder,dest)
        traces(folder,dest)
        pairs(folder,dest)
        near_goal(folder,dest)
        if (args.root/"engineering/resolution.csv").exists():
            resolution(args.root,dest)
        if (args.root/"terminal/approach.csv").exists():
            terminal(args.root,dest)
        if (args.root/"engineering/decisions.csv").is_file():
            applied_step(args.root,dest)
        if (args.root/"engineering/retries.csv").is_file():
            departure(args.root,dest)
        if (args.root/"engineering/contact.csv").is_file():
            tracking_envelope(args.root,dest)
        if (args.root/"engineering/intervention.json").is_file():
            layers(args.root,dest)
            braking(args.root,dest)
        if (args.root/"layers_reverse/flights.csv").is_file():
            takeover(args.root,dest)
        if (args.root/"engineering/swept.csv").is_file():
            swept(args.root,dest)


if __name__ == "__main__":
    main()
