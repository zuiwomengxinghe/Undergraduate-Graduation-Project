#!/usr/bin/env python3
"""Explanatory drawings. Teaching examples are labeled separately from experiment plots."""
import argparse
from pathlib import Path

import numpy as np
from figures import ROOT, BASE, GUARD, RAW, INK, GRAY, LINE, FILL, plt, theme, save
from matplotlib.patches import FancyArrowPatch, Rectangle, Circle
from matplotlib.lines import Line2D


def panel(width, height):
    fig = plt.figure(figsize=(width, height))
    ax = fig.add_axes([0., 0., 1., 1.])
    ax.set(xlim=(0, width), ylim=(0, height))
    ax.set_axis_off()
    return fig, ax


def box(ax, x, y, w, Head, body, accent=INK, bg="#F1F5F8", h=.85):
    ax.add_patch(Rectangle((x-w/2, y-h/2), w, h, edgecolor=accent, lw=1.05,
                           facecolor=bg, zorder=2))
    ax.text(x, y+.159, Head, ha="center", va="center", fontsize=12, color=accent,
            weight="bold", zorder=3)
    ax.text(x, y-.165, body, ha="center", va="center", fontsize=10.2, color=INK, zorder=3)


def link(ax, pts, color=GRAY, ls="-"):
    x,y = zip(*pts)
    if len(pts) > 2:
        ax.plot(x[:-1], y[:-1], color=color, ls=ls, lw=1.25, zorder=1)
    ax.add_patch(FancyArrowPatch(pts[-2], pts[-1], arrowstyle="-|>", mutation_scale=13.,
                                 shrinkA=0, shrinkB=0., lw=1.25, color=color, ls=ls))


def label(ax, x, y, text, c=GRAY):
    ax.text(x, y, text, ha="center", va="center", fontsize=10.5, color=c,
            bbox={"facecolor": "white", "edgecolor": "none", "pad": .5}, zorder=3)


def ros(dest):
    fig, ax = panel(9., 4.04)
    xs = [1.2, 4.5, 7.8]
    w, a, b = 2.36, 3.56, 1.75
    for k, (head, body) in enumerate([
            ("静态地图", "全局障碍点云"), ("局部感知", "5 m 视距，约 12 Hz"),
            ("EGO-Planner", "栅格更新与局部重规划")]):
        box(ax, xs[k], a, w, head, body, INK)
    for k, (head, body) in enumerate([
            ("四旋翼动力学", "1 kHz 标称积分频率"), ("SO(3) 控制", "推力与姿态指令"),
            ("轨迹服务器", "100 Hz 位置指令")]):
        box(ax, xs[k], b, w, head, body)
    for i, name in enumerate(("全局云", "局部云")):
        mid=(xs[i]+xs[i+1])/2.
        link(ax, [(xs[i]+w/2, a), (xs[i+1]-w/2, a)])
        label(ax, mid, a+.205, name)
        link(ax, [(xs[i+1]-w/2, b), (xs[i]+w/2, b)])
        label(ax, mid-.21 if i==0 else mid+.22, b+.205, ["推力", "指令"][i])
    link(ax, [(7.8, a-.425), (7.8, b+.425)], GUARD)
    label(ax, 7.8, 2.65, "原版或等时平滑后的 B 样条", GUARD)
    ax.plot([1.2, 1.2, 5.98], [b-.425, .55, .55], color=BASE, lw=1.25)
    link(ax, [(4.5, .55), (4.5, b-.425)], BASE)
    link(ax, [(3.08, .55), (3.08, 2.54), (4.5, 2.54), (4.5, a-.425)], BASE)
    link(ax, [(5.98, .55), (5.98, 2.93), (6.86, 2.93), (6.86, a-.425)], BASE)
    label(ax, 4.5, .24, "里程计反馈与记录（标称 200 Hz）", BASE)
    save(fig, dest, "architecture")


def pipeline(dest):
    fig, ax = panel(9.1, 4.55)
    xs = [1.3, 4.35, 7.4]
    ys = [4.1, 2.42, .64]
    w = 2.55
    ops = [("上游局部轨迹", "保留原始控制点与时长"),
           ("整条曲线核验", "搜索已通过的最大余量"),
           ("确定可变控制点", "锁定端点与近障区间"),
           ("求解三轴增量", "导数分量约束与正则项"),
           ("检查候选轨迹", "收益、导数界、变化段"),
           ("更新或缩步", "最多将步长减半 5 次")]
    for i,(heading,detail) in enumerate(ops):
        row = int(i>=3)
        x = xs[(5-i) if row else i]
        box(ax, x, ys[row], w, heading, detail,
            GUARD if i in (2,3) else INK, "#E8F5F2" if i in (2,3) else "#F1F5F8")
    for i in range(2):
        link(ax, [(xs[i]+w/2,ys[0]), (xs[i+1]-w/2,ys[0])])
        link(ax, [(xs[i+1]-w/2,ys[1]), (xs[i]+w/2,ys[1])])
    link(ax, [(xs[2],ys[0]-.425), (xs[2],ys[1]+.425)])
    link(ax, [(xs[0],ys[1]-.425), (xs[0],ys[2]+.425)], GUARD)
    label(ax, xs[0],1.55,"全部通过",GUARD)
    box(ax, xs[0],ys[2],w,"采用新轨迹","不修改结点间隔与阶次",GUARD,"#E8F5F2")
    box(ax, xs[2],ys[2],w,"沿用原轨迹","交由原状态机继续处理",BASE,"#FFF1E9")
    link(ax, [(xs[0]+.94,ys[1]-.425),(xs[0]+.94,1.35),(xs[1],1.35),
              (xs[1],ys[2]),(xs[2]-w/2,ys[2])], BASE)
    link(ax, [(xs[2]+.95,ys[1]-.425), (xs[2]+.95,ys[2]+.425)], BASE)
    label(ax, 3.47,1.56,"步长用尽",BASE)
    label(ax, 6.82,1.53,"无可用增量",BASE)
    link(ax, [(xs[1],ys[0]-.425),(xs[1],3.26),(9.0,3.26),
              (9.0,ys[2]),(8.675,ys[2])],BASE, "--")
    label(ax, 5.55,3.26,"输入未通过",BASE)
    save(fig, dest, "procedure")


def split(b):
    m=(b[1:]+b[:-1])/2.
    c=(m[1:]+m[:-1])/2.
    z=(c[0]+c[1])/2.
    return [np.array([b[0],m[0],c[0],z]), np.array([z,c[1],m[2],b[-1]])]


def geometry(dest):
    fig, axes = plt.subplots(1,2,figsize=(8.55,3.3))
    fig.subplots_adjust(wspace=.09)
    b=np.array([[0.,.16],[.75,1.87],[2.12,2.25],[3.8,2.32]])
    u=np.linspace(0.,1.,251)[:,None]
    curve=np.hstack([(1.-u)**3,3*u*(1.-u)**2,3*u*u*(1.-u),u**3]) @ b
    for i,ax in enumerate(axes):
        ax.set(aspect="equal",xlim=(-.1,3.95),ylim=(-.02,2.56))
        ax.set_axis_off()
        ax.add_patch(Rectangle((2.39,.15),.97,.99,facecolor="#FCE2D1",edgecolor=BASE,lw=1))
        ax.text(2.875,.65,"占用区",color=BASE,fontsize=10.5,ha="center",va="center")
        for arr in ([b] if i==0 else split(b)):
            lo=arr.min(axis=0)
            wh=arr.max(axis=0)-lo
            ax.add_patch(Rectangle(lo,*wh,fill=True,facecolor=(.20,.48,.66,.075),edgecolor=GRAY,
                                   ls="--",lw=1.1))
            ax.plot(*arr.T, color=INK,ls=":",lw=1,marker="o",ms=4.6,mfc="white",mew=1.2,zorder=4)
        ax.plot(*curve.T, color=GUARD,lw=2.35,zorder=3)
        ax.text(.5,-.105,["（a）整段包围盒与占用区相交","（b）二分后两子段均通过检查"][i],
                transform=ax.transAxes,ha="center",va="center",fontsize=11.25,color=INK)
    fig.legend(handles=[Line2D([0],[0],color=GUARD,lw=2.4,label="三次曲线"),
                        Line2D([0],[0],color=INK,ls=":",lw=1,marker="o",ms=4.6,mfc="white",label="控制多边形"),
                        Line2D([0],[0],color=GRAY,lw=1.1,ls="--",label="轴对齐包围盒")],
               loc="upper center",ncol=3)
    save(fig,dest,"bezier")


def envelope(dest):
    fig, ax = plt.subplots(figsize=(6.8,3.3))
    u=np.array([.44,.65,.2])
    t=(np.sqrt(u.sum()**2+3*(1-u@u))-u.sum())/3
    b=u+t
    r=np.sqrt(1.-b[2]**2)
    ax.set_aspect("equal")
    ax.set(xlim=(-1.22,2.90),ylim=(-1.15,1.15))
    ax.set_axis_off()
    ax.add_patch(Circle((0,0),r,edgecolor=INK,facecolor="#F1F5F8",lw=1.2))
    ax.add_patch(Rectangle(-b[:2],* (2*b[:2]),edgecolor=GUARD,facecolor="#CCEAE5",lw=1.45))
    ax.add_patch(Rectangle(-u[:2],* (2*u[:2]),edgecolor=BASE,facecolor="none",lw=1.35,ls="--"))
    for p,text,xy in [([1.13,0],r"$x$",[1.16,.03]),([0,1.085],r"$y$",[-.15,1.045])]:
        link(ax, [(-np.array(p)),p], GRAY)
        ax.text(*xy,text,fontsize=13)
    for pt,c,pos,txt in [(b,GUARD,(1.55,.83),"扩张后的分量上界"),
                          (u,BASE,(1.55,.29),"原始分量绝对值"),
                          ([r,0.],INK,(1.55,-.29),"范数球的水平截面")]:
        ax.plot(pt[0],pt[1],"o",mfc=c,mec="white",ms=6,zorder=5)
        ax.annotate(txt, xy=pt[:2],xytext=pos,color=c,ha="left",va="center",fontsize=11,
                    arrowprops=dict(arrowstyle="-",lw=.95,color=c,shrinkB=4))
    ax.text(1.4,-.8,"示意条件",ha="left",va="center",color=GRAY,fontsize=10.4)
    ax.text(1.4,-1.02,r"$R=1,\ \ |z|=b_z$",ha="left",va="center",fontsize=12)
    save(fig,dest,"envelope")


if __name__ == "__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("--out",type=Path,default=ROOT/"results/figures")
    dest=ap.parse_args().out
    theme()
    for make in (ros, pipeline, geometry, envelope):
        make(dest)
