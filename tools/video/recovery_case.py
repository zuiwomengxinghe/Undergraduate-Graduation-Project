"""Show one archived rescue trajectory and the two independent coverage checks."""
from types import SimpleNamespace

import numpy as np

from chapter import LEFT, RIGHT, rule
from drawing import (MUTED, RULE, SERIES, WHITE, Flight, View, camera_angles,
                     disc, label, screen, stroke)
from trajectory import Track


class RecoveryCase:
    def __init__(self, root, data):
        self.track = tr = Track(root/data["path"], True, data["dt"], "first")
        self.seconds = tr.duration/.75+3.2
        scene = SimpleNamespace(tracks=(tr,), vertical=False, start=np.asarray(data["start"]),
                                goal=np.asarray(data["goal"]), boxes=np.asarray(data["boxes"]))
        view = View(scene, (62,164,1150,805), *camera_angles(scene))
        self.flight = Flight(view, tr, SERIES[1])
        f = self.background = screen()
        title = "后备规划    /    随机柱林 " + data["id"].split("_")[-1]
        label(f, title, (LEFT,70), 44, WHITE, True)
        label(f, "局部轨迹    /    0.75×", (RIGHT,70), 27, MUTED, align="right")
        rule(f,127)
        view.draw(f)
        self.guide = view.project(data["guide"])
        # Show the path skeleton and the fitted solution on the same projected map.
        for a, b in zip(self.guide[:-1], self.guide[1:]):
            divisions = max(1,int(np.ceil(np.linalg.norm(b-a)/18)))
            for k in range(divisions):
                stroke(f, [a+(b-a)*k/divisions, a+(b-a)*(k+.55)/divisions], MUTED, 2)
        for p in self.guide[1:-1]:
            disc(f,p,5,MUTED)
        label(f, "原版在本题未生成轨迹", (1190,205), 34, SERIES[0], True)
        label(f, "搜索绕行路线，沿折线拟合三次 B 样条。", (1190,273), 26, WHITE)
        label(f, "转弯处增加控制点，再按导数上界调整时长。", (1190,319), 26, WHITE)
        stroke(f,[(1190,373),(RIGHT,373)], RULE,1)
        for i,(k,v) in enumerate((("行程",f"{tr.length[-1]:.2f} m"),
                                  ("时长",f"{tr.duration:.2f} s"),
                                  ("最小中心净距",f"{data['gap']:.3f} m"))):
            x = [1190,1397,1598][i]
            label(f, k, (x,432), 25, MUTED)
            label(f, v, (x,495), 39, WHITE, True)
        label(f, "通过端点和全段几何检查的任务数", (1190,610), 30, WHITE, True)
        for i, item in enumerate(data["groups"]):
            y=692+i*81
            label(f,item["title"],(1190,y),28,MUTED)
            start, stop = 1337, 1614
            split = start + (stop-start)*item["kept"]/item["n"]
            stroke(f,[(start,y),(stop,y)],RULE,15)
            stroke(f,[(start,y),(split,y)],SERIES[0],15)
            stroke(f,[(split+5,y),(stop,y)],SERIES[1],15)
            label(f,f"{item['kept']} → {item['valid']}", (RIGHT,y),31,WHITE,True,"right")
        rule(f,868)
        label(f, data["caption"],(LEFT,935),30,WHITE,limit=1750)
        label(f,"虚线表示搜索得到的引导路径，实线表示后备规划生成的轨迹。",(LEFT,1004),25,MUTED)
        label(f,"每组 500 项，按独立任务计数。",(RIGHT,1004),25,MUTED,align="right")

    def at(self, elapsed):
        t = np.clip(.75*(elapsed-.8),0.,self.track.duration)
        f = self.background.copy()
        self.flight.draw(f,t,1.32)
        z = np.interp(t,self.track.t,self.track.pos[:,2])
        label(f,f"飞行高度  {z:.2f} m",(LEFT,820),25,WHITE)
        label(f,f"{t:.2f}  /  {self.track.duration:.2f} s",(1089,820),25,MUTED,align="right")
        return f
