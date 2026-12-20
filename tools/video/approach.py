"""One actual approach and one offline cubic fit from the same reference state."""
import json
import numpy as np
from scipy.interpolate import BSpline

from chapter import LEFT, RIGHT, key, rule
from dense import _axes, _craft, _shade, _Surface, _trace
from drawing import INK, MUTED, RULE, SERIES, WHITE, color, disc, label, marker, mix, screen, stroke
from trajectory import Track


class Approach:
    lead = .95
    special = color("D3AAFF")

    def __init__(self, root, info):
        probe = json.loads((root/info["probe"]).read_text())[info["scene"]]
        test = next(x for x in probe if x["run"] == info["run"] and x["id"] == info["id"])
        q,h = np.array(test["controls"]),test["h"]
        curve = BSpline(np.arange(-3,len(q)+1)*h,q,3)
        self.start = test["t"]
        self.actual = tr = Track(root/info["actual"],False,None,"goal")
        self.horizon = tr.duration-self.start
        self.seconds = self.horizon+self.lead+2.6
        self.goal = np.asarray(info["goal"])
        self.t0 = np.r_[0.,tr.t[tr.t>self.start]-self.start]
        xyz = np.vstack([tr.sample(self.start)[0],tr.pos[tr.t>self.start]])
        self.t1 = np.linspace(0.,h*(len(q)-3),501)
        p1 = curve(self.t1)
        assert np.linalg.norm(p1[-1]-self.goal) < 1.e-6
        with np.load(root/info["cloud"]) as source:
            cloud = source["xyz"]
        cloud = cloud[(cloud[:,0] >= 9.) & (cloud[:,1]>=-2.) & (cloud[:,1]<=11.) & (cloud[:,2]>=0.)]
        axes = _axes(.0, 77.)
        colors, shadows = _shade(cloud, np.array([-.37,-.27,.86],dtype=np.float32))
        view = self.view = _Surface(cloud,colors,shadows,axes,axes[:2]@[16.22,4.34,.87],
                                    98.,820,674,close=True)
        self.actual_xy = view.xy(xyz)
        self.option_xy = view.xy(p1)
        self.paths = (self.actual_xy,self.option_xy)
        self.dist = [np.linalg.norm(p-self.goal,axis=1) for p in (xyz,p1)]
        self.charts = [self.graph(t,d) for t,d in zip((self.t0,self.t1),self.dist)]
        f = self.background = screen()
        label(f, "终点附近的绕行    /    噪声 305", (LEFT,61),43,WHITE,True)
        label(f, "转弯引导版第 3 次飞行    /    局部放大    /    1×", (RIGHT,61),27,MUTED,align="right")
        rule(f,116)
        self.map_origin=np.array([LEFT,154])
        self.background[154:828,LEFT:LEFT+820]=view.image
        key(f,958,190,"已飞路线",SERIES[1],size=28)
        key(f,1289,190,"短路径试算",self.special,size=28)
        label(f,"距目标的距离  (m)",(959,276),26,WHITE,True)
        for d in (0,2,4,6):
            y = self.graph(0.,d)[1]
            stroke(f,[(1022,y),(1824,y)],RULE,1)
            label(f,str(d),(995,y),22,MUTED,align="right")
        for dt in (0,3,6,9,12):
            x=self.graph(dt,0.)[0]
            stroke(f,[(x,355),(x,668)],RULE,1)
            label(f,str(dt),(x,696),22,MUTED,align="center")
        label(f,"自第 43 次规划起经过的时间  (s)",(1423,742),23,MUTED,align="center")
        for line,tint in zip(self.charts,(SERIES[1],self.special)):
            stroke(f,line,mix(INK,tint,.30),3)
        for j,(name,text) in enumerate([("短路径长度",f"{info['length']:.2f} m"),
                                        ("样条时长",f"{self.t1[-1]:.2f} s"),
                                        ("最小中心净距",f"{100*info['min_distance']:.2f} cm")]):
            x=(960,1248,1530)[j]
            label(f,name,(x,814),24,MUTED)
            label(f,text,(x,871),36,self.special,True)
        label(f,"1 m",(LEFT+80,878),22,MUTED,align="center")
        stroke(f,[(LEFT+31,852),(LEFT+129,852)],MUTED,2)
        label(f,"俯视图    /    完整点云",(LEFT+820,869),24,MUTED,align="right")
        rule(f,918)
        label(f,info["caption"],(LEFT,966),30,WHITE,True,limit=1750)
        label(f,"紫线是离线求解的候选轨迹，沿用第 43 条参考样条的起始位置、速度和加速度。",(LEFT,1026),25,MUTED)

    @staticmethod
    def graph(t,d):
        return np.stack([1022.+802.*np.asarray(t)/12.,668.-51.*np.asarray(d)],axis=-1)

    def at(self, elapsed):
        f = self.background.copy()
        t = np.clip(elapsed-self.lead,0.,self.horizon)
        xy = self.map_origin
        marker(f,self.view.xy(self.goal)+xy,True)
        for i, (ts,tint) in enumerate(((self.t0,SERIES[1]),(self.t1,self.special))):
            now = min(t,ts[-1])
            k = np.searchsorted(ts,now)
            pt = np.array([np.interp(now,ts,c) for c in self.paths[i].T])
            line = _trace(self.paths[i],k,pt)+xy
            stroke(f,line,INK,9)
            stroke(f,line,tint,5)
            if i:
                disc(f,pt+xy,8,tint)
            d = np.interp(now,ts,self.dist[i])
            v = self.graph(now,d)
            stroke(f,_trace(self.charts[i],k,v),tint,4)
            disc(f,v,7,tint)
            label(f,f"{d:.2f} m",((1158,1535)[i],190),26,tint,True)
        pos,_,axes=self.actual.sample(t+self.start)
        _craft(f,pos,axes,self.view,-xy,t+self.start,SERIES[1])
        label(f,f"{t+self.start:.2f} s",(RIGHT,276),28,WHITE,True,align="right")
        return f
