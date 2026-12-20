"""A slow-motion replay of a switch to braking and then back to the EGO solver."""
import cv2
import numpy as np

from chapter import LEFT, RIGHT, key, rule
from dense import _axes, _craft, _preview, _published, _shade, _Surface, _trace
from drawing import INK, MUTED, RULE, SERIES, WHITE, color, disc, label, mix, screen, stroke
from trajectory import Track


class Braking:
    seconds = 22.
    lead = .50
    horizon = 4.
    purple = color("D3AAFF")
    target = color("A0C9FC")

    @staticmethod
    def graph(t,v):
        return np.stack([1020.+201.*np.asarray(t),661.-141.*np.asarray(v)],axis=-1)

    def __init__(self,root,info):
        self.info=info
        self.begin,self.end=info["begin"],info["end"]
        self.actual=tr=Track(root/info["actual"],False,None,"goal")
        self.cmd=Track(root/info["cmd"],False,None,"goal")
        self.stamps,self.plans=_published((root/info["actual"]).parent)
        assert abs(self.stamps[info["id"]-1]-self.begin)<1.e-7
        assert abs(self.stamps[info["id"]]-self.end)<1.e-7
        assert abs(tr.duration-info["elapsed"])<1.e-6
        with np.load(root/info["cloud"]) as source:
            cloud=source["xyz"]
        cloud=cloud[(cloud[:,0]>=12.)&(cloud[:,0]<=20.)&(cloud[:,1]>=-3.)&
                    (cloud[:,1]<=6.)&(cloud[:,2]>=0.)&(cloud[:,2]<=1.55)]
        axes=_axes(-np.pi/2,83.)
        # Cross-fade adjacent height slices. Obstacles well above the
        # currently occupied passage should not obscure a top-down replay.
        self.slices={}
        height=tr.pos[tr.t<=self.horizon+.1,2]*10.
        for k in range(int(np.floor(height.min())),int(np.ceil(height.max()))+1):
            visible=cloud[np.abs(cloud[:,2]-k*.1)<=.250001]
            colors,shadows=_shade(visible,np.array([.24,-.42,.86],dtype=np.float32))
            self.view=view=_Surface(visible,colors,shadows,axes,axes[:2]@[16.42,1.61,.84],
                                    155.,820,674,close=True)
            self.slices[k]=view.image
        self.path=view.xy(tr.pos)
        self.left=np.searchsorted(tr.t,self.begin)
        self.right=np.searchsorted(tr.t,self.end)
        f=self.back=screen()
        label(f,"新障碍出现后的制动与转向",(LEFT,61),43,WHITE,True)
        label(f,"噪声 305 反向    /    垂向分层第 1 次飞行    /    0.2×",(RIGHT,61),27,MUTED,align="right")
        rule(f,116)
        key(f,953,190,"实测速率",SERIES[1],size=27)
        key(f,1203,190,"指令速率",self.target,size=27)
        key(f,1453,190,"制动轨迹生效",self.purple,size=27)
        label(f,"速率  (m/s)",(954,273),26,WHITE,True)
        left,right=[int(round(self.graph(t,0.)[0])) for t in (self.begin,self.end)]
        f[351:662,left:right]=mix(INK,self.purple,.165)
        for x in (left,right):
            stroke(f,[(x,344),(x,662)],self.purple,1)
        for v in (0,.5,1.,1.5,2.):
            y=self.graph(0.,v)[1]
            stroke(f,[(1020,y),(1824,y)],RULE,1)
            label(f,f"{v:.1f}",(999,y),22,MUTED,align="right")
        for t in (0,1,2,3,4):
            x=self.graph(t,0.)[0]
            stroke(f,[(x,351),(x,662)],RULE,1)
            label(f,str(t),(x,689),22,MUTED,align="center")
        label(f,"任务时间  (s)",(1422,732),23,MUTED,align="center")
        label(f,"接管",(left-11,332),23,self.purple,True,align="right")
        label(f,"切回反弹优化",(right+10,332),23,self.purple,True)
        self.lines=[]
        for item,c in ((self.cmd,self.target),(tr,SERIES[1])):
            ts=item.t[item.t<self.horizon]
            v=item.values[:len(ts)]
            self.lines.append((ts,self.graph(ts,v),c))
            stroke(f,self.lines[-1][1],mix(INK,c,.31),3)
        for j,(name,text) in enumerate([("开始制动",f"{self.begin:.3f} s"),
                                       ("重新选路",f"{self.end:.3f} s"),
                                       ("抵达时间",f"{tr.duration:.2f} s")]):
            x=(962,1257,1540)[j]
            label(f,name,(x,809),24,MUTED)
            label(f,text,(x,864),35,self.purple if j==0 else SERIES[1],True)
        label(f,"1 m",(LEFT+99,882),22,MUTED,align="center")
        stroke(f,[(LEFT+21,853),(LEFT+176,853)],MUTED,2)
        label(f,"随高度切换的点云俯视图",(LEFT+820,873),23,MUTED,align="right")
        rule(f,918)
        label(f,"第 5 条样条先减速，第 6 条样条引导无人机转向另一侧。",(LEFT,960),30,WHITE,True)
        label(f,"实线为已飞路线，虚线为当前规划。右图的紫色区间对应制动样条生效的时间。",(LEFT,1016),25,MUTED)

    def at(self,elapsed):
        f=self.back.copy()
        t=np.clip((elapsed-self.lead)*.2,0.,self.horizon)
        v=self.view
        pos,vel,axes=self.actual.sample(t)
        z10=10.*pos[2]
        lower,upper=int(np.floor(z10)),int(np.ceil(z10))
        pane=cv2.addWeighted(self.slices[lower],1.-(z10-lower),self.slices[upper],z10-lower,0.)
        label(f,f"机体高度  {pos[2]:.2f} m",(LEFT+239,873),23,WHITE,True)
        i=np.searchsorted(self.actual.t,t)
        pt=v.xy(pos)
        j=np.searchsorted(self.stamps,t,side="right")-1
        braking=self.begin<=t<self.end
        if j>=0:
            _preview(pane,self.plans[j],t-self.stamps[j],v,np.zeros(2),self.purple if braking else self.target)
        trace=_trace(self.path,i,pt)
        stroke(pane,trace,INK,10)
        stroke(pane,trace,SERIES[1],5)
        if i>self.left:
            span=self.path[self.left:min(i,self.right)]
            stroke(pane,span,self.purple,6)
        _craft(pane,pos,axes,v,np.zeros(2),t,self.purple if braking else SERIES[1])
        f[154:828,LEFT:LEFT+820]=pane
        x=self.graph(t,0.)[0]
        stroke(f,[(x,351),(x,662)],WHITE,1)
        for track,(ts,curve,c) in zip((self.cmd,self.actual),self.lines):
            if t<ts[0]:
                continue
            k=np.searchsorted(ts,t)
            cursor=self.graph(t,track.value(t))
            stroke(f,_trace(curve,k,cursor),c,4)
            disc(f,cursor,7,c)
        label(f,f"{t:.2f} s",(RIGHT,273),29,WHITE,True,align="right")
        label(f,f"当前速率  {np.linalg.norm(vel):.2f} m/s",(1247,273),25,SERIES[1],True)
        return f
