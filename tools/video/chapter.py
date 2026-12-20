"""Composition of the title, simulator capture, paired replays and results."""

import cv2
import numpy as np

from drawing import (DIM, INK, MUTED, RULE, SERIES, W, WHITE, Flight, View,
                     camera_angles, color, disc, label, lines, marker, mix, polygon,
                     screen, stroke)


LEFT, RIGHT = 76, W-76


def rule(frame, y):
    stroke(frame, [(LEFT, y), (RIGHT, y)], RULE, 1)


def key(frame, x, y, text, tint, limit=280, size=27):
    stroke(frame, [(x, y), (x+33, y)], tint, 5)
    label(frame, text, (x+50, y), size, tint, True, limit=limit)


def _step(ideal):
    base = 10**np.floor(np.log10(ideal))
    return next(k*base for k in (1, 2, 2.5, 5, 10) if k*base >= ideal)


class Chart:
    """Cache the chart twice, then wipe the bright version with the time cursor."""

    left, right = 152, 1718
    top, bottom = 783, 982

    def __init__(self, frame, scene, method):
        self.scene = scene
        self.unit = "m/s³" if scene.local else "m/s"
        title = "加加速度模长" if scene.local else "速度模长"
        label(frame, f"{title}  ({self.unit})", (LEFT, 722), 29, WHITE, True)
        if scene.cost is not None:
            text = "加加速度平方积分 J"
            if scene.cost[0] > 0:
                diff = 100*(scene.cost[1]/scene.cost[0]-1)
                text += f"  {diff:+.1f}%" if abs(diff) >= .05 else "  变化小于 0.05%"
            label(frame, text, (408, 722), 23, MUTED, limit=433)
        key(frame, 899, 722, "EGO-Planner", SERIES[0], size=24)
        key(frame, 1394, 722, method, SERIES[1], 216, 24)
        data = [track.chart() for track in scene.tracks]
        self.peaks = [max(v) for _, v in data]
        vmax = max(self.peaks)
        step_y = _step(max(vmax, .01)/5)
        count = max(2, int(np.ceil(vmax/step_y)))
        self.yscale = (self.bottom-self.top)/(count*step_y)
        self.xscale = (self.right-self.left)/scene.duration
        for i in range(count+1):
            y = self.bottom - i*step_y*self.yscale
            stroke(frame, [(self.left, y), (self.right, y)], RULE, 1)
            label(frame, f"{i*step_y:g}", (self.left-18, y), 23, MUTED, align="right",
                  limit=96)
        for t in np.arange(0, scene.duration+1e-8, _step(scene.duration/8)):
            x = self.left + t*self.xscale
            stroke(frame, [(x, self.top), (x, self.bottom)], RULE, 1)
            label(frame, f"{t:g}", (x, self.bottom+39), 23, MUTED, align="center")
        label(frame, "时间 (s)", (RIGHT, self.bottom+39), 23, MUTED, align="right")
        self.region = slice(self.top-5, self.bottom+6)
        self.full = frame[self.region].copy()
        for i, (times, values) in enumerate(data):
            pts = np.column_stack((
                self.left + times*self.xscale,
                self.bottom - values*self.yscale - self.region.start))
            stroke(frame[self.region], pts, mix(INK, SERIES[i], .25), 2)
            stroke(self.full, pts, SERIES[i], 5 if i == 0 else 3)

    def draw(self, frame, t):
        x = self.left + self.xscale*t
        end = int(np.ceil(x))+1
        frame[self.region, :end] = self.full[:, :end]
        stroke(frame, [(x, self.top-10), (x, self.bottom+8)], MUTED, 1)
        for i, track in enumerate(self.scene.tracks):
            if t < track.t[0]:
                label(frame, "等待采样", (1286 if i == 0 else RIGHT, 722), 25, WHITE,
                      align="right")
                continue
            value = track.value(min(t, track.duration))
            sx = self.left + self.xscale*min(t, track.duration)
            pt = (sx, self.bottom - self.yscale*value)
            disc(frame, pt, 10 if i == 0 else 6, INK)
            disc(frame, pt, 8 if i == 0 else 5, SERIES[i])
            text = f"{value:.2f} {self.unit}" if t < track.duration else "记录结束"
            if t >= self.scene.duration:
                text = f"峰值  {self.peaks[i]:.2f}"
            label(frame, text, (1286 if i == 0 else RIGHT, 722), 25, WHITE,
                  align="right", limit=158)


class Intro:
    seconds = 6.2

    def __init__(self, doc, first, cloud=None):
        frame = self.frame = screen()
        stroke(frame, [(LEFT, 198), (LEFT+69, 198)], SERIES[1], 4)
        label(frame, "本科毕业设计    /    轨迹规划仿真", (LEFT+91, 198), 26, MUTED)
        title = doc["title"].replace("的无人机", "的\n无人机")
        for i, text in enumerate(lines(title, 68, 854, max_lines=3)):
            label(frame, text, (LEFT, 324+105*i), 70, WHITE, True, limit=854)
        for i, text in enumerate(lines(doc.get("intro", ""), 32, 823, max_lines=3)):
            label(frame, text, (LEFT, 623+54*i), 32, MUTED)
        key(frame, LEFT, 818, "原版 EGO-Planner", SERIES[0])
        key(frame, 445, 818, "点云引导与约束平滑", SERIES[1], 411)
        rule(frame, 934)
        label(frame, "点云、里程计与实际下发的局部样条同步回放",
              (LEFT, 994), 24, MUTED)
        label(frame, "场景预览    /    随机柱环 360" if cloud else f"场景预览    /    {first.name}", (RIGHT, 994), 24, MUTED,
              align="right", limit=780)
        self.cloud = cloud
        self.scene = first
        self.target = np.array(camera_angles(first))
        self.end_frame = frame.copy()
        self.flight = self.map_frame(self.end_frame, self.target)

    def map_frame(self, frame, angles):
        view = View(self.scene, (947, 163, 1843, 862), *angles)
        view.draw(frame, compass=False)
        return Flight(view, self.scene.tracks[1], SERIES[1])

    def at(self, elapsed):
        if self.cloud:
            frame = self.frame.copy()
            stage = np.clip(elapsed/self.seconds,0.,1.)*.64+.14
            f = self.cloud.at(self.cloud.lead + self.cloud.duration*stage/self.cloud.speed)
            x,y,w,h = self.cloud.hero
            shot = f[y+74:y+h-70,x:x+w]
            screen_w = 917
            image = cv2.resize(shot, (screen_w,round(screen_w*shot.shape[0]/w)), interpolation=cv2.INTER_AREA)
            yy=537-image.shape[0]//2
            frame[yy:yy+image.shape[0],RIGHT-screen_w:RIGHT]=image
            return frame
        # Move smoothly from an oblique overview to the same angle as the replay.
        if elapsed < 2.2:
            u = elapsed/2.2
            u = u*u*(3-2*u)
            frame = self.frame.copy()
            flight = self.map_frame(frame, np.array([21, 38])*(1-u) + self.target*u)
        else:
            frame, flight = self.end_frame.copy(), self.flight
        t = flight.track.duration*np.clip((elapsed-.36)/(self.seconds-1.2), 0, 1)
        flight.draw(frame, t, 1.48)
        return frame


class Capture:
    """Display a real RViz image or clip without changing its aspect ratio."""

    def __init__(self, root, doc):
        self.video = None
        self.image = None
        names = doc["rviz"] if isinstance(doc["rviz"], list) else [doc["rviz"]]
        self.paths = [root / name for name in names]
        for path in self.paths:
            if not path.is_file():
                raise FileNotFoundError(path)
        path = self.paths[0]
        self.index = -1
        if len(self.paths) > 1:
            self.interval = float(doc.get("rviz_interval", 1.0))
            if self.interval <= 0 or not np.isfinite(self.interval):
                raise ValueError("rviz_interval 必须为正")
            self.seconds = len(names)*self.interval
        elif path.suffix.lower() in (".mp4", ".avi", ".mkv", ".mov", ".webm"):
            self.video = cv2.VideoCapture(str(path))
            self.fps = self.video.get(cv2.CAP_PROP_FPS)
            self.count = int(self.video.get(cv2.CAP_PROP_FRAME_COUNT))
            if self.fps <= 0 or self.count <= 0:
                raise ValueError(f"无法读取视频 {path}")
            self.seconds = self.count/self.fps
        else:
            self.image = cv2.imread(str(path))
            if self.image is None:
                raise ValueError(f"无法读取图片 {path}")
            self.seconds = 5.4
        frame = self.frame = screen()
        label(frame, "RViz 仿真画面", (LEFT, 60), 41, WHITE, True)
        if len(names) == 1:
            source = "运行录像" if self.video else "运行截图"
            label(frame, source, (RIGHT, 60), 26, MUTED, align="right")
        rule(frame, 108)
        label(frame, doc.get("rviz_caption", ""), (W//2, 1018), 28, MUTED,
              align="center", limit=1720)
        if self.image is not None:
            self.paste(frame)

    def paste(self, frame):
        h, w = self.image.shape[:2]
        s = min((W-2*LEFT)/w, 827/h)
        image = cv2.resize(self.image, None, fx=s, fy=s,
                           interpolation=cv2.INTER_AREA if s < 1 else cv2.INTER_CUBIC)
        h, w = image.shape[:2]
        x, y = (W-w)//2, 548-h//2
        frame[y:y+h, x:x+w] = image

    def source(self, elapsed):
        if len(self.paths) > 1:
            target = min(len(self.paths)-1, int(elapsed/self.interval))
            if target != self.index:
                self.image = cv2.imread(str(self.paths[target]))
                if self.image is None:
                    raise ValueError(f"无法读取图片 {self.paths[target]}")
                self.index = target
            return self.image
        if not self.video:
            return self.image
        target = min(int(elapsed*self.fps), self.count-1)
        if target < self.index:
            self.video.set(cv2.CAP_PROP_POS_FRAMES, target)
            self.index = target-1
        while self.index < target:
            ok, self.image = self.video.read()
            if not ok:
                raise ValueError(f"RViz 录像第 {self.index+1} 帧无法解码")
            self.index += 1
        return self.image

    def at(self, elapsed):
        if self.video is None and len(self.paths) == 1:
            return self.frame
        self.source(elapsed)
        frame = self.frame.copy()
        self.paste(frame)
        if len(self.paths) > 1:
            title = f"定时截图    {self.index+1} / {len(self.paths)}"
            label(frame, title, (RIGHT, 60), 26, MUTED, align="right")
        return frame

    def close(self):
        if self.video is not None:
            self.video.release()


class PairedCapture:
    """Independent native RViz runs. Align by clip start only, never by telemetry."""
    def __init__(self, root, doc):
        self.sources = [Capture(root, {**doc, "rviz": name}) for name in doc["rviz_pair"]]
        if len(self.sources) != 2:
            raise ValueError("rviz_pair 需要两组画面")
        self.seconds = max(s.seconds for s in self.sources) + .75
        frame = self.frame = screen()
        films = all(s.video is not None for s in self.sources)
        label(frame, "交错立柱    /    RViz 闭环仿真", (LEFT, 65), 42, WHITE, True)
        source = "独立录制    /    原速播放" if films else "独立录制    /    定时截图"
        label(frame, source, (RIGHT, 65), 26, MUTED, align="right")
        rule(frame, 121)
        for i, name in enumerate(["原版 EGO-Planner", doc["method"]]):
            key(frame, LEFT+904*i, 182, name, SERIES[i], 700, 31)
        rule(frame, 769)
        key(frame, LEFT, 836, "样条控制点连线", color("FF5F60"), size=26)
        key(frame, LEFT+458, 836, "原版飞行轨迹", SERIES[0], size=26)
        key(frame, LEFT+888, 836, "改进版飞行轨迹", SERIES[1], size=26)
        key(frame, LEFT+1358, 836, "障碍点云与膨胀体素", color("96B9D4"), size=26)
        label(frame, "机载感知范围为 5 m。飞行中，规划器根据局部点云反复更新前方的参考轨迹。",
              (LEFT, 927), 30, WHITE)
        label(frame, "上方是两次独立录屏。接下来的轨迹回放以发布目标的时刻为共同起点。",
              (LEFT, 997), 26, MUTED)

    def at(self, elapsed):
        frame = self.frame.copy()
        for i, video in enumerate(self.sources):
            src = video.source(elapsed)
            h, w = src.shape[:2]
            ratio = min(864/w, 501/h)
            out = cv2.resize(src, None, fx=ratio, fy=ratio, interpolation=cv2.INTER_AREA)
            h, w = out.shape[:2]
            x, y = LEFT+904*i+(864-w)//2, 483-h//2
            frame[y:y+h, x:x+w] = out
        return frame

    def close(self):
        for s in self.sources:
            s.close()


class ForestCapture(PairedCapture):
    """Stack synchronized playback clocks for two independent RViz recordings."""
    def __init__(self, root, doc):
        data = {**doc, "rviz_interval": 3.8}
        self.sources = [Capture(root, {**data, "rviz": name}) for name in doc["rviz_forest"]]
        if len(self.sources) != 2:
            raise ValueError("rviz_forest 需要两组画面")
        films = all(s.video is not None for s in self.sources)
        self.rate = 1.55 if films else 1.
        self.seconds = max(s.seconds for s in self.sources)/self.rate + .72
        frame = self.frame = screen()
        label(frame, "柱环 320    /    RViz 规划过程", (LEFT, 61), 42, WHITE, True)
        label(frame, "独立录制    /    "+("1.55 倍速" if films else "定时截图"),
              (RIGHT, 61), 27, MUTED, align="right")
        rule(frame, 111)
        for i, name in enumerate(["原版 EGO-Planner", "点云引导与转弯拟合"]):
            key(frame, LEFT, 158+443*i, name, SERIES[i], 680, 30)
        key(frame, RIGHT-329, 158, "样条控制点连线", color("FF6969"), size=26)
        label(frame, "感知范围 5 m    /    起终点相距 36 m",
              (RIGHT, 601), 25, MUTED, align="right")
        label(frame, "两组画面均取自原始录屏的中央区域。红线随局部规划更新，橙色和绿色轨迹来自仿真里程计。"
              if films else "定时截图取自两次独立飞行。红线连接当前样条的控制点，橙色和绿色轨迹来自仿真里程计。",
              (LEFT, 1040), 26, WHITE)

    def at(self, elapsed):
        frame = self.frame.copy()
        for i, video in enumerate(self.sources):
            src = video.source(elapsed*self.rate)
            h, w = src.shape[:2]
            # Crop the central strip symmetrically. Preserve the physical aspect ratio.
            width, height = RIGHT-LEFT, 364
            crop_width = min(int(.97*w), round(h*width/height))
            crop_height = round(crop_width*height/width)
            x, y = (w-crop_width)//2, round(.512*h-.5*crop_height)
            y = min(h-crop_height, max(0,y))
            src = src[y:y+crop_height,x:x+crop_width]
            roi = cv2.resize(src,(width,height),interpolation=cv2.INTER_CUBIC)
            top = 191+443*i
            frame[top:top+height,LEFT:RIGHT] = roi
        return frame


class Elevation:
    """Side projection for climbs and descents, with a marked obstacle slice."""

    def __init__(self, frame, scene, index, x):
        track = scene.tracks[index]
        self.track = track
        self.tint = SERIES[index]
        # Use one physical plane for the boxes. All trajectories are projected
        # along y, not clipped to the plane. This inset is not a collision test.
        cut = scene.cut_y
        boxes = scene.boxes[(scene.boxes[:, 1] <= cut) & (scene.boxes[:, 4] >= cut)]
        xs = np.concatenate([a.pos[:, 0] for a in scene.tracks] +
                            [boxes[:, 0], boxes[:, 3], [scene.start[0], scene.goal[0]]])
        zs = np.concatenate([a.pos[:, 2] for a in scene.tracks] + [boxes[:, 5]])
        x0, x1 = x+147, x+838
        self.sx = (x1-x0)/(np.ptp(xs)+.6)
        self.ox = x0-(xs.min()-.3)*self.sx
        top = max(2, int(np.ceil(max(zs)+.08)))
        self.sz = 104/top
        label(frame, "侧视投影", (x+3, 519), 20, MUTED)
        label(frame, "高度 (m)", (x+3, 561), 20, MUTED)
        for z in range(0, top+1, max(1, int(np.ceil(top/3)))):
            y = 588 - z*self.sz
            label(frame, z, (x0-16, y), 18, DIM, align="right")
            stroke(frame, [(x0, y), (x1, y)], RULE)
        for box in boxes:
            a, b = box[[0, 3]]*self.sx + self.ox
            c, d = 588 - box[[2, 5]]*self.sz
            polygon(frame, [(a, c), (a, d), (b, d), (b, c)], color("485F74"),
                    color("8DA5BB"))
        self.path = np.column_stack((self.ox + track.pos[:, 0]*self.sx,
                                     588 - track.pos[:, 2]*self.sz))

    def draw(self, frame, t):
        n = np.searchsorted(self.track.t, t, side="right")
        point = np.array([np.interp(t, self.track.t, col) for col in self.path.T])
        stroke(frame, np.vstack([self.path[:n], point]), self.tint, 3)
        disc(frame, point, 6, self.tint)
        disc(frame, point, 3, WHITE)
        return (588-point[1])/self.sz


class Replay:
    lead = .65

    def __init__(self, scene, number, method):
        frame = self.frame = screen()
        self.scene = scene
        self.seconds = self.lead + scene.duration/scene.speed + 2.1
        label(frame, f"{number:02d}", (LEFT, 60), 34, DIM, True)
        stroke(frame, [(146, 40), (146, 80)], RULE, 2)
        label(frame, scene.name, (175, 59), 42, WHITE, True, limit=715)
        source = "局部规划  /  参考轨迹回放" if scene.local else "ROS 闭环仿真  /  里程计回放"
        label(frame, source, (1314, 60), 25, MUTED, align="right")
        label(frame, f"{scene.speed:g}×", (1449, 60), 25, MUTED, align="right", limit=115)
        rule(frame, 109)
        self.flights, self.elevations = [], []
        angles = camera_angles(scene)
        for i, track in enumerate(scene.tracks):
            x = LEFT+925*i
            key(frame, x, 159, method if i else "原版 EGO-Planner", SERIES[i], 312, 29)
            bottom = 456 if scene.vertical else 597
            view = View(scene, (x-5, 191, x+848, bottom), *angles)
            view.draw(frame)
            self.flights.append(Flight(view, track, SERIES[i]))
            if scene.vertical:
                self.elevations.append(Elevation(frame, scene, i, x))
        stroke(frame, [(960, 145), (960, 594)], RULE)
        marker(frame, (LEFT+12, 634))
        label(frame, "起点", (LEFT+36, 634), 23, MUTED)
        marker(frame, (LEFT+132, 634), True)
        label(frame, "目标点", (LEFT+157, 634), 23, MUTED)
        guide = "底面网格间距 1 m"
        if scene.vertical:
            guide += f"    /    侧视图中障碍物取 y = {scene.cut_y:g} m 截面"
        label(frame, guide, (LEFT+285, 634), 23, MUTED)
        origin = "目标发布时刻" if scene.origin == "goal" else "各自首个样本"
        note = scene.note or f"两条轨迹按{origin}对时，使用相同的空间比例和回放速度。"
        label(frame, note, (RIGHT, 634), 24, MUTED, align="right",
              limit=815 if scene.vertical else 1200)
        rule(frame, 676)
        self.plot = Chart(frame, scene, method)

    def at(self, elapsed):
        frame = self.frame.copy()
        t = np.clip((elapsed-self.lead)*self.scene.speed, 0, self.scene.duration)
        label(frame, f"{t:.2f}  /  {self.scene.duration:.2f} s", (RIGHT, 59), 33,
              WHITE, True, align="right", limit=344)
        for i, flight in enumerate(self.flights):
            x = LEFT + 925*i
            if t < flight.track.t[0]:
                label(frame, "等待采样", (x+841, 159), 23, MUTED, align="right")
                continue
            speed, dist = flight.draw(frame, t)
            if self.scene.vertical:
                height = self.elevations[i].draw(frame, t)
                value = f"高度  {height:.2f} m"
            elif self.scene.local:
                value = f"速度  {speed:.2f} m/s"
            else:
                length = np.interp(t, flight.track.t, flight.track.length)
                value = f"已飞  {length:.2f} m"
            if t >= flight.track.duration:
                value = f"记录时长  {flight.track.duration:.2f} s"
            label(frame, value, (x+545, 159), 23, MUTED, align="right", limit=180)
            if self.scene.cost is not None:
                metric = f"全段 J  {self.scene.cost[i]:.2f} m²/s⁵"
            else:
                metric = f"距目标  {dist:.2f} m"
            label(frame, metric, (x+841, 159), 24, WHITE, align="right", limit=275)
        self.plot.draw(frame, t)
        return frame


class Method:
    """Reveal the two logged solutions without interpolating fictitious plans."""
    seconds = 11.4

    def __init__(self, scene, data):
        q, r = (np.asarray(data[m]) for m in ("baseline", "improved"))
        delta = np.linalg.norm(q-r, axis=1)*100
        if q.shape != r.shape or np.any(delta[:3]) or np.any(delta[-3:]):
            raise ValueError("本方法要求首尾各三个控制点完全相同")
        frame = self.frame = screen()
        label(frame, "同一条局部轨迹，哪些控制点变了？", (LEFT, 74), 44, WHITE, True)
        label(frame, scene.name+"    /    俯视投影", (RIGHT, 74), 26, MUTED, align="right")
        rule(frame, 137)
        key(frame, LEFT, 206, "原版轨迹", SERIES[0])
        key(frame, 342, 206, "平滑后轨迹", SERIES[1])
        disc(frame, (648,206), 7, WHITE)
        label(frame, "未变控制点", (674,206), 26, WHITE)
        disc(frame, (922,206), 7, SERIES[1], 2)
        label(frame, "调整后控制点", (949,206), 26, SERIES[1])
        self.scene = scene

        def project(x):
            return np.asarray(x)[..., :2]*[141,-141]+[631,511]

        for i in range(-3,4):
            stroke(frame,project([[i,-.62],[i,1.75]]), RULE, 1)
        for i in range(2):
            stroke(frame,project([[-3.82,i],[3.82,i]]), RULE, 1)
        for x0,y0,_,x1,y1,_ in scene.boxes:
            polygon(frame,project([[x0,y0],[x1,y0],[x1,y1],[x0,y1]]),
                    color("293F54"),color("7094B0"))
            label(frame,"立柱",project([(x0+x1)/2,(y0+y1)/2]),25,MUTED,align="center")
        stroke(frame,project(scene.tracks[0].pos), SERIES[0], 4)
        for p in project(q):
            disc(frame,p,4,SERIES[0])
        for i,(head,note) in enumerate([
                ("固定时长与端点状态", "首尾各三个控制点保持不动。"),
                ("保护近障区间", "锁定余量不足区间的控制点。"),
                ("降低加加速度平方积分", "约束导数并复查变化段的净距。")]):
            x, y = 1222, 239+i*148
            label(frame, f"0{i+1}",(x,y),26,SERIES[1],True)
            label(frame, head,(x+67,y),31,WHITE,True)
            label(frame, note,(x+67,y+52),26,MUTED)
        rule(frame,668)
        label(frame,"控制点三维位移", (LEFT,730),30,WHITE,True)
        label(frame,f"最大位移 {delta.max():.1f} cm    /    轨迹时长保持为 {scene.duration:.2f} s",
              (RIGHT,730),26,MUTED,align="right")
        self.updated = frame.copy()
        stroke(self.updated,project(scene.tracks[1].pos), SERIES[1], 4)
        for p,new,d in zip(project(q),project(r),delta):
            if d < 1.e-7:
                disc(frame,p,6,INK)
                disc(frame,p,4,WHITE)
                disc(self.updated,p,6,INK)
                disc(self.updated,p,4,WHITE)
            else:
                stroke(self.updated,[p,new],MUTED,1)
                disc(self.updated,new,6,INK)
                disc(self.updated,new,6,SERIES[1],2)
        for canvas in (frame,self.updated):
            stroke(canvas,[(LEFT,950),(RIGHT,950)],RULE,2)
            for i,(x,d) in enumerate(zip(np.linspace(111,1809,len(q)),delta)):
                y=950-145*d/max(1.,delta.max())
                if d<=1.e-7:
                    disc(canvas,(x,950),6,WHITE)
                else:
                    stroke(canvas,[(x,950),(x,y)],SERIES[1],5)
                    disc(canvas,(x,y),6,SERIES[1])
                label(canvas,str(i),(x,990),21,MUTED,align="center")
            label(canvas,"控制点序号", (W//2,1040),23,MUTED,align="center")

    def at(self, elapsed):
        u = float(np.clip((elapsed-1.8)/.6,0.,1.))
        if u <= 0:
            return self.frame
        if u >= 1:
            return self.updated
        return cv2.addWeighted(self.frame, 1.-u, self.updated, u, 0.)


class Results:
    def __init__(self, data, method):
        rows = data["rows"]
        if not 2 <= len(rows) <= 5 or any(len(r) != 4 for r in rows):
            raise ValueError("summary.rows 需要 2 至 5 行，每行 4 列")
        self.seconds = 6.5 + len(rows)
        frame = self.frame = screen()
        label(frame, data.get("title", "配对试验结果"), (LEFT, 100), 46, WHITE,
              True, limit=884)
        label(frame, data["scope"], (LEFT, 186), 29, MUTED, limit=1750)
        cols = (LEFT, 886, 1294, 1688)
        widths = (575, 380, 380, 292)
        titles = ("评价指标", "原版 EGO-Planner", method, "变化")
        for col, title in enumerate(titles):
            label(frame, title, (cols[col], 285), 28, (MUTED, *SERIES, MUTED)[col],
                  True, "center" if col else "left", widths[col])
        rule(frame, 329)
        step = min(117, 402/len(rows))
        for i, row in enumerate(rows):
            y = 329 + step*(i+.5)
            for col, value in enumerate(row):
                label(frame, value, (cols[col], y), 32 if col else 30, WHITE,
                      bool(col), "center" if col else "left", widths[col])
            rule(frame, round(y+step/2))
        for i, (name, caption) in enumerate((
                ("结果", data["conclusion"]), ("复核", data["detail"]))):
            y = 818 + i*112
            label(frame, name, (LEFT, y), 29, SERIES[1] if i == 0 else MUTED, True)
            for j, line in enumerate(lines(caption, 29, 1600)):
                label(frame, line, (LEFT+142, y+j*44), 29, WHITE if i == 0 else MUTED)

    def at(self, elapsed):
        return self.frame
