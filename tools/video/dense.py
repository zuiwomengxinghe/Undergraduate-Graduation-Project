"""Paired ROS replay in a measured 3-D point cloud.

The two cameras use fixed orthographic axes. A depth-sorted point-splat pass
builds the static views once. Frame generation then needs only a pair of
camera crops, the logged flight paths and the currently active B-splines.
"""

import gzip
import json
from pathlib import Path

import cv2
import numpy as np
from scipy.interpolate import BSpline
from scipy.ndimage import gaussian_filter

from drawing import (DIM, INK, MUTED, RULE, SERIES, WHITE, color, disc, label,
                     marker, mix, polygon, screen, stroke)
from trajectory import Track


def _axes(azimuth, elevation):
    c, s = np.cos(azimuth), np.sin(azimuth)
    a, b = np.sin(np.deg2rad(elevation)), np.cos(np.deg2rad(elevation))
    return np.array([[c, s, 0], [s*a, -c*a, -b], [s*b, -c*b, a]], np.float32)


def _shade(xyz, sun):
    """Normals from a 0.1 m occupancy grid, evaluated at the original points."""
    index = np.rint(10*(xyz-xyz.min(axis=0))).astype(np.int32) + 4
    occupied = np.zeros(index.max(axis=0)+5, np.float32)
    loc = tuple(index.T)
    occupied[loc] = 1
    smooth = gaussian_filter(occupied, 1.15)
    normals = np.empty_like(xyz)
    for dim in range(3):
        step = np.eye(3, dtype=np.int32)[dim]
        normals[:, dim] = smooth[tuple((index-step).T)]-smooth[tuple((index+step).T)]
    normals /= np.maximum(.001, np.linalg.norm(normals, axis=1, keepdims=True))
    diffuse = np.clip(normals @ sun, 0., 1.)
    # The light-space depth map attenuates points shaded by higher returns.
    shadows = xyz - xyz[:, 2:]*sun/sun[2]
    ix = np.rint((shadows[:, :2]-shadows[:, :2].min(axis=0))*10).astype(np.int32)
    zmap = np.zeros(ix.max(axis=0)+1, np.float32)
    np.maximum.at(zmap, tuple(ix.T), xyz[:, 2])
    exposed = np.clip(1.4-(zmap[tuple(ix.T)]-xyz[:, 2])*2., 0., 1.)
    intensity = .65 + .38*diffuse + .17*exposed - .14*smooth[loc]
    # Lighter steel blue expresses greater altitude. Keep both flight colours
    # distinct from the map, also in the desaturated parts of the shadows.
    base = np.array([119, 73, 37], np.float32)
    ramp = np.array([106, 108, 113], np.float32)
    colors = base + ramp*np.clip(xyz[:, 2:]/3., 0., 1.)
    return colors*intensity[:, None], shadows


class _Surface:
    """Depth buffer made from circular point footprints, in screen coordinates."""

    def __init__(self, cloud, colors, shadows, axes, centre, scale, width, height,
                 close=False):
        self.axes, self.scale = axes, scale
        self.offset = np.array([width/2, height/2])-scale*centre
        self.image = np.empty((height, width, 3), np.uint8)
        self.image[:] = color("12283A")
        for i in range(-30, 31):
            ink = color("2A445B") if i % 5 == 0 else color("1B354B")
            stroke(self.image, self.xy([[i, -30, 0], [i, 30, 0]]), ink)
            stroke(self.image, self.xy([[-30, i, 0], [30, i, 0]]), ink)

        radius = max(1, int(round(.058*scale)))
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2*radius+1,)*2)
        x, y = np.rint(self.xy(shadows)).astype(np.int32).T
        ok = (x >= 0) & (y >= 0) & (x < width) & (y < height)
        shadow = np.zeros((height, width), np.uint8)
        shadow[y[ok], x[ok]] = 150
        shadow = cv2.dilate(shadow, kernel)
        shadow = cv2.GaussianBlur(shadow, (0, 0), scale*.08)
        self.image[:] = self.image.astype(np.uint16)*(255-shadow[:, :, None])//255

        # Closest visible point at each pixel. The rank is exact in float32
        # for these sub-million point clouds and lets OpenCV dilate the splats.
        u, v = self.xy(cloud).T
        x, y = np.rint(u).astype(np.int32), np.rint(v).astype(np.int32)
        ids = np.flatnonzero((x >= 0) & (y >= 0) & (x < width) & (y < height))
        order = ids[np.argsort(cloud[ids] @ axes[2], kind="stable")]
        zbuf = np.zeros((height, width), np.float32)
        np.maximum.at(zbuf, (y[order], x[order]), np.arange(1, len(order)+1))
        depth = cv2.dilate(zbuf, kernel)
        if close:
            self.altitude = np.zeros((height, width), np.float32)
        # Subtle round highlights reveal individual points in the close view.
        for row in range(0, height, 192):
            yy, xx = np.nonzero(depth[row:row+192])
            yy += row
            p = order[depth[yy, xx].astype(np.int32)-1]
            r2 = ((xx-u[p])**2 + (yy-v[p])**2)/radius**2
            gain = .80 + .50*np.exp(-4.8*r2) - .05*np.minimum(1., r2)
            self.image[yy, xx] = np.clip(colors[p]*gain[:, None], 0., 255.)
            if close:
                self.altitude[yy, xx] = cloud[p, 2]

    def xy(self, xyz):
        return np.asarray(xyz) @ self.axes[:2].T*self.scale + self.offset

    def crop(self, centre, width, height, aircraft):
        """Fade overhead returns near the aircraft, keeping their outlines."""
        view = cv2.getRectSubPix(self.image, (width, height), tuple(centre))
        z = cv2.getRectSubPix(self.altitude, (width, height), tuple(centre))
        p = self.xy(aircraft) - centre + [(width-1)/2, (height-1)/2]
        y, x = np.ogrid[:height, :width]
        distance_sq = (x-p[0])**2 + (y-p[1])**2
        radial = np.clip(1.-distance_sq/(1.60*self.scale)**2, 0., 1.)
        fade = .70*radial*np.clip((z-aircraft[2]-.09)/.60, 0., 1.)
        return cv2.convertScaleAbs(view*(1.-fade[:, :, None]))


def _published(directory):
    """Read the actual start stamps on the published B-splines."""
    src = directory/"mission.json"
    if src.is_file():
        messages = json.loads(src.read_text(encoding="utf-8"))["splines"]
    elif (directory/"splines.json.gz").is_file():
        with gzip.open(directory/"splines.json.gz", "rt") as file:
            messages = json.load(file)
    else:
        return np.array([]), []
    plans = []
    for msg in messages:
        t = float(msg["t"]) if "t" in msg else msg["t_ns"]*1e-9
        knots, k = msg["knots"], int(msg["order"])
        spline = BSpline(knots, msg["controls"], k, extrapolate=False)
        plans.append((t, spline))
    plans.sort(key=lambda pair: pair[0])
    return np.array([t for t, _ in plans]), [s for _, s in plans]


def _trace(path, end, current):
    """Compress subpixel runs for drawing only, retaining the exact cursor."""
    pts = np.vstack([path[:end], current]).astype(np.float32)
    trace = cv2.approxPolyDP(pts, .13, False).reshape(-1, 2)
    trace[-1] = current
    return trace


def _preview(canvas, spline, local_time, view, origin, tint):
    """Dash by projected distance so line spacing stays stable as speed varies."""
    start = spline.t[spline.k] + local_time
    stop = spline.t[-1-spline.k]
    if start >= stop:
        return
    uv = view.xy(spline(np.linspace(start, stop, 151))) - origin
    length = np.r_[0., np.linalg.norm(np.diff(uv, axis=0), axis=1).cumsum()]
    ticks = np.arange(0, length[-1], 21.)
    if len(ticks):
        samples = np.column_stack([ticks, ticks+12])
        dashes = np.stack([np.interp(samples, length, col) for col in uv.T], axis=2)
        points = np.rint(16*dashes).astype(np.int32)
        cv2.polylines(canvas, points, False, INK, 5, cv2.LINE_AA, 4)
        cv2.polylines(canvas, points, False, mix(tint, WHITE, .25), 3, cv2.LINE_AA, 4)


_RAD = np.linspace(0., 2.*np.pi, 33)
_CIRCLE = np.column_stack([np.cos(_RAD), np.sin(_RAD)])


def _craft(canvas, pos, orientation, view, origin, t, tint):
    """Project the simulator's four hubs using the logged body quaternion."""
    p = view.xy(pos) - origin
    ground = view.xy([pos[0], pos[1], 0.]) - origin
    right = view.axes[:2] @ orientation*view.scale
    u, v, w = right.T
    motors = p + np.array([u, v, -u, -v])*.26
    rim = _CIRCLE @ right[:, :2].T*.062
    disc(canvas, ground, 8, INK)
    stroke(canvas, [ground, p], mix(INK, tint, .55), 1)
    for k, hub in enumerate(motors):
        c = tint if k == 0 else WHITE
        stroke(canvas, [p, hub], INK, 8)
        stroke(canvas, [p, hub], c, 4)
        polygon(canvas, hub+rim, INK, c)
        spin = (1 if k % 2 == 0 else -1)*t*15 + k
        tip = .057*(u*np.cos(spin)+v*np.sin(spin))
        stroke(canvas, [hub-tip, hub+tip], c, 2)
    body = np.array([[-.09, .065], [.05, .072], [.135, 0], [.05, -.072], [-.09, -.065]])
    poly = p + body @ right[:, :2].T
    polygon(canvas, poly, INK, INK)
    polygon(canvas, poly + w*.025, tint, WHITE)
    disc(canvas, p, 4, INK)


class DenseFlight:
    """A common overview and two simultaneous tracking cameras."""

    lead = .6
    hero = (76, 139, 1126, 693)
    detail = (1244, 600, 276)

    def __init__(self, root, data):
        root = Path(root)
        self.speed = float(data.get("speed", 1.5))
        if not np.isfinite(self.speed) or self.speed <= 0:
            raise ValueError("点云回放倍速必须为正数")
        paths = [root/data[key] for key in ("baseline", "improved")]
        self.tracks = [Track(path, False, None, "goal") for path in paths]
        self.plans = [_published(path.parent) for path in paths]
        self.duration = max(tr.duration for tr in self.tracks)
        self.begin = float(data.get("begin_s", 0.))
        self.end = float(data.get("end_s", self.duration))
        if not 0. <= self.begin < self.end <= self.duration:
            raise ValueError("点云片段的时间范围错误")
        self.arrival = data.get("arrival", [True, True])
        self.change = float(data.get("change_s",self.end))
        self.end_speed = float(data.get("end_speed",self.speed))
        if not (self.begin < self.change <= self.end and 0 < self.end_speed <= 30.):
            raise ValueError("回放变速时刻或倍速不合法")
        self.first = (self.change-self.begin)/self.speed
        self.seconds = self.lead + self.first + (self.end-self.change)/self.end_speed + 2.4
        self.ends = np.array([data["start"], data["goal"]], float)
        with np.load(root/data["cloud"], allow_pickle=False) as source:
            xyz = np.asarray(source["xyz"], np.float32)
        if xyz.ndim != 2 or xyz.shape[1] != 3 or not np.isfinite(xyz).all():
            raise ValueError("点云文件需包含有效的 N × 3 世界坐标")
        count = len(xyz)
        # The upstream forest also includes underground parts of the trunks.
        xyz = xyz[xyz[:, 2] >= 0.]
        if not len(xyz):
            raise ValueError("点云中未找到地面及以上的地图点")
        dx, dy, _ = self.ends[1] - self.ends[0]
        angle = np.arctan2(dy, dx) - np.deg2rad(6)
        main_axes, local_axes = _axes(angle, 39), _axes(angle, 66)
        sun = -.52*main_axes[0] + np.array([.0, -.27, .81], np.float32)
        colors, shadows = _shade(xyz, sun)
        all_pos = np.vstack([self.ends, self.tracks[0].pos, self.tracks[1].pos])
        x, y, w, h = self.hero
        xy = all_pos @ main_axes[:2].T
        centre = .5*(xy.max(axis=0)+xy.min(axis=0))
        scale = min((w-156)/max(10., np.ptp(xy[:, 0])), (h-216)/max(4., np.ptp(xy[:, 1])))
        main = _Surface(xyz, colors, shadows, main_axes, centre, 2*scale, w*2, h*2)
        self.canvas = f = screen()
        f[y:y+h, x:x+w] = cv2.resize(main.image, (w, h), interpolation=cv2.INTER_AREA)
        self.overview = [main.xy(tr.pos)/2 + [x, y] for tr in self.tracks]
        self.targets = main.xy(self.ends)/2 + [x, y]
        del main
        xy = all_pos @ local_axes[:2].T
        centre = .5*(xy.max(axis=0)+xy.min(axis=0))
        width, height = np.ceil(np.ptp(xy, axis=0)*99+[1100, 756]).astype(int)
        self.local = _Surface(xyz, colors, shadows, local_axes, centre, 99., width, height,
                              close=True)
        self.paths = [self.local.xy(tr.pos) for tr in self.tracks]
        label(f, data["name"], (76, 59), 42, WHITE, True, limit=820)
        label(f, f"地图点数  {count:,}", (1304, 60), 25, MUTED, align="right")
        stroke(f, [(76, 109), (1844, 109)], RULE)
        # Fade the two label bands, leaving the trajectory corridor untouched.
        for band in (f[y:y+152, x:x+w], f[y+h-152:y+h, x:x+w][::-1]):
            alpha = np.linspace(.98, 0., len(band))[:, None, None]
            band[:] = band*(1.-alpha) + np.array(INK)*alpha
        label(f, "全程对照", (x+24, y+34), 25, WHITE, True)
        label(f, "点云高度", (x+w-332, y+34), 20, MUTED)
        label(f, "0", (x+w-217, y+34), 19, WHITE, align="right")
        for i in range(134):
            f[y+28:y+41, x+w-206+i] = mix(color("214469"), color("96B5E1"), i/133)
        label(f, "3 m", (x+w-57, y+34), 19, WHITE)
        yy = y+h-32
        marker(f, (x+32, yy))
        label(f, "起点", (x+55, yy), 21, WHITE)
        marker(f, (x+144, yy), True)
        label(f, "目标", (x+167, yy), 21, WHITE)
        step = 5 if scale <= 48 else 2
        a = x+(w-step*scale)/2-24
        b = a+step*scale
        stroke(f, [(a, yy-7), (a, yy+4), (b, yy+4), (b, yy-7)], WHITE, 2)
        label(f, f"{step} m", (b+17, yy), 20, WHITE)
        if all(len(t) for t, _ in self.plans):
            for dx in (0, 19, 38):
                stroke(f, [(x+w-205+dx, yy), (x+w-194+dx, yy)], MUTED, 3)
            label(f, "当前规划段", (x+w-132, yy), 21, WHITE)
        for i, text in enumerate(("原版 EGO-Planner", data.get("method", "等时约束平滑"))):
            yy = 156+i*364
            stroke(f, [(1244, yy), (1274, yy)], SERIES[i], 5)
            label(f, text, (1291, yy), 26, SERIES[i], True, limit=306)
        stroke(f, [(76, 867), (1844, 867)], RULE)
        stroke(f, [(76, 988), (1844, 988)], RULE)
        label(f, data.get("note", ""), (76, 1030), 25, WHITE, limit=1430)
        if all(len(t) for t, _ in self.plans):
            stroke(f, [(1607, 1022), (1607, 1038)], MUTED, 2)
            label(f, "局部轨迹起始时刻", (1630, 1030), 23, MUTED)

    def _timeline(self, f, now, index):
        tr = self.tracks[index]
        stamps, _ = self.plans[index]
        y = 905 + index*46
        tint = SERIES[index]
        label(f, ("原版", "改进版")[index], (76, y), 23, tint, True)
        start = 208
        scale = 1384/self.duration
        stop = start+scale*tr.duration
        head = start+scale*min(now, tr.duration)
        stroke(f, [(start, y), (stop, y)], RULE, 3)
        stroke(f, [(start, y), (head, y)], tint, 3)
        for t in stamps:
            x = start+scale*t
            stroke(f, [(x, y-7), (x, y+7)], tint if t <= now else DIM, 2)
        disc(f, (head, y), 8, tint)
        disc(f, (head, y), 4, WHITE)
        length = np.interp(now, tr.t, tr.length)
        label(f, f"航程  {length:.2f} m", (1844, y), 24, WHITE, align="right")

    def at(self, elapsed):
        f = self.canvas.copy()
        dt = max(0.,elapsed-self.lead)
        if dt <= self.first:
            t,scale = self.begin+dt*self.speed,self.speed
        else:
            t,scale = min(self.end,self.change+(dt-self.first)*self.end_speed),self.end_speed
        t = min(t,self.end)
        label(f, f"{scale:g}×", (1458, 60), 26, MUTED, align="right")
        label(f, f"{t:.2f}  /  {self.duration:.2f} s", (1844, 60), 32,
              WHITE, True, align="right")
        heads = [tr.sample(t) for tr in self.tracks]
        n = [np.searchsorted(tr.t, t, side="right") for tr in self.tracks]
        overview = []
        for path, tr, end in zip(self.overview, self.tracks, n):
            point = np.array([np.interp(t, tr.t, col) for col in path.T])
            trace = _trace(path, end, point)
            stroke(f, trace, INK, 11)
            overview.append(trace)
        for i, trace in enumerate(overview):
            stroke(f, trace, SERIES[i], 6)
        for i, point in enumerate(self.targets):
            marker(f, point, bool(i))
        separation = np.linalg.norm(overview[0][-1]-overview[1][-1])
        together = float(np.clip((25-separation)/20., 0., 1.))
        for i, trace in enumerate(overview):
            point = trace[-1]
            radius = 10 + (4 if i == 0 else -3)*together
            disc(f, point, radius+3, INK)
            disc(f, point, radius, SERIES[i])
            disc(f, point, 3, WHITE)

        # Both close cameras follow the pair's midpoint until the flights
        # diverge. Then each camera follows its own aircraft at the same scale.
        window = np.linspace(t-.2, t+.8, 5)
        aim = np.array([[np.interp(window, tr.t, col).mean() for col in path.T]
                        for tr, path in zip(self.tracks, self.paths)])
        limit = np.array([82., 39.])
        x, w, h = self.detail
        for i, (pos, vel, orientation) in enumerate(heads):
            tr = self.tracks[i]
            stamps, splines = self.plans[i]
            count = np.searchsorted(stamps, t, side="right")
            y = 188 + i*364
            info = f"累计  {count} 条轨迹" if len(stamps) else "局部跟踪"
            label(f, info, (1844, y-32), 23, MUTED, align="right")
            centre = aim[i] + limit*np.tanh((aim.mean(axis=0)-aim[i])/limit)
            centre = self.local.xy(pos) + np.clip(centre-self.local.xy(pos), [-250, -99],
                                                  [250, 99])
            origin = centre - [(w-1)/2, (h-1)/2]
            view = self.local.crop(centre, w, h, pos)
            if count and t < tr.duration:
                _preview(view, splines[count-1], t-stamps[count-1], self.local,
                         origin, SERIES[i])
            trail = _trace(self.paths[i], n[i], self.local.xy(pos)) - origin
            stroke(view, trail, INK, 9)
            stroke(view, trail, SERIES[i], 5)
            _craft(view, pos, orientation, self.local, origin, min(t, tr.duration), SERIES[i])
            f[y:y+h, x:x+w] = view
            label(f, f"高度  {pos[2]:.2f} m", (x, y+h+22), 21, MUTED)
            speed = f"速度  {np.linalg.norm(vel):.2f} m/s"
            if t >= tr.duration:
                speed = ('抵达' if self.arrival[i] else '时限') + f"  {tr.duration:.2f} s"
            label(f, speed, (1844, y+h+22), 21, WHITE, align="right")
            self._timeline(f, t, i)
        return f
