"""Read measured trajectories, retaining the log's own time axis and units."""

from dataclasses import dataclass
import gzip
from pathlib import Path
import warnings

import numpy as np


def _columns(table, names):
    return np.stack([table[key] for key in names.split()], axis=-1)


def _quaternion_axes(q):
    x, y, z, w = q / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)],
        [2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)],
        [2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)],
    ])


class Track:
    """Interpolate positions and velocities, but do not smooth jerk steps."""

    def __init__(self, path, local, dt, origin):
        reader = gzip.open if Path(path).suffix == ".gz" else open
        with reader(path, "rt", encoding="utf-8-sig") as stream:
            table = np.atleast_1d(np.genfromtxt(
                stream, delimiter=",", names=True, dtype=float, comments=None))
        names = set(table.dtype.names or [])
        required = set("t x y z vx vy vz".split())
        if local:
            required.update("ax ay az jx jy jz".split())
        if not required <= names:
            raise ValueError(f"{path} 缺少列 {sorted(required - names)}")
        if not all(np.isfinite(table[key]).all() for key in required):
            raise ValueError(f"{path} 含空白、非数或无穷值")
        if len(table) < 2 or np.any(np.diff(table["t"]) < 0):
            raise ValueError(f"{path} 需要至少两个样本，且时间不能倒退")
        # At a shared knot the last sample gives the right-hand jerk.
        table = table[np.r_[np.diff(table["t"]) > 0, True]]
        self.t = table["t"] - (0 if origin == "goal" else table["t"][0])
        if self.t[0] < 0:
            raise ValueError(f"{path} 以目标发布时间为零点时应去除负时刻")
        self.duration = float(self.t[-1])
        if self.duration <= 0:
            raise ValueError(f"{path} 轨迹时长必须为正")
        self.pos = _columns(table, "x y z")
        self.length = np.r_[0., np.linalg.norm(np.diff(self.pos, axis=0), axis=1).cumsum()]
        self.vel = _columns(table, "vx vy vz")
        self.acc = _columns(table, "ax ay az") if local else None
        self.q = None
        if set("qx qy qz qw".split()) <= names:
            q = _columns(table, "qx qy qz qw")
            norm = np.linalg.norm(q, axis=1, keepdims=True)
            if not np.isfinite(q).all() or (norm < 1e-8).any():
                raise ValueError(f"{path} 姿态四元数无效")
            self.q = q / norm
        vxy = np.linalg.norm(self.vel[:, :2], axis=1)
        moving = np.flatnonzero(vxy > .06)
        self.yaw = np.zeros_like(self.t)
        if len(moving):
            heading = np.arctan2(self.vel[moving, 1], self.vel[moving, 0])
            self.yaw = np.interp(self.t, self.t[moving], np.unwrap(heading))

        self.plot_t = self.t
        self.values = np.linalg.norm(self.vel, axis=1)
        self.local = local
        if local:
            self.values = np.linalg.norm(_columns(table, "jx jy jz"), axis=1)
            if dt is not None:
                # A cubic uniform B-spline has constant jerk on each span.
                # Use a sample *inside* each interval, avoiding ambiguous knots.
                count = round(self.duration / dt)
                if count < 1 or abs(count * dt - self.duration) > 1e-4:
                    raise ValueError(f"{path} 时长与 dt 不匹配")
                edges = np.linspace(0, self.duration, count + 1)
                mid = (edges[:-1] + edges[1:]) / 2
                idx = np.searchsorted(self.t, mid)
                idx -= self.t[idx] - mid > mid - self.t[idx - 1]
                if ((self.t[idx] <= edges[:-1]) | (self.t[idx] >= edges[1:])).any():
                    raise ValueError(f"{path} 缺少结点区间内的 jerk 样本")
                self.values = np.r_[self.values[idx], self.values[idx[-1]]]
                self.plot_t = edges
            else:
                keep = np.r_[True, np.diff(self.values) != 0]
                keep[-1] = True
                self.values, self.plot_t = self.values[keep], self.t[keep]

    def chart(self):
        if self.local:
            return np.repeat(self.plot_t, 2)[1:-1], np.repeat(self.values, 2)[:-2]
        return self.plot_t, self.values

    def value(self, t):
        if self.local:
            i = np.searchsorted(self.plot_t, t, side="right") - 1
            return self.values[np.clip(i, 0, len(self.values)-2)]
        return np.interp(t, self.t, self.values)

    def sample(self, t):
        """Position, velocity and rotation of the enlarged schematic drone."""
        t = float(np.clip(t, self.t[0], self.duration))
        i = min(len(self.t)-2, int(np.searchsorted(self.t, t, side="right"))-1)
        u = (t - self.t[i]) / (self.t[i+1] - self.t[i])

        def blend(a):
            return a[i] * (1-u) + a[i+1] * u

        if self.q is not None:
            a, b = self.q[i], self.q[i+1]
            axes = _quaternion_axes((1-u)*a + u*(b if a @ b >= 0 else -b))
        else:
            # A schematic orientation only. The translational states remain
            # the logged values. Incline a local reference in the thrust direction.
            yaw = blend(self.yaw)
            z = np.array([0., 0., 9.81])
            if self.acc is not None:
                z += blend(self.acc)
            if z[2] < 1e-6:
                z = np.array([0., 0., 1.])
            z /= np.linalg.norm(z)
            y = np.cross(z, [np.cos(yaw), np.sin(yaw), 0.])
            y /= np.linalg.norm(y)
            axes = np.column_stack((np.cross(y, z), y, z))
        return blend(self.pos), blend(self.vel), axes


@dataclass
class Scene:
    name: str
    tracks: tuple
    boxes: np.ndarray
    local: bool
    start: np.ndarray
    goal: np.ndarray
    speed: float
    note: str
    cost: object
    vertical: bool
    cut_y: float
    origin: str

    @property
    def duration(self):
        return max(track.duration for track in self.tracks)

    @classmethod
    def read(cls, root, entry):
        if entry["kind"] not in ("ros", "local"):
            raise ValueError("kind 只能是 ros 或 local")
        local = entry["kind"] == "local"
        speed = float(entry.get("speed", 1.0))
        dt = entry.get("dt")
        if not np.isfinite(speed) or speed <= 0:
            raise ValueError("speed 必须为正")
        if dt is not None and (not np.isfinite(dt) or dt <= 0):
            raise ValueError("dt 必须为正")
        origin = entry.get("origin", "first")
        if origin not in ("first", "goal") or (local and origin != "first"):
            raise ValueError("origin 只能选 first 或仅用于 ROS 的 goal")
        a, b = (Track(root / entry[key], local, dt, origin)
                for key in ("baseline", "improved"))
        boxes = np.array(entry.get("boxes", []), float).reshape(-1, 6)
        if not np.isfinite(boxes).all() or (boxes[:, :3] >= boxes[:, 3:]).any():
            raise ValueError("每个长方体的最小坐标必须小于最大坐标")
        start = np.array(entry.get("start", a.pos[0]), float)
        goal = np.array(entry.get("goal", a.pos[-1]), float)
        if any(p.shape != (3,) or not np.isfinite(p).all() for p in (start, goal)):
            raise ValueError("start 和 goal 必须是三维坐标")
        cost = entry.get("jerk_cost") if local else None
        if cost is not None:
            cost = np.asarray(cost, float)
            if cost.shape != (2,) or not np.isfinite(cost).all() or (cost < 0).any():
                raise ValueError("jerk_cost 必须为一对非负数")
            # Cross-check the reported integral against zero-order-held samples.
            # Do not substitute this approximation for an analytic result.
            check = [np.diff(t.plot_t) @ (t.values[:-1]**2) for t in (a, b)]
            if not np.allclose(check, cost, rtol=.005, atol=.01):
                warnings.warn(f"{entry['name']} 的曲线积分 {check} 与清单 {cost} 不一致，"
                              "请检查结点时刻、dt 和文件顺序")
        vertical = max(np.ptp(track.pos[:, 2]) for track in (a, b)) >= .40
        cut_y = float(entry.get("cut_y", (start[1]+goal[1])/2))
        return cls(entry["name"], (a, b), boxes, local, start, goal, speed,
                   entry.get("note", ""), cost, entry.get("vertical", vertical), cut_y, origin)
