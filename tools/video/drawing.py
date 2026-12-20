"""Lightweight orthographic renderer. All drawing arrays use OpenCV's BGR order."""

from functools import lru_cache
from itertools import product
from pathlib import Path
import re

import cv2
import numpy as np
from PIL import ImageFont


W, H = 1920, 1080
AA = cv2.LINE_AA


def color(hex_code):
    return tuple(bytes.fromhex(hex_code)[::-1])


WHITE = color("F2F7FB")
MUTED = color("B0C2D4")
DIM = color("819AAF")
RULE = color("304356")
INK = color("081420")
SERIES = (color("FFB35D"), color("42DDC3"))


def mix(a, b, u):
    return tuple(round((1-u)*x + u*y) for x, y in zip(a, b))


@lru_cache(maxsize=1)
def _screen():
    y, x = np.mgrid[0:90, 0:160] / 90
    grad = np.exp(-2.4 * ((x-1.1)**2 + (y-.17)**2))
    pixels = np.array(color("09131F")) + grad[:, :, None]*[20, 16, 7]
    return cv2.resize(pixels.astype(np.uint8), (W, H), interpolation=cv2.INTER_CUBIC)


def screen():
    return _screen().copy()


@lru_cache(maxsize=96)
def font(size, bold=False):
    for path, index in [
        ("/usr/share/fonts/opentype/noto/NotoSansCJK-" +
         ("Bold" if bold else "Regular") + ".ttc", 2),
        ("C:/Windows/Fonts/msyh" + ("bd" if bold else "") + ".ttc", 0),
    ]:
        if Path(path).is_file():
            return ImageFont.truetype(path, size=size, index=index)
    raise RuntimeError("需要中文字库。Ubuntu 下请安装 fonts-noto-cjk")


@lru_cache(maxsize=512)
def glyph(text, size, bold=False):
    # Ubuntu 20.04's Noto CJK lacks the superscript 5 used in m²/s⁵.
    # Typeset all superscripts with the matching digit at a raised baseline.
    raised = "⁰¹²³⁴⁵⁶⁷⁸⁹⁺⁻"
    parts = re.split(f"([{raised}]+)", text)
    pieces = []
    for part in filter(None, parts):
        if part[0] in raised:
            ordinary = part.translate(str.maketrans(raised, "0123456789+−"))
            m = font(round(size*.63), bold).getmask(ordinary, "L")
            top = font(size, bold).getmask2("²", "L")[1][1]
        else:
            m, (_, top) = font(size, bold).getmask2(part, "L")
        pieces.append((top, np.asarray(m, dtype=np.uint8).reshape(m.size[::-1])))
    y0 = min(y for y, _ in pieces)
    y1 = max(y+p.shape[0] for y, p in pieces)
    result = np.zeros((y1-y0, sum(p.shape[1] for _, p in pieces)), np.uint8)
    x = 0
    for y, p in pieces:
        result[y-y0:y-y0+p.shape[0], x:x+p.shape[1]] = p
        x += p.shape[1]
    return result


def label(img, text, xy, size=24, tint=WHITE, bold=False, align="left", limit=None):
    """Draw text aligned by visible ink, centred vertically at xy[1]."""
    text = str(text)
    if not text.strip():
        return
    x, y = np.rint(xy).astype(int)
    patch = glyph(text, size, bold)
    if limit and patch.shape[1] > limit:
        smaller = int(size * limit / patch.shape[1])
        if smaller < 18:
            raise ValueError(f"文字超出画面，请缩短 “{text}”")
        patch = glyph(text, smaller, bold)
    h, w = patch.shape
    x -= {"left": 0, "right": w, "center": w//2}[align]
    y -= h//2
    if x < 0 or y < 0 or x+w > img.shape[1] or y+h > img.shape[0]:
        raise ValueError(f"文字越界 “{text}”")
    dest = img[y:y+h, x:x+w]
    a = patch[:, :, None].astype(np.uint16)
    dest[:] = (a*np.array(tint, np.uint16) + (255-a)*dest + 127)//255


def lines(text, size, width, max_lines=2):
    """Short caption wrapping for Chinese text with embedded Latin words."""
    result = []
    for part in text.splitlines():
        part = part.strip()
        while part:
            n = min(len(part), width//size)
            while n < len(part) and glyph(part[:n+1], size).shape[1] <= width:
                n += 1
            while n > 1 and glyph(part[:n], size).shape[1] > width:
                n -= 1
            if n < len(part):
                cuts = [j+1 for j in range(n//2, n) if part[j] in "，。！、？"]
                if cuts and glyph(part[cuts[-1]:], size).shape[1] <= width:
                    n = cuts[-1]
            if n < len(part) and part[n] in "，。、）”！？":
                n -= 1
            if n < len(part) and part[n-1:n+1].isascii():
                space = part.rfind(" ", max(1, n-22), n)
                if space > 0:
                    n = space
            result.append(part[:n].strip())
            part = part[n:].lstrip()
    if len(result) > max_lines:
        raise ValueError(f"文字过长，请缩短 “{text}”")
    return result


def _fixed(points):
    return np.rint(np.asarray(points) * 16).astype(np.int32)


def stroke(img, points, tint, width=1, closed=False):
    cv2.polylines(img, [_fixed(points)], closed, tint, width, AA, 4)


def polygon(img, pts, fill, edge=None):
    cv2.fillConvexPoly(img, _fixed(pts), fill, AA, 4)
    if edge is not None:
        stroke(img, pts, edge, closed=True)


def disc(img, pt, r, tint, width=-1):
    cv2.circle(img, tuple(_fixed(pt)), round(16*r), tint, width, AA, 4)


def marker(img, pt, goal=False):
    if goal:
        pts = np.array([[0, -12], [12, 0], [0, 12], [-12, 0]]) + pt
        stroke(img, pts, INK, 6, True)
        stroke(img, pts, WHITE, 2, True)
        disc(img, pt, 3, WHITE)
    else:
        disc(img, pt, 9, INK)
        disc(img, pt, 8, WHITE, 2)


def _corners(box):
    box = np.asarray(box)
    return np.array(list(product(*zip(box[:3], box[3:]))))


def camera_angles(scene):
    """Choose a common elevation that limits foreground occlusion of both paths.

    Each measured position casts a ray to an orthographic camera. Prefer a low
    oblique view, moving upwards when a path would appear to cross a wall.
    This only affects the presentation and is not an obstacle-clearance test.
    """
    positions = np.vstack([track.pos[::max(1, len(track.t)//150)]
                           for track in scene.tracks])
    best = np.inf
    choice = 10, 47
    lo, hi = scene.boxes[:, :3]-.06, scene.boxes[:, 3:]+.06
    wanted = 24 if scene.vertical else 47
    angles = (47, 55, 63, 70, 76, 81, 85)
    if scene.vertical:
        # A low viewpoint keeps a flight under a suspended beam visible.
        angles = (24, 18, 30, 12, 36, 8, 5, 41) + angles
    for elev in angles:
        if abs(elev-wanted) >= best:
            continue
        for az in (10, 18, 4, -9, -18):
            theta, phi = np.deg2rad([az, elev])
            ray = np.array([-np.sin(theta)*np.cos(phi), -np.cos(theta)*np.cos(phi),
                            np.sin(phi)])
            l = (lo - positions[:, None])/ray
            h = (hi - positions[:, None])/ray
            near = np.maximum(0., np.minimum(l, h).max(axis=2))
            far = np.maximum(l, h).min(axis=2)
            hit = np.any(far >= near, axis=1).mean()
            cost = abs(elev-wanted) + .27*abs(az-10) + 900*hit
            if cost < best:
                best, choice = cost, (az, elev)
    return choice


class View:
    """Projection shared by both flights. One metre always has the same scale."""

    def __init__(self, scene, rect, az=10, elev=47):
        self.scene = scene
        self.rect = rect
        self.az = az
        theta, phi = np.deg2rad([az, elev])
        c, s = np.cos(theta), np.sin(theta)
        a, b = np.sin(phi), np.cos(phi)
        self.axes = np.array([[c, -s, 0], [-s*a, -c*a, -b], [-s*b, -c*b, a]])
        self.boxes = [_corners(box) for box in scene.boxes]
        xyz = np.vstack([scene.start, scene.goal, *self.boxes,
                         *(tr.pos for tr in scene.tracks)])
        x, y, z = xyz.min(axis=0)
        X, Y, _ = xyz.max(axis=0)
        self.z0 = min(0, z)
        margin = max(.65, .21*(X-x) - (Y-y)/2)
        self.limits = x-.80, y-margin, X+.80, Y+margin
        self.floor = np.array([[u, v, self.z0] for u, v in (
            (x-.80, y-margin), (X+.80, y-margin), (X+.80, Y+margin), (x-.80, Y+margin))])
        cloud = np.vstack([xyz, self.floor]) @ self.axes[:2].T
        x0, y0, x1, y1 = rect
        lo, hi = cloud.min(axis=0), cloud.max(axis=0)
        self.scale = np.min((np.array([x1-x0, y1-y0])-30) / (hi-lo))
        self.offset = (np.array([x0+x1, y0+y1])-(lo+hi)*self.scale)/2

    def project(self, xyz):
        return np.asarray(xyz) @ self.axes[:2].T * self.scale + self.offset

    def draw(self, frame, compass=True):
        # Ground plane, one-metre grid and low-angle shadows.
        pts = self.project(self.floor)
        polygon(frame, pts + [0, 8], color("0B1C2D"), color("243647"))
        polygon(frame, pts, color("172D40"), color("44617A"))
        x, y, X, Y = self.limits
        for xx in np.arange(np.ceil(x), X):
            stroke(frame, self.project([[xx, y, self.z0], [xx, Y, self.z0]]),
                   color("375166") if xx == 0 else color("294357"))
        for yy in np.arange(np.ceil(y), Y):
            stroke(frame, self.project([[x, yy, self.z0], [X, yy, self.z0]]),
                   color("375166") if yy == 0 else color("294357"))
        shadow = np.zeros(frame.shape[:2], np.uint8)
        for box in self.boxes:
            silhouette = box.copy()
            silhouette[:, :2] += (box[:, 2:3]-self.z0) * np.array([.21, .18])
            silhouette[:, 2] = self.z0
            hull = cv2.convexHull(_fixed(self.project(silhouette)))
            cv2.fillConvexPoly(shadow, hull, 127, AA, 4)
        x0, y0, x1, y1 = self.rect
        part = frame[y0:y1, x0:x1]
        alpha = cv2.GaussianBlur(shadow[y0:y1, x0:x1], (15, 15), 4)
        part[:] = (part.astype(np.uint16)*(255-alpha[:, :, None]) + 127)//255
        for box in sorted(self.boxes, key=lambda v: v.mean(axis=0) @ self.axes[2]):
            p = self.project(box)
            side = [0, 2, 3, 1] if self.az >= 0 else [4, 6, 7, 5]
            polygon(frame, p[side], color("334B60"), color("506880"))
            polygon(frame, p[[0, 4, 5, 1]], color("50687E"), color("7190AA"))
            polygon(frame, p[[1, 3, 7, 5]], color("8197AA"), color("B3C4D3"))
        for is_goal, point in enumerate([self.scene.start, self.scene.goal]):
            top = self.project(point)
            bottom = self.project([*point[:2], self.z0])
            stroke(frame, [top, bottom], DIM, 1)
            disc(frame, bottom, 3, DIM)
            marker(frame, top, is_goal)
        if compass:
            origin = np.array([self.rect[2]-74, self.rect[3]-20])
            # At shallow camera angles use Z instead of a foreshortened Y.
            for i in (0, 1 if self.axes[2, 2] >= .66 else 2):
                axis = self.axes[:2, i]
                stroke(frame, [origin, origin+axis*36], DIM, 1)
                label(frame, "XYZ"[i], origin+axis*56, 18, MUTED, align="center")
            disc(frame, origin, 2.5, MUTED)


_ANGLE = np.arange(24)*np.pi/12
_UNIT_RING = np.column_stack((np.cos(_ANGLE), np.sin(_ANGLE)))


def _quadrotor(frame, pt, rot, tint, t, size):
    """Draw a magnified X-frame rotorcraft with a nose and four rotor discs."""
    basis = rot * size
    ux, uy, uz = basis.T
    motors = np.array([sx*ux*15 + sy*uy*15 + uz*3
                       for sx in (-1, 1) for sy in (-1, 1)]) + pt
    for end in motors:
        stroke(frame, [pt, end], INK, int(7*size))
        stroke(frame, [pt, end], WHITE, int(3*size))
    body = np.array([[-9, -6, 0], [6, -6, 0], [12, 0, 0], [6, 6, 0], [-9, 6, 0]])
    polygon(frame, body@basis.T + pt, INK, INK)
    polygon(frame, body@basis.T + pt + uz*5, tint, WHITE)
    stroke(frame, [pt-ux*6+uz*5, pt+ux*2+uz*5], INK, int(4*size))
    disc(frame, pt+ux*10+uz*5, 2*size, WHITE)
    ring = _UNIT_RING @ basis[:, :2].T * 10.3
    for i, end in enumerate(motors):
        blade = tint if i >= 2 else WHITE
        spin = (1 if i in (1, 2) else -1) * t * 14 + i
        vec = (ux*np.cos(spin) + uy*np.sin(spin))*9
        polygon(frame, end + ring, mix(INK, blade, .24), blade)
        stroke(frame, [end-vec, end+vec], blade, int(2*size))
        disc(frame, end, 3*size, INK)
        disc(frame, end, 1.6*size, blade)


class Flight:
    def __init__(self, view, track, tint):
        self.view, self.track, self.tint = view, track, tint
        self.path = view.project(track.pos)

    def draw(self, frame, t, size=1., animate=True):
        pos, vel, rotation = self.track.sample(t)
        pt = self.view.project(pos)
        ground = self.view.project([*pos[:2], self.view.z0])
        # Draw trajectories on top of the scene so boxes cannot hide a detour.
        n = np.searchsorted(self.track.t, t, side="right")
        path = np.vstack([self.path[:n], pt])
        stroke(frame, path, INK, 8)
        stroke(frame, path, self.tint, 4)
        if animate:
            cv2.ellipse(frame, tuple(np.rint(ground).astype(int)), (13, 7),
                        -8, 0, 360, INK, -1, AA)
            stroke(frame, [ground, pt], mix(INK, self.tint, .65))
            _quadrotor(frame, pt, self.view.axes[:2]@rotation, self.tint, t, size)
        return np.linalg.norm(vel), np.linalg.norm(pos-self.view.scene.goal)
