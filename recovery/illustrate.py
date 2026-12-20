#!/usr/bin/env python3
"""Plot three reproducibly chosen examples from the static recovery archive."""
import argparse
import csv
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
from matplotlib.lines import Line2D
from matplotlib.patches import Rectangle
import matplotlib.patheffects as effects
import matplotlib.pyplot as plt
import numpy as np

from run import ROOT, selected_plans
sys.path.insert(0, str(ROOT / "analysis"))
from distance_check import closest
from figures import BASE, GUARD, INK, GRAY, FILL, theme, save
from metrics import controls, distance, sample


def representative(data, durations, family, reason):
    keys = [k for k, (scene, mode, _, _) in data.items()
            if scene["family"] == family and mode == reason]
    middle = np.median([durations[k] for k in keys])
    return min(keys, key=lambda k: (round(abs(durations[k]-middle), 10), k))


def example(left, right, item, title, axis, limits):
    scene, _, old, new = item
    boxes = np.asarray(scene["boxes"])
    left.set_title(title, loc="left", pad=7)
    left.set_xlim(-4., 4.)
    left.set_ylim(limits)
    left.set_xticks([-4, -2, 0, 2, 4])
    left.set_ylabel("y / m" if axis == 1 else "z / m")
    for box in boxes:
        left.add_patch(Rectangle((box[0], box[axis]), box[3]-box[0], box[axis+3]-box[axis],
                                 facecolor=FILL, edgecolor=GRAY, lw=.85, zorder=2))
    right.axhspan(0., .33, color="#FCF1E9")
    right.axhline(.33, lw=1.1, ls=":", color=GRAY)
    right.set_xlim(0., 100.)
    right.set_xticks([0, 25, 50, 75, 100])
    right.set_ylabel("中心净距 / m")
    for ax in (left, right):
        ax.grid(True)
        ax.set_axisbelow(True)
    minima = []
    height = 0.
    for row, color, style in [(old, BASE, "--"), (new, GUARD, "-")]:
        if row is None:
            continue
        q, h = controls(row), float(row["h"])
        t, xyz, *_ = sample(q, h, .002)
        dist, u, _ = closest(q, boxes)
        minima.append(f"{dist:.3f}")
        line, = left.plot(xyz[:, 0], xyz[:, axis], ls=style, color=color, lw=2.1, zorder=4)
        line.set_path_effects([effects.Stroke(linewidth=3.6, foreground="white"), effects.Normal()])
        profile = distance(xyz, boxes)
        height = max(height, float(profile.max()))
        right.plot(100*t/t[-1], profile, ls=style, color=color, lw=1.9, zorder=4)
        right.scatter(100*u*h/t[-1], dist, s=26, color=color, edgecolors="white", lw=.7, zorder=6)
    for tag, symbol in (("start", "o"), ("goal", "*")):
        point = scene[tag]
        left.scatter(point[0], point[axis], marker=symbol, s=44 if symbol == "o" else 99,
                     color=INK, zorder=6, edgecolors="white", lw=.8)
    if scene["family"] == "forest":
        # Explain overlaps in plan view using the actual height over a pillar.
        for b in boxes:
            inside = np.flatnonzero(((xyz[:, :2] >= b[:2]) & (xyz[:, :2] <= b[3:5])).all(axis=1))
            if len(inside):
                p = xyz[inside[len(inside)//2]]
                left.annotate(f"柱高 {b[5]:.2f} m\n飞行高度 {p[2]:.2f} m", xy=p[:2],
                              xytext=(.81,.135), textcoords="axes fraction", ha="center", va="center",
                              color=INK, fontsize=9.5, zorder=7,
                              bbox=dict(boxstyle="round,pad=.24", fc="white", ec="none", alpha=.98),
                              arrowprops=dict(arrowstyle="->", color=INK, lw=1.1, shrinkB=1.))
                break
    left.text(.025, .035, scene["id"], transform=left.transAxes, color=GRAY, fontsize=9.,
              bbox=dict(facecolor="white", edgecolor="none", pad=1.5))
    ticks = [0., .33] + list(range(1, int(np.ceil(height))+1))
    right.set_ylim(0., np.ceil(height)+.12)
    right.set_yticks(ticks)
    right.set_yticklabels([f"{tick:g}" for tick in ticks])
    right.set_title("最小净距 " + " → ".join(minima) + " m", loc="left", pad=7)
    right.text(1., 1.04, f"后备轨迹 {t[-1]:.2f} s", transform=right.transAxes,
               ha="right", va="bottom", fontsize=9.5, color=GRAY)


def draw(source, archive, out):
    theme()
    data = {s["id"]: (s, reason, g, q) for s, reason, g, q in selected_plans(source, archive, True)}
    durations = {}
    for name in ("cases.csv", "additional.csv"):
        with (archive / name).open(encoding="utf-8", newline="") as f:
            durations.update({r["id"]: float(r["duration_s"]) for r in csv.DictReader(f)})
    groups = [
        ("forest", "no_plan", "（a）柱林上方通行", 1, (-3.5, 3.5)),
        ("gates", "uncertified", "（b）穿越错位双门", 1, (-2.5, 2.5)),
        ("vertical", "near_body", "（c）调整过障高度", 2, (0., 2.5)),
    ]
    fig, axes = plt.subplots(3, 2, figsize=(10.3, 8.7), gridspec_kw={"width_ratios": [1.12, 1.]})
    fig.subplots_adjust(top=.917, left=.075, right=.979, bottom=.073, wspace=.23, hspace=.43)
    for i, (kind, reason, title, axis, limits) in enumerate(groups):
        key = representative(data, durations, kind, reason)
        print(key)
        example(axes[i, 0], axes[i, 1], data[key], title, axis, limits)
    axes[-1, 0].set_xlabel("x / m")
    axes[-1, 1].set_xlabel("归一化时间 / %")
    handles = [Line2D([], [], color=BASE, ls="--", lw=2., label="补救前轨迹"),
               Line2D([], [], color=GUARD, lw=2., label="后备轨迹"),
               Line2D([], [], color=GRAY, ls=":", lw=1.3, label="0.33 m 净空阈值"),
               Rectangle((0, 0), 1, 1, fc=FILL, ec=GRAY, label="障碍物"),
               Line2D([], [], ls="", color=INK, marker="o", label="起点"),
               Line2D([], [], ls="", color=INK, marker="*", ms=10, label="终点")]
    fig.legend(handles=handles, loc="upper center", bbox_to_anchor=(.51, .996), ncol=len(handles),
               borderpad=1.0, columnspacing=1.6, handletextpad=.55, fontsize=11)
    save(fig, out.parent, out.stem)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, nargs="?",
                        default=ROOT / "results/figures/recovery_examples.png")
    args = parser.parse_args()
    draw(ROOT / "results/test", ROOT / "results/recovery/test", args.output)
