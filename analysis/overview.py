#!/usr/bin/env python3
"""Rebuild the Chinese flight index from per-flight and rotor tables, with paired denominators."""
import argparse
import csv
from pathlib import Path
from statistics import mean

ROOT = Path(__file__).resolve().parents[1]
ORDER = [("complex", "八图转弯引导"), ("reverse", "交换起终点"), ("terminal", "终点复验"),
         ("adaptive_reverse", "自适应步长反向"), ("adaptive", "自适应步长正向"),
         ("envelope_reverse", "跟踪包络反向"), ("envelope", "跟踪包络八图"),
         ("layers_reverse", "垂向分层反向"), ("layers", "垂向分层八图"),
         ("complex_guide", "六图短程引导"),
         ("complex_pilot", "点云等时平滑"), ("flights", "典型场景主试验"), ("reserve", "扩大保护余量"),
         ("replication", "独立复跑"), ("footprint", "增加水平膨胀")]
HEAD = ["试验批次", "场景", "总对数", "原版抵达", "改进抵达", "原版抵达且通过几何复核", "改进抵达且通过几何复核",
        "双方抵达对数", "积分降低对数", "分段积分逐对平均降幅 (%)", "原版抵达用时 (s)", "改进抵达用时 (s)",
        "原版跟踪均方根误差 (cm)", "改进跟踪均方根误差 (cm)", "原版最小中心净距均值 (cm)", "改进最小中心净距均值 (cm)",
        "原版出现桨盘相交的飞行数", "改进出现桨盘相交的飞行数", "数据目录"]
TITLE = {"slalom": "交错立柱", "passage": "双门通道", "rise": "低墙越障", "overall": "全组"}


def records(path):
    with path.open("r", encoding="utf-8-sig", newline="") as f:
        return list(csv.DictReader(f))


def clean(row):
    return int(int(row["arrived"]) and not (int(row["intersects"]) or int(row["disk_samples"])))


def statistic(seq):
    return f"{mean(seq):.4f}" if seq else ""


def summarize(folder, title):
    flights = records(folder / "flights.csv")
    if (folder / "attitude.csv").exists():
        extra = {r["run"]: r for r in records(folder / "attitude.csv")}
        for f in flights:
            f.update(extra[f["run"]])
    summary = {r["scene"]: r for r in records(folder / "pairs.csv")}
    for code in ["overall"] + sorted(set(r["scene"] for r in flights)):
        part = [r for r in flights if code == "overall" or r["scene"] == code]
        sides = [{r["pair"]: r for r in part if r["mode"] == mode} for mode in ("base","guard")]
        a,b = sides
        if set(a) != set(b) or 2*len(a) != len(part):
            raise ValueError(f"Flight pairing error in {folder}")
        both = [k for k in a if a[k]["arrived"] == b[k]["arrived"] == "1"]
        change = [100*(1-float(b[k]["reference_jerk"])/float(a[k]["reference_jerk"])) for k in both]
        if change and abs(mean(change)-float(summary[code]["change_pct"])) > 1.e-6:
            raise ValueError(f"Paired result differs in {folder} {code}")
        row = [title,TITLE.get(code,code.replace("forest","柱环 ").replace("perlin","噪声 ")),len(a)]
        row += [sum(int(r["arrived"]) for r in side.values()) for side in sides]
        row += [sum(clean(r) for r in side.values()) for side in sides]
        row += [len(both),sum(x > 0 for x in change),statistic(change)]
        for metric, scale in [("elapsed",1),("tracking_rmse",100),("min_distance",100)]:
            row += [statistic([float(side[k][metric])*scale for k in both]) for side in sides]
        row += [sum(int(r["disk_samples"])>0 for r in side.values()) for side in sides]
        row += [folder.name]
        yield row


def export(root, path):
    sheet = [HEAD]
    for name,title in ORDER:
        sheet.extend(summarize(root / name,title))
    if any(len(row) != len(HEAD) for row in sheet):
        raise ValueError("Incorrect table shape")
    with path.open("w", encoding="utf-8-sig", newline="") as f:
        csv.writer(f, lineterminator="\n").writerows(sheet)
    print(f"{path}    {len(sheet)-1} 行 / 每组首行为全组汇总")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=ROOT/"results")
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()
    export(args.root, args.out or args.root/"flights_zh.csv")
