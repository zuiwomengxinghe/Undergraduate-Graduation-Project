#!/usr/bin/env python3
"""Recompute the published tables without launching ROS or writing to the archive."""
import argparse
import csv
import gzip
from hashlib import sha256
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory

from assemble import REVISION, SRC
from generate_cases import generate, FAMILIES

ROOT = Path(__file__).resolve().parents[1]
RESULTS = ROOT/"results"
PROTOCOL = json.loads((ROOT/"config/protocol.json").read_text(encoding="utf-8"))
ENV = dict(os.environ, OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1", MPLBACKEND="Agg",
           PYTHONDONTWRITEBYTECODE="1", PYTHONUTF8="1")


def require(ok, context):
    if not ok:
        raise ValueError(str(context))


def run(*args):
    command = [sys.executable, "-B", *map(str, args)]
    report = subprocess.run(command, stdout=subprocess.PIPE, cwd=ROOT, env=ENV,
                            encoding="utf-8")
    if report.returncode:
        print(report.stdout, file=sys.stderr)
        report.check_returncode()
    return report.stdout


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def check_digests():
    names = set()
    for line in (RESULTS/"SHA256SUMS").read_text(encoding="utf-8").splitlines():
        digest, name = line.split("  ", 1)
        require(name not in names and not Path(name).is_absolute()
                and ".." not in Path(name).parts and name.startswith("results/"), name)
        names.add(name)
        require(sha256((ROOT/name).read_bytes()).hexdigest() == digest, f"{name}: SHA-256 mismatch")
    required = {path.relative_to(ROOT).as_posix() for path in RESULTS.rglob("*")
                if path.is_file() and path.suffix in (".json", ".npz", ".csv", ".gz")}
    require(required == names, f"Data manifest differs: {sorted(required ^ names)}")
    print(f"已核对 {len(names)} 个数据与日志文件的 SHA-256。", flush=True)


def rows(path):
    op = gzip.open if path.suffix == ".gz" else open
    with op(path, "rt", encoding="utf-8", newline="") as handle:
        for row in csv.DictReader(handle):
            require(None not in row and None not in row.values(), f"{path}: malformed record")
            yield row


def compare_csv(original, computed):
    a, b = list(rows(original)), list(rows(computed))
    require(a and len(a) == len(b), f"{original}: record count")
    for i, (left, right) in enumerate(zip(a, b), 2):
        require(list(left) == list(right), f"{original}: columns")
        for key, value in left.items():
            if value == right[key]:
                continue
            try:
                # Tolerate last-bit differences between BLAS and Python versions.
                if math.isclose(float(value), float(right[key]), rel_tol=2.e-8, abs_tol=1.e-9):
                    continue
            except ValueError:
                pass
            raise ValueError(f"{original}:{i} {key}: {value!r} != {right[key]!r}")


def first_pass(folder):
    out = {}
    for row in rows(folder/"measurements.csv.gz"):
        if row["rep"] != "0":
            continue
        key = row["id"], row["mode"]
        require(key not in out, f"Duplicate {key}")
        out[key] = {k: v for k, v in row.items() if k not in ("plan_us", "extra_us")}
    return out


def compare_test(other):
    archived = RESULTS/"test"
    require(read(archived/"scenes.json") == read(other/"scenes.json"), "Test scenarios differ")
    old, new = first_pass(archived), first_pass(other)
    require(old.keys() == new.keys(), "Missing or unexpected first-pass test rows")
    for key in old:
        require(old[key] == new[key], (key, [k for k in old[key] if old[key][k] != new[key].get(k)]))
    print(f"独立运行的正式集首轮与归档一致，共 {len(old)} 行，"
          f"{sum(bool(v['controls']) for v in old.values())} 组控制点，排除两列计时。")


def stock():
    path = RESULTS/"stock"
    record = read(path/"summary.json")
    require(PROTOCOL["upstream"] == REVISION == record["upstream"], "Source revision")
    if (SRC/"planner/plan_manage").is_dir():
        for name, digest in record["stock_files_sha256"].items():
            src = SRC/"planner/plan_manage"/name
            require(sha256(src.read_bytes().replace(b"\r\n", b"\n")).hexdigest() == digest,
                    f"Upstream file differs: {name}")
    run("scripts/stock_demo.py", "--verify", path)
    print("原版启动试验的地图、样条、指令及抵达判据通过复核。", flush=True)


def local(split, out, jobs):
    source = RESULTS/split
    generate(split, out)
    scenes = read(source/"scenes.json")
    require(scenes == read(out/"scenes.json"), split+" scene generator")
    lo, hi = PROTOCOL[split+"_seeds_per_family"]
    expected = {(name, i) for name in FAMILIES for i in range(lo, hi+1)}
    require(len(scenes) == len(expected) and
            {(s["family"], s["seed"]) for s in scenes} == expected, split+" protocol")
    modes = {name: PROTOCOL["fixed_regularization"] for name in ("raw","zero","band","post","guard")}
    if split == "pilot":
        modes.update({f"sweep_{w:.6f}": w for w in PROTOCOL["regularization_grid"]})
    first = first_pass(source)
    seen = set()
    for item in scenes:
        key = item["id"]
        seen.add((key, "base"))
        if first[key, "base"]["status"] != "planned":
            continue
        for name, weight in modes.items():
            seen.add((key, name))
            r = first[key, name]
            require(float(r["weight"]) == weight and r["controls"], (key, name, weight))
    require(seen == set(first), split+" method coverage")
    print(f"正在复算 {split} 的 {len(scenes)} 项局部任务。", flush=True)
    run("analysis/evaluate.py", source, "--out", out, "--jobs", jobs)
    for name in ("attempts.csv", "metrics.csv", "summary.csv"):
        compare_csv(source/name, out/name)
    require(all(int(r["calls"]) == PROTOCOL["repeats_for_timing"]
                for r in rows(out/"attempts.csv")), split+" timing counts")
    print("\n".join(run("analysis/independent_check.py", source).splitlines()[:4]), flush=True)
    run("analysis/distance_check.py", source, "--out", out)
    compare_csv(source/"clearance_audit.csv", out/"clearance_audit.csv")
    print("场景、消融、重复次数、轨迹统计与多项式距离复核通过。", flush=True)


def check_events(m, batch, flight_id):
    """Independently match each online decision to the actual outgoing ROS spline."""
    events = [(stamp, line) for stamp, line in m["events"] if line.startswith("[smooth]")]
    if m["mode"] == "base":
        require(not events, (batch, flight_id, "unexpected smoothing"))
        return 0
    splines = m["splines"]
    if len(events) != len(splines) and batch == "complex_pilot":
        # EGO's emergencyStop emits a hold command independently of reboundReplan.
        stops = [t for t, line in m["events"] if "emergency stop!" in line.lower()]
        holds = [s for s in splines if len(s["controls"]) == 6
                 and len(set(map(tuple, s["controls"]))) == 1
                 and any(0 <= s["t"]-stamp < .03 for stamp in stops)]
        require(len(holds) == len(stops), (batch, flight_id, "unconfirmed emergency stop"))
        splines = [s for s in splines if s not in holds]
    require(len(events) == len(splines) > 0, (batch, flight_id, "missing event"))
    expected = m.get("protected_padding_m", PROTOCOL["protected_padding_m"])
    for (stamp, line), spline in zip(events, splines):
        event = dict(word.split("=", 1) for word in line.split() if "=" in word)
        key = (batch, flight_id, spline["traj_id"])
        if batch != "flights":  # The initial logger did not print the fixed default padding.
            require(float(event["pad"]) == expected, (key, "padding"))
        q = spline["controls"]
        h = spline["knots"][4] - spline["knots"][3]
        integral = math.fsum((d - 3*c + 3*b - a)**2
                             for i in range(len(q)-3)
                             for a,b,c,d in zip(*q[i:i+4])) / h**5
        before, after = (float(event[k]) for k in ("before", "after"))
        require(stamp <= spline["t"] and math.isclose(integral, after, rel_tol=1.e-7,
                                                      abs_tol=1.e-10), (key, "published integral"))
        if event["status"] == "accepted":
            require(0. < float(event["alpha"]) <= 1 and after < before, (key, "accepted"))
        else:
            require(float(event["alpha"]) == 0. and after == before, (key, "unchanged"))
    return len(events)


def flights(name, out):
    source = RESULTS/name
    cfg = PROTOCOL["closed_loop"]
    maps = read(ROOT/"config/flights.json")
    records = []
    decisions = 0
    last_ns = 0
    for i in range(cfg["repeats_per_scene_and_method"]):
        for j, scene in enumerate(cfg["scenes"]):
            modes = ("base", "guard") if (i+j) % 2 == 0 else ("guard", "base")
            for mode in modes:
                flight_id = f"{scene}_{i+1:02d}_{mode}"
                records.append(flight_id)
                m = read(source/flight_id/"mission.json")
                pad = (PROTOCOL["supplementary_closed_loop_padding_m"]
                       if name == "reserve" and mode == "guard" else None)
                inflation = PROTOCOL["footprint"]["inflation_m"] if name == "footprint" else None
                require(m["inputs"] == maps[scene] and m["mode"] == mode and m["scene"] == scene
                        and not m["capture"] and m["timeout"] == cfg["timeout_s"]
                        and m.get("map_inflation_m") == inflation
                        and m.get("protected_padding_m") == pad, (name, flight_id, "protocol"))
                require(m["start_ns"] > last_ns, (name, flight_id, "order"))
                decisions += check_events(m, name, flight_id)
                last_ns = m["start_ns"] + int(m["elapsed"]*1e9)
    require(set(records) == {p.parent.name for p in source.glob("*/mission.json")},
            name+" flight count")
    status = list(rows(RESULTS/"engineering"/(name+"-exits.csv")))
    require(sorted(r["run"] for r in status) == sorted(records), name+" shutdown log IDs")
    for log in status:
        # The untouched point cloud renderer had an exception on teardown only.
        code, lock = ("-6", "1") if name == "flights" else ("0", "0")
        require(log["pcl_exit"] == code and log["lock_error_after_sigint"] == lock and
                log["saved_before_sigint"] == "1" and float(log["sigint_after_last_odom_s"]) > 0
                and log["other_nonzero"] == "0", (name, log["run"], "shutdown"))
    run("analysis/flights.py", source, "--out", out)
    run("analysis/attitude.py", source, "--out", out)
    for table in ("flights.csv", "summary.csv", "pairs.csv", "attitude.csv", "attitude_summary.csv"):
        compare_csv(source/table, out/table)
    overall = next(r for r in rows(out/"pairs.csv") if r["scene"] == "overall")
    arrived = {r["run"]: r["arrived"] for r in rows(out/"flights.csv")}
    require(all(r["arrived"] == arrived[r["run"]] for r in status), name+" shutdown vs flight")
    print(f"{name} 共 {len(records)} 次飞行，{decisions} 次平滑决策与下发样条一致。"
          "指令、执行顺序、姿态、桨盘几何和配对结果通过复核。"
          f"逐对平均降幅 {float(overall['change_pct']):.2f}%。", flush=True)


def recoveries(jobs):
    for split in ("test", "holdout"):
        folder = RESULTS/"recovery"/split
        scenes = read((RESULTS/"test" if split == "test" else folder)/"scenes.json")
        lo, hi = PROTOCOL[split+"_seeds_per_family"]
        require({(s["family"], s["seed"]) for s in scenes}
                == {(k,i) for k in FAMILIES for i in range(lo,hi+1)}, "Recovery inputs")
        report = run("recovery/check.py", folder, "--jobs", jobs)
        require((folder/"grid.csv.gz").is_file(), "Missing GridMap verification")
        print(split, "后备求解与机身净空复核通过。", report.splitlines()[-1], flush=True)


def point_clouds(name, out):
    from complex_run import schedule, check
    cfg = PROTOCOL[name]
    maps = RESULTS/"complex/maps"
    folder = RESULTS/name
    last_ns, count, records = 0, 0, set()
    for flight_id, scene, mode in schedule(cfg):
        m = read(folder/flight_id/"mission.json")
        check(m, scene, mode, cfg, maps)
        require(m["start_ns"] > last_ns, (name, flight_id, "order"))
        last_ns = m["start_ns"]+int(m["elapsed"]*1.e9)
        count += check_events(m, name, flight_id)
        records.add(flight_id)
    require(records == {p.parent.name for p in folder.glob("*/mission.json")}, name)
    status = list(rows(RESULTS/"engineering"/(name+"-exits.csv")))
    require(sorted(r["run"] for r in status) == sorted(records), name+" shutdown log IDs")
    run("analysis/complex_metrics.py", folder, "--maps", maps, "--out", out)
    tables = ["flights.csv", "summary.csv", "pairs.csv"]
    if cfg["guided"]:
        run("analysis/guidance.py", folder, "--out", out)
        run("analysis/robustness.py", folder, "--tables", out)
        tables += ["guidance.csv", "paired_detail.csv", "motion.csv", "robustness.csv"]
    for table in tables:
        compare_csv(folder/table, out/table)
    arrived = {r["run"]: r["arrived"] for r in rows(out/"flights.csv")}
    for row in status:
        require(row["arrived"] == arrived[row["run"]] and row["pcl_exit"] == "0"
                and row["other_nonzero"] == "0" and row["saved_before_sigint"] == "1"
                and float(row["sigint_after_last_odom_s"])>0, (name,row["run"],"shutdown"))
    print(f"{name} 的 {len(records)} 次点云飞行与 {count} 次平滑决策通过复核。", flush=True)


def replay(tmp):
    # Recompute screen values and profiles from the scratch tables. Only the
    # small mission headers / input tables used by the manifest are copied.
    files = ["test/scenes.json", "test/measurements.csv.gz",
             "recovery/test/summary.csv", "recovery/holdout/summary.csv",
             "recovery/test/cases.csv", "recovery/test/trials.csv.gz",
             "layers_reverse/perlin305_01_guard/mission.json"]
    for series, cases in (("flights",["slalom_01","passage_01","rise_01"]),
                          ("complex",["forest360_01","perlin127_01","perlin305_01","perlin305_03"]),
                          ("terminal",["perlin305_01"]),
                          ("complex_guide",["perlin127_03"])):
        files += [f"{series}/{case}_{mode}/mission.json" for case in cases for mode in ("base","guard")]
    for path in files:
        dest = tmp/path
        dest.parent.mkdir(exist_ok=True,parents=True)
        shutil.copyfile(RESULTS/path,dest)
    (tmp/"figures").mkdir()
    for path in (RESULTS/"figures").glob("rviz_*.png"):
        shutil.copyfile(path, tmp/"figures"/path.name)
    run("analysis/replay.py", "--root", tmp)
    master = read(RESULTS/"replay.json")
    require(master == read(tmp/"replay.json"), "Replay manifest")
    for item in master["clouds"]+[master["diagnostic"],master["finish"]]:
        for key in ("cloud","baseline","improved"):
            require((RESULTS/item[key]).is_file(),item[key])
    for key in ("cloud","probe","actual"):
        require((RESULTS/master["approach"][key]).is_file(),master["approach"][key])
    for key in ("cloud","cmd","actual","source"):
        require((RESULTS/master["braking"][key]).is_file(),master["braking"][key])
    for path in (tmp/"profiles").glob("*.csv.gz"):
        compare_csv(RESULTS/"profiles"/path.name, path)
    print("视频清单与局部轨迹曲线通过复核。")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--compare-test", type=Path, help="also compare a fresh test run, excluding timing")
    parser.add_argument("--jobs", type=int, default=4)
    args = parser.parse_args()
    if not __debug__ or os.environ.get("PYTHONOPTIMIZE"):
        parser.error("Run verification with Python assertions enabled")
    require(args.jobs > 0, "jobs must be positive")
    require(list(FAMILIES) == PROTOCOL["families"], "Scenario order")
    check_digests()
    if args.compare_test:
        compare_test(args.compare_test)
    stock()
    with TemporaryDirectory(prefix="ugp-verify-") as work:
        tmp = Path(work)
        for split in ("pilot", "test"):
            local(split, tmp/split, args.jobs)
        for group in ("flights", "reserve", "replication", "footprint"):
            flights(group, tmp/group)
        recoveries(args.jobs)
        for scene in PROTOCOL["complex"]["scenes"]:
            run("scripts/dense_maps.py", scene, RESULTS/"complex/maps", "--verify")
        run("analysis/complex_tests.py")
        run("analysis/frame_tests.py")
        for group in ("complex_pilot", "complex_guide", "complex", "reverse", "terminal",
                      "adaptive_reverse", "adaptive", "envelope_reverse", "envelope", "layers_reverse", "layers"):
            point_clouds(group, tmp/group)
        run("analysis/terminal.py", "--out", tmp/"terminal")
        for table in ("probe.csv", "approach.csv"):
            compare_csv(RESULTS/"terminal"/table, tmp/"terminal"/table)
        print("终点短路径的初末状态、导数上界、点云净距和区域内飞行记录通过复核。")
        run("analysis/resolution.py", "--out", tmp/"engineering")
        for table in ("resolution.csv", "decisions.csv"):
            compare_csv(RESULTS/"engineering"/table, tmp/"engineering"/table)
        print("变步长搜索的试算起点、图边长度和在线选择通过复核。")
        run("analysis/retries.py", "--out", tmp/"engineering")
        compare_csv(RESULTS/"engineering/retries.csv", tmp/"engineering/retries.csv")
        print("新增障碍触发重试的区间、下一条控制指令和桨盘余量通过复核。")
        run("analysis/envelope.py", "--out", tmp/"engineering")
        for table in ("offsets.csv", "contact.csv", "lookahead.csv"):
            compare_csv(RESULTS/"engineering"/table, tmp/"engineering"/table)
        print("跟踪偏差分布、桨盘相交位置与包络参数通过复核。")
        run("analysis/intervention.py", "--out", tmp/"engineering")
        for table in ("braking.csv", "layer_search.csv", "brake_events.csv"):
            compare_csv(RESULTS/"engineering"/table, tmp/"engineering"/table)
        print("分层搜索的折线、制动接管时刻、初末状态与三阶导数通过复核。")
        run("analysis/swept.py", "--out", tmp/"engineering")
        compare_csv(RESULTS/"engineering/swept.csv", tmp/"engineering/swept.csv")
        print("里程计采样间隔内的机体中心和四个桨盘插值检查通过复核。")
        replay(tmp)
        run("analysis/overview.py", "--out", tmp/"flights_zh.csv")
        compare_csv(RESULTS/"flights_zh.csv", tmp/"flights_zh.csv")
        print(run("tools/review/check.py").strip())
        print(run("tools/video/recordings.py", "--check").strip())
        print(run("tools/video/check_film.py").strip())
    print("全部归档复核完成。")


if __name__ == "__main__":
    main()
