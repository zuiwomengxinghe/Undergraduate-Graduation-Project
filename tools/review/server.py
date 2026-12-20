#!/usr/bin/env python3
"""Read-only, local replay of paired ROS flights. Uses the Python 3 standard library."""
import argparse
import csv
import functools
import gzip
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import re
import struct
from urllib.parse import urlsplit
from zipfile import ZipFile

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
RESULTS = ROOT / "results"
SERIES = {
    "complex": ("八图对照", "转弯引导"),
    "reverse": ("交换起终点", "转弯引导"),
    "terminal": ("终点复验", "终点短接"),
    "adaptive_reverse": ("变步长反向", "变步长引导"),
    "adaptive": ("变步长正向", "变步长引导"),
    "envelope_reverse": ("跟踪包络反向", "跟踪包络引导"),
    "envelope": ("跟踪包络八图", "跟踪包络引导"),
    "layers_reverse": ("垂向分层反向", "分层包络引导"),
    "layers": ("垂向分层八图", "分层包络引导"),
    "complex_guide": ("六图对照", "短程引导"),
    "complex_pilot": ("点云初试", "等时平滑"),
    "flights": ("典型场景", "等时平滑"),
    "footprint": ("扩大地图膨胀", "等时平滑"),
    "reserve": ("扩大保护余量", "等时平滑"),
    "replication": ("独立复跑", "等时平滑"),
}
NAMES = {"slalom": "交错立柱", "passage": "双门通道", "rise": "低墙越障"}
MODES = ("base", "guard")
STATIC = {"/": ("index.html", "text/html"), "/review.css": ("review.css", "text/css"),
          "/review.js": ("review.js", "application/javascript"),
          "/scene.js": ("scene.js", "application/javascript"), "/mark.svg": ("mark.svg", "image/svg+xml")}


def read_json(p):
    return json.loads(p.read_text(encoding="utf-8"))


def as_json(obj):
    return json.dumps(obj, ensure_ascii=False, separators=(",", ":"), allow_nan=False).encode("utf-8")


def title(key):
    return NAMES.get(key, key.replace("perlin", "噪声 ").replace("forest", "柱环 "))


def rows(file):
    with file.open(encoding="utf-8", newline="") as f:
        return {x["run"]: x for x in csv.DictReader(f)}


def catalog(results=RESULTS):
    """Restrict file access to complete base/guard pairs which occur in the published CSVs."""
    groups, pairs, maps = [], {}, set()
    protocol = read_json(ROOT / "config/protocol.json")
    for key, (name, method) in SERIES.items():
        d = results / key
        if not (d / "flights.csv").is_file():
            continue
        stats = rows(d / "flights.csv")
        attitude = rows(d / "attitude.csv") if (d / "attitude.csv").is_file() else {}
        scenes = []
        for scene in protocol.get(key, {}).get("scenes", protocol["closed_loop"]["scenes"]):
            flights = []
            for run in sorted(stats):
                if not re.fullmatch(re.escape(scene) + r"_[0-9]+_base", run):
                    continue
                pair = run[:-5]
                no = int(pair.split("_")[-1])
                names = [pair + "_" + k for k in MODES]
                if not all(k in stats for k in names):
                    continue
                pid = f"{key}-{pair}"
                pairs[pid] = [(d / k, dict(stats[k], **attitude.get(k, {}))) for k in names]
                flights.append(dict(id=pid, number=no))
            if flights:
                if scene not in NAMES:
                    maps.add(scene)
                scenes.append(dict(id=scene, title=title(scene), flights=flights))
        if scenes:
            groups.append(dict(id=key, title=name, method=method, scenes=scenes))
    return groups, pairs, maps


def detail(group):
    runs = []
    for folder, r in group:
        mission = read_json(folder / "mission.json")
        if runs and mission["inputs"] != inputs:
            raise ValueError("Map or endpoint mismatch")
        inputs = mission["inputs"]
        if "map" in inputs:
            scene = mission["scene"]
            if scene != r["scene"] or scene != inputs["map"]:
                raise ValueError("The mission and its table refer to different maps")
            pinned = read_json(RESULTS / "complex/maps" / (scene + ".json"))
            if inputs["xyz_f32le_sha256"] != pinned["xyz_f32le_sha256"]:
                raise ValueError("The recorded flight uses a different XYZ array")
        sources, comparisons = {}, {}
        pending = None
        for _, line in mission["events"]:
            if line.startswith("[resolution]"):
                entry = dict(x.split("=", 1) for x in line.split()[1:] if "=" in x)
                if entry["changed"] == "1":
                    pending = [float(entry[k]) for k in ("coarse", "fine")]
            elif line.startswith("[route-wait]"):
                pending = None
            elif line.startswith("[route]"):
                entry = dict(x.split("=", 1) for x in line.split()[1:] if "=" in x)
                key = int(entry["id"])
                sources[key] = entry["src"]
                if pending:
                    comparisons[key] = pending
                    pending = None
        outgoing = []
        for s in mission["splines"]:
            outgoing.append(dict(t=s["t"], h=s["knots"][4]-s["knots"][3],
                                 ctrl=s["controls"], src=sources.get(s["traj_id"]),
                                 change=comparisons.get(s["traj_id"])))
        clean = r["arrived"] == "1" and not int(r["disk_samples"]) and not int(r["intersects"])
        runs.append(dict(splines=outgoing, elapsed=mission["elapsed"], arrived=mission["arrived"],
                         clean=clean, integral=float(r["reference_jerk"]) if r["reference_jerk"] else None,
                         error=float(r["tracking_rmse"]) if r["tracking_rmse"] else None,
                         hit=float(r["first_hit_s"]) if r.get("first_hit_s") else None, hits=int(r["disk_samples"]),
                         length=float(r["length"]), gap_time=float(r["gap_t"]),
                         gap=float(r["envelope_gap"]), end_error=float(r["terminal_error"])))
    return dict(inputs=inputs, runs=runs)


@functools.lru_cache(maxsize=3)
def points(scene):
    """Forward little-endian float32 coordinates in original order, without resampling."""
    with ZipFile(RESULTS / "complex/maps" / (scene + ".npz")) as zip_file:
        raw = zip_file.read("xyz.npy")
    header_fmt = "<H" if raw[6] == 1 else "<I"
    offset = 8 + struct.calcsize(header_fmt) + struct.unpack_from(header_fmt, raw, 8)[0]
    meta = read_json(RESULTS / "complex/maps" / (scene + ".json"))
    if b"'<f4'" not in raw[:offset] or b"'fortran_order': False" not in raw[:offset] or \
            len(raw) - offset != meta["points"]*12:
        raise ValueError("Unexpected XYZ array format")
    return gzip.compress(raw[offset:], compresslevel=3, mtime=0)


class Handler(BaseHTTPRequestHandler):
    def send_data(self, raw, mime, compressed=False, cache=False):
        self.send_response(200)
        self.send_header("Content-Type", mime)
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Cross-Origin-Resource-Policy", "same-origin")
        self.send_header("Content-Security-Policy", "default-src 'self'; object-src 'none'; frame-ancestors 'none'")
        self.send_header("Cache-Control", "private, max-age=3600" if cache else "no-cache")
        if compressed:
            self.send_header("Content-Encoding", "gzip")
        self.send_header("Content-Length", str(len(raw)))
        self.end_headers()
        self.wfile.write(raw)

    def do_GET(self):
        if self.headers.get("Host", "").split(":")[0].lower() not in ("localhost", "127.0.0.1"):
            return self.send_error(403)
        path = urlsplit(self.path).path
        groups, pairs, maps = self.server.flights
        parts = path.strip("/").split("/")
        try:
            if path in STATIC:
                name, kind = STATIC[path]
                return self.send_data((HERE / name).read_bytes(), kind + "; charset=utf-8")
            if path == "/api/catalog":
                return self.send_data(as_json(groups), "application/json")
            if len(parts) == 3 and parts[:2] == ["api", "map"] and parts[-1] in maps:
                return self.send_data(points(parts[-1]), "application/octet-stream", True, True)
            if len(parts) == 3 and parts[:2] == ["api", "pair"] and parts[-1] in pairs:
                raw = gzip.compress(as_json(detail(pairs[parts[-1]])), compresslevel=3)
                return self.send_data(raw, "application/json", True)
            if (len(parts) == 4 and parts[:2] == ["api", "odom"]
                    and parts[2] in pairs and parts[3] in MODES):
                folder, _ = pairs[parts[2]][MODES.index(parts[3])]
                return self.send_data((folder / "odom.csv.gz").read_bytes(), "text/csv", True, True)
            return self.send_error(404)
        except (BrokenPipeError, ConnectionResetError):
            pass  # The browser may cancel downloads when the user switches maps.


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8726)
    parser.add_argument("--open", action="store_true", help="open the default web browser")
    parser.add_argument("--results", type=Path, default=RESULTS,
                        help="read a new run's archive directory in place of the published flight records")
    args = parser.parse_args()
    groups, pairs, maps = catalog(args.results.expanduser().resolve())
    if not pairs:
        parser.error("No complete flight pairs. Use the archive directory from scripts/reproduce.sh.")
    with ThreadingHTTPServer(("127.0.0.1", args.port), Handler) as server:
        server.flights = groups, pairs, maps
        url = f"http://127.0.0.1:{server.server_port}/"
        print(f"本地回放  {url}    共 {len(pairs)} 对飞行。按 Ctrl+C 退出。", flush=True)
        if args.open:
            import webbrowser
            webbrowser.open(url)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
