#!/usr/bin/env python3
"""Check the replay catalogue against every flight's published metadata. No GUI required."""
import csv
import gzip
from hashlib import sha256
import json

from server import RESULTS, ROOT, SERIES, as_json, catalog, detail, points, read_json


def main():
    protocol = read_json(ROOT / "config/protocol.json")
    groups, pairs, maps = catalog()
    assert {x["id"] for x in groups} == set(SERIES)
    assert maps == set(protocol["complex"]["scenes"])
    for scene in maps:
        xyz = gzip.decompress(points(scene))
        meta = read_json(RESULTS / "complex/maps" / (scene + ".json"))
        assert sha256(xyz).hexdigest() == meta["xyz_f32le_sha256"]
    with (RESULTS/"engineering/decisions.csv").open(encoding="utf-8") as records:
        choices = {(x["batch"],x["run"],int(x["issued"])):(float(x["coarse"]),float(x["fine"]))
                   for x in csv.DictReader(records) if int(x["changed"]) and int(x["issued"])}
    with (RESULTS/"terminal/approach.csv").open(encoding="utf-8") as records:
        last = {x["run"]:int(x["uses"]) for x in csv.DictReader(records) if x["batch"]=="terminal"}
    for group in groups:
        key = group["id"]
        cfg = protocol.get(key, {})
        if "scenes" not in cfg:
            cfg = protocol["closed_loop"]
        expected = cfg["repeats_per_scene_and_method"]
        assert [x["id"] for x in group["scenes"]] == cfg["scenes"]
        for scene in group["scenes"]:
            assert [x["number"] for x in scene["flights"]] == list(range(1, expected + 1))
            for pair in scene["flights"]:
                paths = pairs[pair["id"]]
                data = json.loads(as_json(detail(paths)))
                for (folder, row), flight in zip(paths, data["runs"]):
                    assert len(flight["splines"]) == int(row["splines"])
                    assert flight["arrived"] == bool(int(row["arrived"]))
                    assert abs(flight["elapsed"] - float(row["elapsed"])) < 1e-7
                    assert 0 <= flight["gap_time"] <= flight["elapsed"] + 1e-7
                    assert (flight["hit"] is None) == (flight["hits"] == 0)
                    assert (folder / "odom.csv.gz").is_file()
                    splines = flight["splines"]
                    assert sum(s["src"]=="finish" for s in splines)==(last[folder.name] if key=="terminal" else 0)
                    for i,s in enumerate(splines,1):
                        want = choices.pop((key,folder.name,i),None)
                        assert bool(s["change"]) == bool(want)
                        if want:
                            assert all(abs(a-b)<1.e-6 for a,b in zip(s["change"],want))
    assert not choices
    print(f"三维回放的 {len(groups)} 组 {len(pairs)} 对飞行与 {len(maps)} 份点云通过复核。")


if __name__ == "__main__":
    main()
