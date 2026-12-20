"""Prepare a disposable catkin source tree without editing the upstream submodule."""
import argparse
import hashlib
from pathlib import Path
import subprocess

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / "external" / "ego-planner" / "src"
DIGEST = "9bde15c7332e790cb5e462748ed27dc03cb4c83547b072a9ea4588e6cea17673"
RENDERER = "b3aa52105f4304e5cc8c86f7667014b90a2910fcf527aae30b58dacea28c0552"
REVISION = "bfda51284c8c1b476043255a8145ef925a3778a5"


def resync(src, dst, exclude=None):
    dst.mkdir(parents=True, exist_ok=True)
    # Use a checksum because DrvFS and ext4 have different timestamp precision.
    extra = ["--exclude=" + exclude] if exclude else []
    subprocess.run(["rsync", "-rclt", "--exclude=__pycache__", *extra, str(src) + "/", str(dst) + "/"],
                   check=True)


def write_changed(path, text):
    if not path.exists() or path.read_text() != text:
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text)


def prepare(ws, vanilla):
    if ws == ROOT or ROOT in ws.parents or SRC in ws.parents or ws == Path.home():
        raise SystemExit("Choose a dedicated build folder outside the repository.")
    src = ws / "src"
    flag = ws / ".ugp-workspace"
    if src.exists() and not flag.exists() and any(src.iterdir()):
        raise SystemExit("This directory contains another workspace. Set UGP_WS to an empty directory.")
    if vanilla and (src/"planner/plan_manage/extension").exists():
        raise SystemExit("Use a separate UGP_WS for --vanilla, e.g. UGP_WS=$HOME/stock_ws")
    if (SRC.parent/".git").exists():
        rev = subprocess.check_output(["git", "-C", str(SRC.parent), "rev-parse", "HEAD"],
                                      text=True).strip()
        if rev != REVISION:
            raise SystemExit("Run git submodule update --init --recursive to restore the pinned upstream.")
    manager_rel = Path("planner/plan_manage/src/planner_manager.cpp")
    raw = (SRC / manager_rel).read_text()
    if hashlib.sha256(raw.encode()).hexdigest() != DIGEST:
        raise SystemExit("Unexpected upstream planner. Check the pinned submodule revision.")
    src.mkdir(parents=True, exist_ok=True)
    flag.touch()
    resync(SRC / "planner", src / "planner", "/plan_manage/CMakeLists.txt" if not vanilla else None)
    resync(SRC / "uav_simulator", src / "uav_simulator", "/local_sensing/src/pointcloud_render_node.cpp")
    # Git for Windows may check out the Kinetic top-level symlink as plain text.
    entry = src / "CMakeLists.txt"
    if not entry.is_symlink():
        if entry.exists():
            raise SystemExit("Unexpected file at " + str(entry))
        entry.symlink_to("/opt/ros/noetic/share/catkin/cmake/toplevel.cmake")
    plan = src / "planner/plan_manage"
    # ROS Noetic: release the point-cloud timer before the static TimerManager
    # is destroyed. Common to both nodes. Does not change the callback or rate.
    rel = Path("uav_simulator/local_sensing/src/pointcloud_render_node.cpp")
    render = (SRC / rel).read_text()
    if hashlib.sha256(render.encode()).hexdigest() != RENDERER:
        raise SystemExit("Unexpected CPU renderer. Check upstream revision.")
    if vanilla:
        write_changed(src / rel, render)
        print("Prepared the stock EGO-Planner source.")
        return
    scoped = render.replace("ros::Timer local_sensing_timer;\n", "").replace(
        "  local_sensing_timer =", "  ros::Timer local_sensing_timer =")
    assert scoped.count("ros::Timer local_sensing_timer =") == 1
    write_changed(src / rel, scoped)
    resync(ROOT / "extension", plan / "extension")
    # The official node and paired benchmark always compile the untouched manager.
    # Only the new executable uses this second translation unit.
    mark = "    updateTrajInfo(pos, ros::Time::now());"
    assert raw.count(mark) == 1
    hooked = '#include "online.hpp"\n' + raw.replace(mark,
        '    ugp::applyOnline(pos, *grid_map_, pp_.max_vel_, pp_.max_acc_);\n' + mark)
    write_changed(plan / "extension/online_manager.cpp", hooked)
    base = (SRC / "planner/plan_manage/CMakeLists.txt").read_text()
    write_changed(plan / "CMakeLists.txt", base + "\ninclude(extension/targets.cmake)\n")
    print("Stock manager SHA-256 (LF)", DIGEST)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("workspace", type=Path)
    ap.add_argument("--vanilla", action="store_true", help="only build upstream targets")
    args = ap.parse_args()
    prepare(args.workspace.resolve(), args.vanilla)
