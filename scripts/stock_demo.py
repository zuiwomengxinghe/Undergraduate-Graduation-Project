#!/usr/bin/env python3
"""One stock ROS flight, independent of the controlled trials.

export UGP_WS=$HOME/stock_ws
JOBS=4 bash scripts/build.sh --vanilla
source "$UGP_WS/devel/setup.bash"
python3 -B scripts/stock_demo.py ~/stock_run
python3 -B scripts/stock_demo.py --verify results/stock

On Noetic, upstream pcl_render_node can report boost::lock_error during
simultaneous SIGINT shutdown. Check only the log suffix after capture closes.
Raw ROS logs stay outside the published recording.
"""
import argparse
import csv
import gzip
from hashlib import sha256
import io
import json
import os
from pathlib import Path
import re
import tempfile
import time

import numpy as np
from scipy.interpolate import BSpline
from scipy.spatial import cKDTree

from assemble import REVISION, SRC
from runtime import master, process, WS

LAUNCH = ["roslaunch", "ego_planner", "run_in_sim.launch"]
START = [-18., 0., 0.]
GOAL = [0., -2., 1.]  # Free endpoint in seed 127. The straight segment crosses the cloud.
SHAPE = (400, 400, 30)
ORIGIN_DM = np.array([-200, -200, 0])
ODOM = "t_ns x y z vx vy vz qx qy qz qw"
CMD = "t_ns x y z vx vy vz ax ay az traj_id"
FILES = ["map.npz", "odom.csv.gz", "cmd.csv.gz", "splines.json.gz"]


def xyz(v):
    return [v.x, v.y, v.z]


def digest(blob):
    return sha256(blob).hexdigest()


def cloud_xyz(msg):
    """Read XYZ without interpreting PCL padding as a fourth coordinate."""
    fields = {f.name: f for f in msg.fields}
    if msg.height != 1 or msg.is_bigendian or any(
            fields[k].datatype != fields[k].FLOAT32 for k in "xyz"):
        raise ValueError("Unexpected mockamap point format")
    return np.column_stack([np.ndarray((msg.width,), "<f4", msg.data,
                                       fields[k].offset, (msg.point_step,)) for k in "xyz"])


def save_map(folder, msg):
    # Upstream Perlin generator visits x, y, z in that order, at 0.1 m pitch.
    points = cloud_xyz(msg)
    ijk = np.rint(points.astype(float) * 10).astype(int) - ORIGIN_DM
    grid = np.zeros(SHAPE, dtype=bool)
    grid[tuple(ijk.T)] = True
    np.savez_compressed(folder/"map.npz", bits=np.packbits(grid), shape=SHAPE,
                        origin_dm=ORIGIN_DM)
    return dict(frame=msg.header.frame_id, points=len(points), resolution_m=0.1,
                xyz_f32le_sha256=digest(points.tobytes()),
                encoding="C-order occupancy in xyz, unpackbits, (argwhere(grid)+origin_dm)/10 m")


def store_csv(file, header, rows, t0, end):
    stream = io.StringIO()
    writer = csv.writer(stream, lineterminator="\n")
    writer.writerow(header.split())
    for stamp, *values in rows:
        if t0 <= stamp <= end:
            writer.writerow([stamp-t0, *values])
    file.write_bytes(gzip.compress(stream.getvalue().encode(), mtime=0))


def at_goal(pos, vel):
    return ((np.linalg.norm(np.subtract(pos, GOAL), axis=-1) < .20)
            & (np.linalg.norm(vel, axis=-1) < .15))


def wait_for_arrival(rows, t0, live, timeout=40):
    i, hold, end = 0, None, t0
    until = time.monotonic() + timeout + 3.
    while live.poll() is None and time.monotonic() < until:
        while i < len(rows):
            row = rows[i]
            i += 1
            if row[0] < t0:
                continue
            end = row[0]
            if not at_goal(row[1:4], row[4:7]):
                hold = None
            elif hold is None:
                hold = end
            elif end-hold >= 500_000_000:
                return end
            if end-t0 >= timeout*10**9:
                return end
        time.sleep(.01)
    raise RuntimeError("Launch or odometry ended early")


def record(folder, live):
    import rospy
    from ego_planner.msg import Bspline
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry, Path as Waypoints
    from quadrotor_msgs.msg import PositionCommand
    from rosgraph_msgs.msg import Log
    from sensor_msgs.msg import PointCloud2

    rospy.init_node("stock_flight_recorder", disable_signals=True)
    odom, cmds, plans, echoes, clouds, warnings = [], [], [], [], [], []

    def on_odom(m):
        q = m.pose.pose.orientation
        odom.append((m.header.stamp.to_nsec(), *xyz(m.pose.pose.position),
                     *xyz(m.twist.twist.linear), q.x, q.y, q.z, q.w))

    def on_cmd(m):
        cmds.append((m.header.stamp.to_nsec(), *xyz(m.position), *xyz(m.velocity),
                     *xyz(m.acceleration), m.trajectory_id))

    def on_warning(m):
        if m.name == "/ego_planner_node" and "emergency stop" in m.msg.lower():
            warnings.append(m.header.stamp.to_nsec())

    sub = [rospy.Subscriber(topic, cls, callback, queue_size=1000) for topic, cls, callback in (
        ("/visual_slam/odom", Odometry, on_odom),
        ("/planning/pos_cmd", PositionCommand, on_cmd),
        ("/planning/bspline", Bspline, plans.append),
        ("/waypoint_generator/waypoints", Waypoints, echoes.append),
        ("/pcl_render_node/cloud", PointCloud2, lambda m: clouds.append(m.width)),
        ("/rosout", Log, on_warning))]
    pub = rospy.Publisher("/move_base_simple/goal", PoseStamped, queue_size=1)
    msg = rospy.wait_for_message("/map_generator/global_cloud", PointCloud2, timeout=35.)
    keys = "seed type x_length y_length z_length resolution fill complexity fractal attenuation"
    params = {key: rospy.get_param("/mockamap_node/"+key) for key in keys.split()}
    cloud = save_map(folder, msg)
    started = time.monotonic()
    while True:
        if time.monotonic()-started > 25 or live.poll() is not None:
            raise RuntimeError("Stock ROS nodes did not become ready")
        if (len(odom) >= 100 and pub.get_num_connections() and
                all(s.get_num_connections() for s in sub[:5]) and time.monotonic()-started > 2.):
            state = np.array(odom[-50:])[:, 1:7]
            if (np.linalg.norm(state[:, :3]-START, axis=1).max() < .005 and
                    np.linalg.norm(state[:, 3:], axis=1).max() < .01):
                break
        time.sleep(.05)

    goal = PoseStamped()
    goal.header.frame_id = "world"
    goal.pose.position.x, goal.pose.position.y, goal.pose.position.z = GOAL
    goal.pose.orientation.w = 1.
    goal.header.stamp = rospy.Time.now()
    t0 = goal.header.stamp.to_nsec()
    pub.publish(goal)
    print(f"Sent single goal {GOAL} on {len(msg.data)//msg.point_step} points", flush=True)
    end = wait_for_arrival(odom, t0, live)
    time.sleep(.1)
    for s in sub:
        s.unregister()
    if len(echoes) != 1 or [xyz(p.pose.position) for p in echoes[0].poses] != [GOAL]:
        raise RuntimeError("Expected exactly one matching upstream waypoint")
    store_csv(folder/"odom.csv.gz", ODOM, odom, t0, end)
    store_csv(folder/"cmd.csv.gz", CMD, cmds, t0, end)
    splines = [dict(t_ns=m.start_time.to_nsec()-t0, traj_id=m.traj_id, order=m.order,
                    knots=list(m.knots), controls=[xyz(p) for p in m.pos_pts])
               for m in plans if t0 <= m.start_time.to_nsec() <= end]
    (folder/"splines.json.gz").write_bytes(gzip.compress(
        json.dumps(splines, allow_nan=False, separators=(",", ":")).encode(), mtime=0))
    rospy.signal_shutdown("Recording finished")
    return dict(upstream=REVISION, launch=" ".join(LAUNCH), mockamap=params, cloud=cloud,
                goal_m=GOAL, goal_frame=goal.header.frame_id, goal_stamp_ns=t0,
                waypoint_t_ns=echoes[0].header.stamp.to_nsec()-t0,
                waypoint_m=xyz(echoes[0].poses[0].pose.position),
                local_clouds_nonempty_with_warmup=sum(n > 0 for n in clouds),
                emergency_stop_warnings_ns=[t-t0 for t in warnings if t0 <= t <= end],
                time_origin="goal_stamp_ns (t_ns is relative to the single goal)",
                arrival_rule="odom distance < 0.20 m and speed < 0.15 m/s for >= 0.50 s")


def pcl_shutdown_code(logs):
    pattern = rb"process\[pcl_render_node-\d+\]: SIGINT killed with return value (-?\d+)"
    for path in (logs/"roslog").glob("*/roslaunch*.log"):
        match = re.search(pattern, path.read_bytes())
        if match:
            return int(match.group(1))
    return None


def check_commands(splines, commands):
    """Reconstruct each recorded position command using its trajectory ID and stamp."""
    worst = 0.
    for s in splines:
        rows = commands[commands[:, -1] == s["traj_id"]]
        if not len(rows):
            continue  # May be superseded before the next command timer tick.
        t = (rows[:, 0]-s["t_ns"]) * 1e-9
        curve = BSpline(s["knots"], s["controls"], s["order"])
        u = np.clip(t + curve.t[curve.k], curve.t[curve.k], curve.t[-curve.k-1])
        worst = max(worst, np.linalg.norm(curve(u)-rows[:, 1:4], axis=1).max())
    if worst > 1e-8:
        raise ValueError("Position commands do not reproduce from the recorded splines")
    return worst


def measure(folder, info):
    """Recompute flight statistics offline. Distances refer to sampled points, not a vehicle hull."""
    with np.load(folder/"map.npz") as data:
        grid = np.unpackbits(data["bits"]).reshape(data["shape"])
        points = ((np.argwhere(grid)+data["origin_dm"])/10.).astype("<f4")
    if (len(points) != info["cloud"]["points"] or
            digest(points.tobytes()) != info["cloud"]["xyz_f32le_sha256"]):
        raise ValueError("Packed map did not reconstruct the recorded XYZ stream")
    if (info["upstream"] != REVISION or info["launch"] != " ".join(LAUNCH) or
            info["goal_m"] != GOAL or info["waypoint_m"] != GOAL or
            info["mockamap"]["seed"] != 127 or info["mockamap"]["type"] != 1):
        raise ValueError("Goal/seed mismatch")
    odom = np.loadtxt(folder/"odom.csv.gz", delimiter=",", skiprows=1, ndmin=2)
    cmds = np.loadtxt(folder/"cmd.csv.gz", delimiter=",", skiprows=1, ndmin=2)
    splines = json.loads(gzip.decompress((folder/"splines.json.gz").read_bytes()))
    ids = [s["traj_id"] for s in splines]
    if not ids or any(len(s["knots"]) != len(s["controls"])+s["order"]+1 for s in splines):
        raise ValueError("Missing or malformed spline data")
    if (not len(cmds) or not len(odom) or not set(cmds[:, -1]).issubset(ids) or
            np.any(np.diff(ids) != 1) or
            not all(np.isfinite(a).all() and np.all(np.diff(a[:, 0]) > 0) for a in (odom, cmds))):
        raise ValueError("Check trajectory IDs, timestamps and numeric values")
    p = odom[:, 1:4]
    velocity = np.linalg.norm(odom[:, 4:7], axis=1)
    error = np.linalg.norm(p-GOAL, axis=1)
    outside = np.flatnonzero(~at_goal(p, odom[:, 4:7]))
    i = outside[-1]+1 if len(outside) else 0
    held = int(odom[-1, 0]-odom[i, 0]) if i < len(odom) else 0
    tree = cKDTree(points)
    straight = np.linspace(START, GOAL, 2001)
    return dict(arrived=held >= 500_000_000, elapsed_s=odom[-1, 0]*1e-9, held_s=held*1e-9,
                odom_samples=len(p), command_samples=len(cmds), published_splines=len(ids),
                max_position_command_reconstruction_error_m=check_commands(splines, cmds),
                replacements=len(ids)-1, start_m=p[0].tolist(), final_m=p[-1].tolist(),
                final_error_m=error[-1], final_speed_mps=velocity[-1], peak_speed_mps=velocity.max(),
                path_length_m=np.linalg.norm(np.diff(p, axis=0), axis=1).sum(),
                min_odom_to_cloud_m=tree.query(p)[0].min(),
                min_straight_2001_samples_to_cloud_m=tree.query(straight)[0].min())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("--verify", action="store_true", help="check a recording without ROS")
    args = parser.parse_args()
    folder = args.folder.resolve()
    report = folder/"summary.json"
    if args.verify:
        info = json.loads(report.read_text())
    else:
        import rospkg
        pkg = WS/"src/planner/plan_manage"
        if (Path(rospkg.RosPack().get_path("ego_planner")).resolve() != pkg or
                (pkg/"extension").exists()):
            raise SystemExit("Source the fresh --vanilla workspace and set UGP_WS first")
        hashes = {}
        for name in ["launch/run_in_sim.launch", "launch/simulator.xml", "launch/advanced_param.xml",
                     "src/planner_manager.cpp", "src/ego_replan_fsm.cpp", "CMakeLists.txt"]:
            if (pkg/name).read_bytes() != (SRC/"planner/plan_manage"/name).read_bytes():
                raise SystemExit("Stock workspace differs from upstream: " + name)
            hashes[name] = digest((pkg/name).read_bytes())
        folder.mkdir(parents=True, exist_ok=False)
        logs = Path(tempfile.mkdtemp(prefix="stock_logs-", dir=Path.home()))
        print("Private ROS logs:", logs, flush=True)
        os.environ["ROS_HOME"] = str(logs)
        log = logs/"simulation.log"
        with master(logs), process(LAUNCH, log) as live:
            info = record(folder, live)
            before = log.stat().st_size
        info["shutdown_boost_lock_error"] = b"boost::lock_error" in log.read_bytes()[before:]
        info["shutdown_pcl_render_node_return_code"] = pcl_shutdown_code(logs)
        info["stock_files_sha256"] = hashes
        info["files_sha256"] = {f: digest((folder/f).read_bytes()) for f in FILES}
    if any(digest((folder/f).read_bytes()) != info["files_sha256"][f] for f in FILES):
        raise ValueError("Recording checksum mismatch")
    result = measure(folder, info)
    if args.verify:
        for key, value in result.items():
            np.testing.assert_allclose(value, info["flight"][key], rtol=1e-9, atol=1e-10)
    else:
        info["flight"] = result
        report.write_text(json.dumps(info, indent=2, allow_nan=False)+"\n")
    print(json.dumps(result, ensure_ascii=False, indent=2))
    if not result["arrived"]:
        raise SystemExit("Goal not reached within 40 seconds")


if __name__ == "__main__":
    main()
