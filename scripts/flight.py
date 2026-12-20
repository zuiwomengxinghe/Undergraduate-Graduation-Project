#!/usr/bin/env python3
"""Record a ROS 1 SO(3) flight using upstream simulation and local point-cloud sensing."""
import argparse
from contextlib import ExitStack
import csv
import json
from pathlib import Path
import os
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

import numpy as np
from runtime import master, process, ROOT, WS
import reverse_frame

LAUNCH = WS/"src/planner/plan_manage/launch"
SCENES = json.loads((ROOT/"config/flights.json").read_text())
MAPS = ROOT/"results/complex/maps"


def make_launch(scenario, mode, dest, pad=None, inflation=None, guided=False, bend=False, terminal=False, adaptive=False, envelope=False, layered=False):
    """Retain upstream ROS wiring. Replace only map source, initial state and common parameters."""
    sim = ET.parse(LAUNCH/"simulator.xml").getroot()
    stock = ET.parse(LAUNCH/"run_in_sim.launch").getroot()
    launch = ET.Element("launch")
    attrs = {"map_size_x_": 20., "map_size_y_": 12., "map_size_z_": 4.,
             "odometry_topic": "/visual_slam/odom", "odom_topic": "/visual_slam/odom"}
    if "map" in scenario:
        attrs.update(dict(zip(("map_size_x_","map_size_y_","map_size_z_"), scenario["size"])))
    attrs.update(dict(zip(("init_x", "init_y", "init_z"), scenario["start"])))
    for name, value in attrs.items():
        ET.SubElement(launch, "arg", name=name, value=str(value))
    binary = "ego_planner_node" if mode == "base" else "ego_guard_node"
    planner = ET.SubElement(launch, "node", pkg="ego_planner", name="ego_planner_node",
                            type="ego_route_node" if guided else binary,
                            required="true", output="screen")
    ET.SubElement(planner, "rosparam", command="load", file=str(ROOT/"config/planner.yaml"))
    if guided:
        ET.SubElement(planner,"param",name="ugp/smooth",type="bool",value=str(mode=="guard").lower())
    if bend:
        ET.SubElement(planner,"param",name="ugp/bend",type="bool",value="true")
    if adaptive:
        ET.SubElement(planner,"param",name="ugp/adaptive",type="bool",value="true")
    if envelope:
        ET.SubElement(planner,"param",name="ugp/envelope",type="bool",value="true")
    if layered:
        ET.SubElement(planner,"param",name="ugp/layered",type="bool",value="true")
    if terminal:
        ET.SubElement(planner,"param",name="ugp/terminal",type="bool",value="true")
    if "map" in scenario:
        params = dict(zip(("map_size_x","map_size_y","map_size_z"), scenario["size"]))
        params.update(ground_height=-.01, virtual_ceil_height=2.5, visualization_truncate_height=2.4)
        for key,val in params.items():
            ET.SubElement(planner,"param",name="grid_map/"+key,type="double",value=str(val))
    if inflation is not None:
        ET.SubElement(planner, "param", name="grid_map/obstacles_inflation",
                      type="double", value=str(inflation))
    if mode == "guard" and pad is not None:
        ET.SubElement(planner, "param", name="ugp/protected_padding", type="double", value=str(pad))
    for name, topic in [("/odom_world", "/visual_slam/odom"), ("/grid_map/odom", "/visual_slam/odom"),
                        ("/grid_map/cloud", "/ugp/unused" if guided else "/pcl_render_node/cloud"),
                        ("/grid_map/pose", "/pcl_render_node/camera_pose"),
                        ("/grid_map/depth", "/pcl_render_node/depth")]:
        ET.SubElement(planner, "remap", {"from": name, "to": topic})
    for node in stock.findall("node")+sim.findall("node"):
        if node.get("pkg") not in ("mockamap", "map_generator"):
            launch.append(node)
    ET.ElementTree(launch).write(str(dest), encoding="utf-8", xml_declaration=True)


def xyz(v):
    return [v.x, v.y, v.z]


def cloud(scene, maps=MAPS, reverse=False):
    from sensor_msgs.point_cloud2 import create_cloud_xyz32
    from std_msgs.msg import Header
    import rospy
    if "map" in scene:
        from dense_maps import read_xyz
        from sensor_msgs.msg import PointCloud2, PointField
        data = read_xyz(scene, maps)
        # PCL XYZ points have a 16-byte stride. Preserve the exact float32 stream.
        array = np.ones((len(data),4),dtype="<f4")
        array[:,:3] = data
        if reverse:
            array[:,:2] *= -1.
        return PointCloud2(header=Header(frame_id="world",stamp=rospy.Time.now()),
                           height=1,width=len(data),is_bigendian=False,is_dense=True,
                           fields=[PointField(k,4*i,PointField.FLOAT32,1)
                                   for i,k in enumerate("xyz")],
                           point_step=16,row_step=16*len(data),data=array.tobytes())
    blocks = []
    for box in scene["boxes"]:
        axes = [(np.arange(round(box[k]*10), round(box[k+3]*10)) + 0.5)/10. for k in range(3)]
        blocks.append(np.stack(np.meshgrid(*axes, indexing="ij"), axis=-1).reshape(-1, 3))
    return create_cloud_xyz32(Header(frame_id="world", stamp=rospy.Time.now()), np.vstack(blocks))


def write_csv(path, columns, rows, t0, end):
    with path.open("w", newline="") as f:
        out = csv.writer(f, lineterminator="\n")
        out.writerow(columns.split())
        for stamp, *state in rows:
            if t0 <= stamp <= end:
                out.writerow([f"{(stamp-t0)*1e-9:.9f}"] +
                             [f"{x:.10g}" if isinstance(x, float) else x for x in state])


def record(args, path, scene, launch_path, stack):
    import rospy
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import PointCloud2
    from quadrotor_msgs.msg import PositionCommand
    from ego_planner.msg import Bspline
    from rosgraph_msgs.msg import Log
    rospy.init_node("flight_recorder", disable_signals=True)
    odometry, commands, splines, events = [], [], [], []
    perception = [0, 0]
    markers = None
    if args.capture:
        from visualize_ros import FlightMarkers
        markers = FlightMarkers(scene, args.mode)

    def on_odom(msg):
        q = msg.pose.pose.orientation
        odometry.append([msg.header.stamp.to_nsec(), *xyz(msg.pose.pose.position),
                         *xyz(msg.twist.twist.linear), q.x, q.y, q.z, q.w,
                         *xyz(msg.twist.twist.angular)])
        if markers:
            markers.feed(msg)

    def on_cmd(msg):
        commands.append([msg.header.stamp.to_nsec(), *xyz(msg.position), *xyz(msg.velocity),
                         *xyz(msg.acceleration), msg.yaw, msg.yaw_dot, msg.trajectory_id])

    def on_spline(msg):
        splines.append(dict(ns=msg.start_time.to_nsec(), traj_id=msg.traj_id, order=msg.order,
                            knots=list(msg.knots), controls=[xyz(x) for x in msg.pos_pts]))

    def on_log(msg):
        if msg.name == "/ego_planner_node":
            events.append((msg.header.stamp.to_nsec(), msg.msg))

    def on_cloud(msg):
        perception[0] += 1
        perception[1] += int(msg.width > 0)

    subs = [rospy.Subscriber(topic, cls, func, queue_size=1000) for topic, cls, func in [
        ("/visual_slam/odom", Odometry, on_odom), ("/planning/pos_cmd", PositionCommand, on_cmd),
        ("/planning/bspline", Bspline, on_spline), ("/pcl_render_node/cloud", PointCloud2, on_cloud),
        ("/rosout", Log, on_log)]]
    pub = rospy.Publisher("/map_generator/global_cloud", PointCloud2, latch=True, queue_size=1)
    goal = rospy.Publisher("/move_base_simple/goal", PoseStamped, queue_size=1)
    pub.publish(cloud(scene,args.maps,args.reverse))
    live = stack.enter_context(process(["roslaunch", launch_path], path/"simulation.log"))
    if args.capture:
        if not os.environ.get("UGP_PRIVATE_XVFB"):
            raise RuntimeError("Use capture.sh for an isolated X11 display.")
        env = {**os.environ, "LIBGL_ALWAYS_SOFTWARE": "1", "QT_QPA_PLATFORM": "xcb",
               "DISABLE_ROS1_EOL_WARNINGS": "1",
               "QT_X11_NO_MITSHM": "1", "LP_NUM_THREADS": "4"}
        rviz = "complex.rviz" if "map" in scene else "demo.rviz"
        stack.enter_context(process(["rviz", "-d", ROOT/"config"/rviz], path/"rviz.log", env))
    def settled():
        if len(odometry) < 100:
            return False
        recent = np.asarray(odometry[-50:])[:, 1:7]
        return (np.linalg.norm(recent[:, :3]-scene["start"], axis=1).max() < .005
                and np.linalg.norm(recent[:, 3:], axis=1).max() < .01)

    tstart = time.monotonic()
    while not (settled() and perception[1] >= 4 and goal.get_num_connections()
               and subs[2].get_num_connections() and subs[1].get_num_connections()
               and time.monotonic()-tstart > (7 if args.capture else 2.8)):
        if live.poll() is not None or time.monotonic()-tstart > 35.:
            raise RuntimeError(f"ROS readiness failed: odom={len(odometry)}, state={odometry[-1:]}, clouds={perception}, "
                               f"goal={goal.get_num_connections()}. Inspect {path}/simulation.log")
        time.sleep(.05)
    if args.envelope:
        active_bounds = [rospy.get_param("/ego_planner_node/ugp/active_"+key) for key in ("horizontal","vertical")]
        if active_bounds != [.442,.18]:
            raise RuntimeError("Unexpected tracking envelope")
        if args.layered:
            height = rospy.get_param("/ego_planner_node/ugp/active_layer")
            braking = rospy.get_param("/ego_planner_node/ugp/active_braking")
            if height != .005 or not braking:
                raise RuntimeError("Unexpected layer thickness")
    if args.inflation is not None:
        actual = rospy.get_param("/ego_planner_node/grid_map/obstacles_inflation")
        if abs(actual-args.inflation) > 1.e-10:
            raise RuntimeError(f"Unexpected map inflation {actual}")
    if "map" in scene:
        actual_size = [rospy.get_param("/ego_planner_node/grid_map/map_size_"+k) for k in "xyz"]
        if actual_size != scene["size"] or scene["goal"][2] != 1.:
            raise RuntimeError("Unexpected map size or waypoint height")
    if args.capture and args.movie:
        stack.enter_context(process([
            "ffmpeg", "-hide_banner", "-nostdin", "-loglevel", "warning",
            "-video_size", "1600x900", "-framerate", "30", "-draw_mouse", "0",
            "-f", "x11grab", "-i", os.environ["DISPLAY"], "-an", "-c:v", "libx264",
            "-threads", "4", "-pix_fmt", "yuv420p", "-preset", "veryfast", "-crf", "16",
            "-n", path/"rviz.mp4"], path/"ffmpeg.log"))
        time.sleep(.65)
    m = PoseStamped()
    m.header.frame_id = "world"
    m.pose.position.x, m.pose.position.y, m.pose.position.z = scene["goal"]
    m.pose.orientation.w = 1.
    m.header.stamp = rospy.Time.now()
    t0 = m.header.stamp.to_nsec()
    if markers:
        markers.begin(m.header.stamp.to_sec())
    goal.publish(m)
    print("Goal sent", args.scene, args.mode, flush=True)
    end = t0
    hold = None
    arrived = False
    next_index = len(odometry)
    snap = 0
    started = time.monotonic()
    while (end-t0)*1e-9 < args.timeout and time.monotonic()-started < args.timeout+3:
        if live.poll() is not None:
            raise RuntimeError(f"ROS process quit early. Inspect {path}/simulation.log")
        while next_index < len(odometry):
            row = odometry[next_index]
            next_index += 1
            end = row[0]
            close = (np.linalg.norm(np.subtract(row[1:4], scene["goal"])) < 0.20
                     and np.linalg.norm(row[4:7]) < 0.15)
            if close and hold is None:
                hold = end
            if not close:
                hold = None
            if hold is not None and end-hold >= 500000000:
                arrived = True
                break
        if args.capture and (end-t0)*1e-9 >= (snap+1)*1.:
            snap += 1
            subprocess.run(["import", "-window", "root", str(path/f"rviz-{snap:02d}.png")],
                           check=True, timeout=5)
        if arrived:
            break
        time.sleep(.015)
    time.sleep(.1)
    for sub in subs:
        sub.unregister()
    if args.reverse:
        reverse_frame.restore(odometry, commands, splines)
        scene = reverse_frame.in_simulator(scene)
    write_csv(path/"odom.csv", "t x y z vx vy vz qx qy qz qw wx wy wz", odometry, t0, end)
    write_csv(path/"cmd.csv", "t x y z vx vy vz ax ay az yaw yaw_dot traj_id", commands, t0, end)
    kept = [dict(s) for s in splines if t0 <= s["ns"] <= end]
    for s in kept:
        s["t"] = (s.pop("ns")-t0)*1e-9
    saved = dict(scene=args.scene, mode=args.mode, capture=args.capture, arrived=arrived,
                 elapsed=(end-t0)*1e-9, timeout=args.timeout, start_ns=t0, inputs=scene, splines=kept,
                 events=[[(t-t0)*1e-9, m] for t, m in events if t0 <= t <= end],
                 nonempty_clouds_including_warmup=perception[1])
    if args.reverse:
        saved["map_from_sim_yaw_deg"] = 180
    if args.inflation is not None:
        saved["map_inflation_m"] = actual
    if args.guided:
        saved["guidance"] = "local-cloud-bend" if args.bend else "local-cloud"
        if args.adaptive:
            saved["guidance"] = "local-cloud-adaptive"
        if args.envelope:
            saved["guidance"] = "local-cloud-envelope"
            saved["envelope_m"] = active_bounds
        if args.layered:
            saved["guidance"] = "local-cloud-layers"
            saved["layer_height_m"] = height
            saved["braking"] = braking
        if args.terminal:
            saved["guidance"] = "local-cloud-terminal"
    if args.mode == "guard" and args.pad is not None and kept:
        if not any(f"pad={args.pad:.3f}" in event for _, event in saved["events"]):
            raise RuntimeError("No log confirming the requested padding. Rebuild the online node.")
        saved["protected_padding_m"] = args.pad
    (path/"mission.json").write_text(json.dumps(saved, ensure_ascii=False, indent=2)+"\n")
    print(f"Arrived={arrived}, elapsed={saved['elapsed']:.3f} s, {len(kept)} splines", flush=True)
    rospy.signal_shutdown("Mission recorded")
    if (not kept or not commands or not odometry) and ("map" not in scene or arrived):
        raise RuntimeError("No usable flight data. Inspect the logs.")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("scene", help="slalom, passage, rise, or a stored complex map name")
    parser.add_argument("--maps", type=Path, default=MAPS)
    parser.add_argument("--reverse", action="store_true", help="swap the endpoints of an upstream-cloud flight")
    parser.add_argument("--guided", action="store_true", help="use incremental local-cloud guidance")
    parser.add_argument("--adaptive", action="store_true", help="compare coarse and fine searches on detours")
    parser.add_argument("--envelope", action="store_true", help="use a cylindrical tracking envelope")
    parser.add_argument("--layered", action="store_true", help="use fine vertical occupancy for certification")
    parser.add_argument("--terminal", action="store_true", help="check a direct approach in observed space")
    parser.add_argument("--bend", action="store_true", help="allow a longer constrained fit at tight turns")
    parser.add_argument("mode", choices=["base", "guard"])
    parser.add_argument("dest", type=Path)
    parser.add_argument("--timeout", type=float, default=22.)
    parser.add_argument("--pad", type=float, help="guard: minimum pad in m for modified spans")
    parser.add_argument("--inflation", type=float, help="shared horizontal map inflation in m")
    parser.add_argument("--capture", action="store_true", help="reserved for scripts/capture.sh")
    parser.add_argument("--movie", action="store_true", help="add a native screen recording in capture mode")
    args = parser.parse_args()
    if args.inflation is not None and not 0. <= args.inflation <= 1.:
        parser.error("--inflation requires a value between 0 and 1 m.")
    if args.pad is not None and (args.mode != "guard" or not 0. <= args.pad <= 1.):
        parser.error("--pad requires guard mode and a value between 0 and 1 m.")
    if args.layered and not args.envelope:
        parser.error("--layered requires --envelope")
    if args.envelope and not args.adaptive:
        parser.error("The envelope trial also uses --adaptive")
    if args.terminal and args.adaptive:
        parser.error("Test --terminal and --adaptive separately")
    if (args.terminal or args.adaptive) and (not args.bend or args.mode != "guard" or args.pad != .03 or args.inflation != .322):
        parser.error("--terminal and --adaptive require guard --guided --bend --pad .03 --inflation .322")
    if args.bend and not args.guided:
        parser.error("--bend requires --guided")
    folder = args.dest.resolve()
    if (folder/"mission.json").exists():
        sys.exit("Flight already exists. Provide an empty run directory.")
    if args.scene in SCENES:
        if args.reverse:
            parser.error("--reverse is only available for upstream point clouds")
        scene = SCENES[args.scene]
    else:
        from dense_maps import MAPS as available
        if args.scene not in available:
            parser.error("Unknown scene")
        scene = json.loads((args.maps/(args.scene+".json")).read_text())
        if scene["map"] != args.scene:
            parser.error("Unexpected scene description")
        if args.reverse:
            scene["start"], scene["goal"] = scene["goal"], scene["start"]
            scene = reverse_frame.in_simulator(scene)
    with master(folder), ExitStack() as stack:
        launch = folder/"flight.launch"
        make_launch(scene, args.mode, launch, args.pad, args.inflation, args.guided, args.bend, args.terminal, args.adaptive, args.envelope, args.layered)
        record(args, folder, scene, launch, stack)


if __name__ == "__main__":
    main()
