#!/usr/bin/env python3
"""Capture real upstream map publications once and replay the identical XYZ samples to both planners."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial import cKDTree

from runtime import master, process, ROOT
from stock_demo import cloud_xyz


def perlin(seed, complexity):
    return {"seed":seed, "update_freq":.5, "resolution":.1, "x_length":40, "y_length":40,
            "z_length":3, "type":1, "complexity":complexity, "fill":.12, "fractal":1,
            "attenuation":.1}


def forest(num):
    # The inactive XML example lists the radius limits in descending order.
    return {"init_state_x":-18., "init_state_y":0., "map/x_size":40., "map/y_size":40.,
            "map/z_size":3., "map/resolution":.1, "map/obs_num":num, "map/circle_num":200,
            "ObstacleShape/lower_rad":.5, "ObstacleShape/upper_rad":.7,
            "ObstacleShape/lower_hei":0., "ObstacleShape/upper_hei":3.,
            "ObstacleShape/radius_l":.5, "ObstacleShape/radius_h":.7,
            "ObstacleShape/z_l":.7, "ObstacleShape/z_h":.8, "ObstacleShape/theta":.5,
            "sensing/radius":5., "sensing/rate":10., "min_distance":1.2}


MAPS = {"perlin127":perlin(127,.05), "perlin211":perlin(211,.03),
        "forest200":forest(200), "forest320":forest(320),
        "perlin181":perlin(181,.04), "forest260":forest(260),
        "perlin305":perlin(305,.045), "forest360":forest(360)}


def acquire(name, folder):
    import rospy
    from sensor_msgs.msg import PointCloud2
    launch = ET.Element("launch")
    is_noise = name.startswith("perlin")
    package, binary = ("mockamap","mockamap_node") if is_noise else ("map_generator","random_forest")
    node = ET.SubElement(launch,"node",pkg=package,type=binary,name=binary,output="screen")
    if is_noise:
        ET.SubElement(node,"remap",{"from":"/mock_map","to":"/map_generator/global_cloud"})
    for k,v in MAPS[name].items():
        ET.SubElement(node,"param",name=k,type="int" if isinstance(v,int) else "double",value=str(v))
    xml = folder/"map.launch"
    ET.ElementTree(launch).write(xml,encoding="utf-8",xml_declaration=True)
    with master(folder), process(["roslaunch",xml],folder/"map.log"):
        rospy.init_node("complex_map_recorder", disable_signals=True)
        msg=rospy.wait_for_message("/map_generator/global_cloud", PointCloud2,timeout=60)
        assert msg.header.frame_id=="world"
        xyz=cloud_xyz(msg)
        rospy.signal_shutdown("Saved upstream XYZ")
    return xyz


def free_end(tree, nominal):
    # Upstream waypointCallback fixes goal height at 1 m. Choose before any planning.
    grid = np.array([(x,y,1.) for x in range(145,191) for y in range(-70,71)],float)
    grid[:,0] *= np.sign(nominal)*.1
    grid[:,1] *= .1
    grid = grid.round(1)
    score = (grid[:,0]-nominal)**2+grid[:,1]**2
    order = np.argsort(score,kind="stable")
    ok = tree.query(grid[order])[0] >= .85
    if not ok.any():
        raise ValueError("No endpoint with 0.85 m center-to-point clearance")
    return grid[order][ok][0].tolist()


def describe(name, xyz):
    assert xyz.ndim==2 and xyz.shape[1]==3 and xyz.dtype==np.dtype("<f4") and np.isfinite(xyz).all()
    digest = sha256(xyz.tobytes()).hexdigest()
    if name=="perlin127":
        original=json.loads((ROOT/"results/stock/summary.json").read_text())
        assert digest==original["cloud"]["xyz_f32le_sha256"]
    tree=cKDTree(xyz)
    start=free_end(tree,-18.)
    goal=free_end(tree,18.)
    chord=np.linspace(start,goal,3601)
    direct=tree.query(chord,p=np.inf)[0] <= .0500001
    return {"start":start,"goal":goal,"map":name,"size":[40.,40.,3.],"points":len(xyz),
            "generator":"mockamap" if "seed" in MAPS[name] else "random_forest",
            "parameters":MAPS[name], "xyz_f32le_sha256":digest,
            "straight_m":float(np.linalg.norm(np.subtract(start,goal))),
            "straight_samples":len(chord),"occupied_samples":int(direct.sum()),
            "occupied_runs":int(direct[0])+int(np.sum(np.diff(direct.astype(int))>0))}


def read_xyz(scene, path):
    with np.load(path/(scene["map"]+".npz"),allow_pickle=False) as file:
        a=np.ascontiguousarray(file["xyz"])
    if sha256(a.tobytes()).hexdigest()!=scene["xyz_f32le_sha256"]:
        raise ValueError("Unexpected point cloud")
    return a


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("name",choices=list(MAPS))
    ap.add_argument("folder",type=Path)
    ap.add_argument("--verify",action="store_true")
    args=ap.parse_args()
    maps=args.folder.resolve()
    path=maps/(args.name+".npz")
    meta=maps/(args.name+".json")
    if args.verify:
        scene=json.loads(meta.read_text())
        xyz=read_xyz(scene,maps)
        assert describe(args.name,xyz)==scene
    else:
        if path.exists() or meta.exists():
            raise SystemExit("Use a fresh output directory for a new point cloud.")
        with tempfile.TemporaryDirectory() as tmp:
            xyz=acquire(args.name,Path(tmp))
        scene=describe(args.name,xyz)
        maps.mkdir(exist_ok=True,parents=True)
        np.savez_compressed(path,xyz=xyz)
        meta.write_text(json.dumps(scene,indent=2)+"\n")
    print(args.name,json.dumps({k:v for k,v in scene.items() if k!="parameters"}),flush=True)


if __name__=="__main__":
    main()
