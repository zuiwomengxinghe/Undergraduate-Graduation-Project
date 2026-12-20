#!/usr/bin/env python3
"""Check the disk and center swept between consecutive recorded positions and attitudes.

The playback interpolates position linearly and orientation on the shortest rotation arc.
Bounds apply to that interpolant. Keep the original sampled decisions as a separate column.
"""
import argparse
from functools import lru_cache
import json
from pathlib import Path

import numpy as np
import pandas as pd
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from attitude import ARM, HUBS, RADIUS, disk_radius_to_box
from complex_metrics import HALF, HALF_DIAGONAL
from flights import table
from overview import ORDER

ROOT = Path(__file__).resolve().parents[1] / 'results'
PAD = 1.e-7  # extra meters for bounds and binary/decimal conversions
MAX_DEPTH = 16


def matrix(q):
    r = Rotation.from_quat(q)
    return r.as_matrix() if hasattr(r, 'as_matrix') else r.as_dcm()


def bisect(q0, q1):
    mid = q0 + q1
    return mid/np.linalg.norm(mid)


def interval(p0, p1, q0, q1, t0, t1, box, rotor, angle, info, depth=0):
    """Return an actual intersection time if one is found, recording unresolved leaves."""
    info['nodes'] += 1
    info['depth'] = max(info['depth'], depth)
    p, q, t = .5*(p0+p1), bisect(q0, q1), .5*(t0+t1)
    shift = .5*np.linalg.norm(p1-p0)
    if rotor < 0:
        if np.any(p < box[:3]-shift-PAD) or np.any(p > box[3:]+shift+PAD):
            return None
        if np.all((p >= box[:3]) & (p <= box[3:])):
            return float(t)
    else:
        frame = matrix(q)
        hub = p + frame @ HUBS[rotor]
        # Every material point of the disk is at most ARM+RADIUS from the center.
        # Transform an upper bound on its motion into an expansion of the box.
        reach = shift + .5*(ARM+RADIUS)*angle + PAD
        expanded = box + np.array([-1., -1., -1., 1., 1., 1.])*reach
        if disk_radius_to_box(hub, frame[:, :2], expanded) > RADIUS + PAD:
            return None
        if disk_radius_to_box(hub, frame[:, :2], box) < RADIUS - PAD:
            return float(t)
    if depth >= MAX_DEPTH:
        info['unresolved'] += 1
        return None
    hit = interval(p0, p, q0, q, t0, t, box, rotor, angle/2, info, depth+1)
    if hit is not None:
        return hit
    return interval(p, p1, q, q1, t, t1, box, rotor, angle/2, info, depth+1)


@lru_cache(1)
def cloud(filename):
    with np.load(filename, allow_pickle=False) as z:
        xyz = np.array(z['xyz'], dtype=float, order='C')
    return cKDTree(xyz)


def candidates(root, inputs, hubs, radii):
    # For a hit anywhere along an interval the midpoint hub must be within
    # RADIUS + half its maximum path length of the relevant obstacle.
    if 'boxes' in inputs:
        for j, b in enumerate(inputs['boxes']):
            box = np.asarray(b)
            d = np.linalg.norm(hubs-np.clip(hubs, box[:3], box[3:]), axis=1)
            for i in np.flatnonzero(d <= radii+PAD):
                yield i, j, box
    else:
        tree = cloud(root/'complex/maps'/(inputs['map']+'.npz'))
        possible = np.flatnonzero(tree.query(hubs)[0] <= radii + HALF_DIAGONAL + PAD)
        for i in possible:
            for j in sorted(tree.query_ball_point(hubs[i], radii[i]+HALF_DIAGONAL+PAD)):
                c = tree.data[j]
                if np.linalg.norm(np.maximum(np.abs(hubs[i]-c)-HALF, 0.)) <= radii[i]+PAD:
                    yield i, j, np.r_[c-HALF, c+HALF]


def check(root, inputs, od, gap, center, sampled):
    p = od[:, 1:4]
    q = od[:, 7:11].copy()
    q /= np.linalg.norm(q, axis=1)[:, None]
    q0, q1 = q[:-1], q[1:].copy()
    q1[(q0*q1).sum(axis=1)<0] *= -1
    # Rotation angle is twice the angle between the aligned unit quaternions.
    angles = 4*np.arctan2(np.linalg.norm(q1-q0, axis=1), np.linalg.norm(q1+q0, axis=1))
    shift = .5*np.linalg.norm(np.diff(p, axis=0), axis=1)
    motion = shift + .5*ARM*angles
    info = dict(intervals=len(shift), max_hub_motion_m=motion.max(),
                center_lower_m=center-shift.max()-PAD, sphere_lower_m=gap-motion.max()-PAD,
                sampled_hit=int(sampled), candidates=0, nodes=0, depth=0, unresolved=0,
                witness_s=None, rotor=None, obstacle=None, result='bounded')
    if sampled:
        info['result'] = 'sample_hit'
        return info
    if min(info['sphere_lower_m'], info['center_lower_m']) > 0.:
        return info
    m = .5*(p[1:]+p[:-1])
    r = matrix(q0+q1)
    info['result'] = 'refined'
    for rotor in range(-1, len(HUBS)):
        if rotor < 0:
            if info['center_lower_m'] > 0.:
                continue
            hubs, radii = m, shift
        else:
            if info['sphere_lower_m'] > 0.:
                continue
            hubs, radii = m + r @ HUBS[rotor], motion + RADIUS
        for i, j, box in candidates(root, inputs, hubs, radii):
            info['candidates'] += 1
            t = interval(p[i], p[i+1], q0[i], q1[i], od[i, 0], od[i+1, 0], box, rotor, angles[i], info)
            if t is not None:
                info.update(witness_s=t, rotor=rotor, obstacle=j, result='between_hit')
                return info
    if info['unresolved']:
        info['result'] = 'unresolved'
    return info


def tests():
    # Both recorded poses miss this miniature box. The +x propeller crosses it in the middle.
    od = np.zeros((2, 14))
    od[:, 0] = [0., 1.]
    od[:, 10] = [1., -1.]
    od[:, 2] = [-.1, .1]
    for z, expected in [(0., 'between_hit'), (.01, 'refined')]:
        inputs = {'boxes': [[.30, -.01, z, .31, .01, z+.01]]}
        out = check(None, inputs, od, .03, .30, False)
        if out['result'] != expected:
            raise ValueError(str(out))
    # A 1.4 radian turn around Z with hub near (0.26, 0, 0) only at the midpoint.
    od[:, 2] = 0.
    od[:, 9] = np.sin([-.35, .35])
    od[:, 10] = np.cos([-.35, .35])
    out = check(None, {'boxes': [[.30, -.01, -.005, .31, .01, .005]]}, od, .02, .30, False)
    if out['witness_s'] != .5:
        raise ValueError('Rotation test')
    # A collision away from the midpoint also needs to be found.
    od[:, 9] = 0.
    od[:, 10] = 1.
    od[:, 3] = [-.02, .06]
    out = check(None, {'boxes': [[.30, -.01, -.001, .31, .01, .001]]}, od, -.018, .30, False)
    if out['witness_s'] != .25 or out['depth'] != 1:
        raise ValueError('Subdivision test')
    od[:, 3] = 0.
    # A stationary center and disk should also survive a quaternion sign flip.
    od[:, 9] = 0.
    od[:, 10] = [1., -1.]
    inputs = {'boxes': [[.40, -.01, -.005, .41, .01, .005]]}
    out = check(None, inputs, od, .078, .40, False)
    if out['result'] != 'bounded' or out['max_hub_motion_m'] > 1.e-12:
        raise ValueError('Quaternion sign test')


def audit(root, groups):
    data, tasks = [], []
    for group in groups:
        d = root/group
        flights = pd.read_csv(d/'flights.csv')
        if (d/'attitude.csv').is_file():
            angles = pd.read_csv(d/'attitude.csv')[['run', 'disk_samples', 'envelope_gap']]
            flights = flights.merge(angles, on='run', validate='one_to_one')
        for r in flights.itertuples(index=False):
            tasks.append((r.scene, group, r.run, r))
    for _, group, run, f in sorted(tasks):
        d = root/group/run
        mission = json.loads((d/'mission.json').read_text(encoding='utf8'))
        od = table(d, 'odom')
        if len(od) != f.odom_count or np.any(np.diff(od[:, 0]) <= 0.):
            raise ValueError(run)
        info = check(root, mission['inputs'], od, f.envelope_gap, f.min_distance,
                     f.disk_samples > 0 or f.intersects > 0)
        data.append(dict(group=group, run=run, mode=f.mode, arrived=f.arrived, **info))
    return pd.DataFrame(data).sort_values(['group','run'])


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--root', type=Path, default=ROOT)
    ap.add_argument('--out', type=Path)
    ap.add_argument('--groups', nargs='+', default=[name for name, _ in ORDER])
    args = ap.parse_args()
    tests()
    result = audit(args.root, args.groups)
    dest = args.out or args.root/'engineering'
    dest.mkdir(parents=True, exist_ok=True)
    result.to_csv(dest/'swept.csv', index=False, float_format='%.12g')
    print(pd.crosstab(result.group, result.result).to_string())
    print(result.result.value_counts().to_dict(), 'intervals', result.intervals.sum())
    print(result[result.result.isin(('between_hit', 'unresolved'))].to_string(index=False))
