"""A half turn about z aligns the fixed initial simulator heading with a reverse mission.

The rotation is its own inverse. Angular velocities of the SO(3) simulator are
body-frame quantities and remain unchanged. Original point-cloud coordinates
and the saved trajectories use the common map frame.
"""
import math


def turn(point):
    return [-point[0], -point[1], point[2]]


def in_simulator(scene):
    return dict(scene, start=turn(scene["start"]), goal=turn(scene["goal"]))


def restore(odometry, commands, splines):
    for od in odometry:
        od[1:4] = turn(od[1:4])
        od[4:7] = turn(od[4:7])
        x,y,z,w = od[7:11]
        od[7:11] = [-y,x,w,-z]  # (0, 0, 1, 0) * q, in xyzw notation
    for cmd in commands:
        for j in (1,4,7):
            cmd[j:j+3] = turn(cmd[j:j+3])
        cmd[10] = (cmd[10] % (2*math.pi))-math.pi
    for s in splines:
        s["controls"] = [turn(point) for point in s["controls"]]
