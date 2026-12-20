#!/usr/bin/env python3
"""Check both directions of the reverse-flight frame conversion."""
from pathlib import Path
import sys
import numpy as np
from scipy.spatial.transform import Rotation
from attitude import rotation

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"scripts"))
from reverse_frame import in_simulator, restore


def main():
    rng = np.random.RandomState(417)
    R = np.diag([-1.,-1.,1.])
    n = 50
    od = rng.normal(size=(n,14))
    od[:,7:11] = Rotation.from_rotvec(od[:,1:4]).as_quat()
    cmd = rng.normal(size=(n,13))
    cmd[:,10] = np.linspace(-np.pi,np.pi,n,endpoint=False)
    spline = [{"controls": cmd[:,1:4].tolist()}]
    scene = {"start":[18.,0.,1.],"goal":[-18.,0.,1.]}
    assert scene == in_simulator(in_simulator(scene))
    a,b = od.tolist(),cmd.tolist()
    restore(a,b,spline)
    np.testing.assert_allclose(np.asarray(a)[:,1:4],od[:,1:4]@R)
    np.testing.assert_allclose(np.asarray(a)[:,4:7],od[:,4:7]@R)
    np.testing.assert_allclose(rotation(np.asarray(a)),R@rotation(od),atol=1.e-12)
    np.testing.assert_allclose(np.asarray(a)[:,11:14],od[:,11:14])
    for j in (1,4,7):
        np.testing.assert_allclose(np.asarray(b)[:,j:j+3],cmd[:,j:j+3]@R)
    np.testing.assert_allclose(np.exp(1j*np.asarray(b)[:,10]),-np.exp(1j*cmd[:,10]),atol=1.e-12)
    np.testing.assert_allclose(spline[0]["controls"],cmd[:,1:4]@R)
    restore(a,b,spline)
    # Twice around z changes the quaternion sign, keeping the rotation.
    od[:,7:11] *= -1.
    np.testing.assert_allclose(a,od,atol=1.e-12)
    np.testing.assert_allclose(b,cmd,atol=1.e-12)
    np.testing.assert_allclose(spline[0]["controls"],cmd[:,1:4])
    print("反向飞行坐标和姿态转换通过复核。")


if __name__ == "__main__":
    main()
