"""Test FK(IK(target)) for every leg of the final standing-zero URDF."""

import os

import numpy as np

from kinematics import LEGS, URDFKinematics


HERE = os.path.dirname(os.path.abspath(__file__))
URDF = os.path.abspath(os.path.join(HERE, "../urdf/Quad_with_payload_original_meshes.urdf"))


def test_case(robot, leg, original_angles):
    target = robot.foot_fk(leg, original_angles)
    recovered, residual = robot.foot_ik(leg, target, initial=np.zeros(3))
    fk_after_ik = robot.foot_fk(leg, recovered)
    error = fk_after_ik - target

    print("%s" % leg)
    print("  original angles: %.6f %.6f %.6f rad" % tuple(original_angles))
    print("  target:          %+.6f %+.6f %+.6f m" % tuple(target))
    print("  recovered:       %.6f %.6f %.6f rad" % tuple(recovered))
    print("  FK(IK(target)):   %+.6f %+.6f %+.6f m" % tuple(fk_after_ik))
    print("  position error:   %.9f m (%.6f mm)" % (np.linalg.norm(error), np.linalg.norm(error) * 1000.0))
    print("  PASS" if np.linalg.norm(error) < 1e-6 else "  FAIL")
    return np.linalg.norm(error)


robot = URDFKinematics(URDF)
print("URDF:", URDF)
print("Testing FK(IK(target)) for all four legs\n")

cases = {
    "FL": [0.020, -0.040, 0.060],
    "FR": [-0.020, -0.050, 0.050],
    "BL": [0.015, -0.030, -0.040],
    "BR": [-0.015, -0.060, -0.050],
}

errors = [test_case(robot, leg, cases[leg]) for leg in LEGS]
print("\nMaximum reconstruction error: %.9f mm" % (max(errors) * 1000.0))
if max(errors) >= 1e-6:
    raise SystemExit("FK/IK test failed")
print("ALL TESTS PASSED")
