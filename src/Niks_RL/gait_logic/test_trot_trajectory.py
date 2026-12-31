"""Test phase -> foot trajectory -> IK -> FK for one trot cycle."""

import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "kinematics"))

from kinematics import LEGS, URDFKinematics  # noqa: E402
from foot_trajectory import cycloid_offset_with_duty  # noqa: E402
from phase_generator import TrotPhaseGenerator  # noqa: E402


URDF = os.path.join(ROOT, "urdf", "Quad_with_payload_original_meshes.urdf")

robot = URDFKinematics(URDF)
phase_generator = TrotPhaseGenerator(period=1.0, duty_factor=0.65)
nominal = {leg: robot.foot_fk(leg, np.zeros(3)) for leg in LEGS}
step_vector = np.array([0.0, 0.04])  # 40 mm forward step
step_height = 0.02                 # 20 mm swing clearance

max_error = 0.0
sample_count = 0
print("Testing one 1.0 s trot cycle")
print("step vector:", step_vector, "m; step height:", step_height, "m")

for _ in range(100):
    leg_phases = phase_generator.update(0.01)
    for leg in LEGS:
        state = leg_phases[leg]
        offset = cycloid_offset_with_duty(
            state.phase,
            state.in_stance,
            step_vector,
            step_height,
            phase_generator.duty_factor,
        )
        target = nominal[leg] + offset
        angles, residual = robot.foot_ik(leg, target)
        reconstructed = robot.foot_fk(leg, angles)
        error = float(np.linalg.norm(reconstructed - target))
        max_error = max(max_error, error)
        sample_count += 1

        if sample_count <= 8:
            print(
                "%s phase=%.3f %s target=(%+.3f,%+.3f,%+.3f) m IK/FK error=%.6f mm"
                % (
                    leg,
                    state.phase,
                    "STANCE" if state.in_stance else "SWING",
                    *target,
                    error * 1000.0,
                )
            )

        if np.linalg.norm(residual) > 1e-6 or error > 1e-6:
            raise SystemExit("trajectory IK/FK test failed for " + leg)

print("samples:", sample_count)
print("maximum IK/FK error: %.9f mm" % (max_error * 1000.0))
print("ALL TROT TRAJECTORY TESTS PASSED")
