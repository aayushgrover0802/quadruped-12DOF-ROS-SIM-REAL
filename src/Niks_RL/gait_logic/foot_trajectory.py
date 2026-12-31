"""Foot trajectory functions; no ROS or Isaac Sim dependency.

Coordinate convention is the robot's base_link frame:
  +X right, +Y forward, +Z up.

The functions return an offset to add to a nominal standing foot position.
"""

import math

import numpy as np


def cycloid_offset(leg_phase, in_stance, step_vector, step_height):
    """Return (dx, dy, dz) for one foot.

    `step_vector` is the total forward travel of the foot through one step,
    expressed in base_link X/Y. At the beginning of stance the foot is at
    +step_vector/2, moves backward to -step_vector/2, then swings forward.
    """
    step_vector = np.asarray(step_vector, dtype=float)
    if step_vector.shape != (2,):
        raise ValueError("step_vector must contain [x, y]")
    if step_height < 0.0:
        raise ValueError("step_height must be non-negative")

    return cycloid_offset_with_duty(
        leg_phase, in_stance, step_vector, step_height, duty_factor=0.65
    )


def cycloid_offset_with_duty(leg_phase, in_stance, step_vector, step_height, duty_factor):
    """Return a smooth stance/swing foot offset for any duty factor."""
    step_vector = np.asarray(step_vector, dtype=float)
    s = float(leg_phase)
    beta = float(duty_factor)
    if not 0.5 < beta < 1.0:
        raise ValueError("duty_factor must be between 0.5 and 1.0")

    if in_stance:
        stance_s = s / beta
        xy = step_vector * (0.5 - stance_s)
        z = 0.0
    else:
        swing_s = (s - beta) / (1.0 - beta)
        progress = swing_s - math.sin(2.0 * math.pi * swing_s) / (2.0 * math.pi)
        xy = step_vector * (-0.5 + progress)
        z = step_height * 0.5 * (1.0 - math.cos(2.0 * math.pi * swing_s))

    return np.array([xy[0], xy[1], z])
