"""Pure trot phase generation; no ROS or Isaac Sim dependency."""

from dataclasses import dataclass


LEGS = ("FL", "FR", "BL", "BR")


@dataclass(frozen=True)
class LegPhase:
    phase: float
    in_stance: bool


class TrotPhaseGenerator:
    """Generate diagonal-pair phases in [0, 1)."""

    OFFSETS = {"FL": 0.0, "BR": 0.0, "FR": 0.5, "BL": 0.5}

    def __init__(self, period=1.0, duty_factor=0.65):
        if period <= 0.0:
            raise ValueError("period must be positive")
        if not 0.5 < duty_factor < 1.0:
            raise ValueError("duty_factor must be between 0.5 and 1.0")
        self.period = float(period)
        self.duty_factor = float(duty_factor)
        self.phase = 0.0

    def reset(self, phase=0.0):
        self.phase = float(phase) % 1.0

    def update(self, dt):
        """Advance time and return one LegPhase per leg."""
        if dt < 0.0:
            raise ValueError("dt must be non-negative")
        self.phase = (self.phase + float(dt) / self.period) % 1.0
        return {
            leg: LegPhase(
                phase=(self.phase + self.OFFSETS[leg]) % 1.0,
                in_stance=((self.phase + self.OFFSETS[leg]) % 1.0) < self.duty_factor,
            )
            for leg in LEGS
        }
