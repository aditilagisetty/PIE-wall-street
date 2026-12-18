"""Software mapping of streamed IMU pitch to a known chassis inclination."""
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path
import numpy as np


@dataclass
class ImuReference:
    raw_pitch_at_reference_deg: float
    chassis_at_reference_deg: float
    sign: int = 1

    def chassis_angle(self, raw_pitch_deg):
        if not math.isfinite(raw_pitch_deg):
            return float("nan")
        if self.sign not in (-1, 1):
            raise ValueError("IMU pitch sign must be +1 or -1")
        return self.chassis_at_reference_deg + self.sign * (
            raw_pitch_deg - self.raw_pitch_at_reference_deg)

    def save(self, path):
        Path(path).write_text(json.dumps(asdict(self), indent=2) + "\n")

    @classmethod
    def load(cls, path):
        data = json.loads(Path(path).read_text())
        result = cls(**data)
        if (not math.isfinite(result.raw_pitch_at_reference_deg)
                or not math.isfinite(result.chassis_at_reference_deg)
                or result.sign not in (-1, 1)):
            raise ValueError("Invalid saved IMU reference")
        return result


def compare_to_simulation(trajectory, reference, raw_pitch_deg, received_monotonic_ns,
                          playback_epoch_s):
    """Align one real IMU sample with the independent stored simulation clock."""
    t = received_monotonic_ns * 1e-9 - playback_epoch_s
    if t < 0 or t > trajectory.duration:
        return None
    actual = reference.chassis_angle(raw_pitch_deg)
    if not math.isfinite(actual):
        return None
    j = trajectory.sample_index(t)
    simulated = float(np.degrees(trajectory.samples["theta"][j]))
    return {"simulation_time_s": t, "simulated_angle_deg": simulated,
            "measured_chassis_angle_deg": actual, "angle_error_deg": actual - simulated}
