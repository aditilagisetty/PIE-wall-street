"""Small IMU-to-servo mapping using operator-marked up and wall poses."""
from dataclasses import dataclass
import json
import math
from pathlib import Path
from pi_bridge.wall_tracker import (ANGLE_MAX_DEG, ANGLE_MIN_DEG,
                                    front_pulse_from_up_down, pulse_from_marks,
                                    rear_pulse_for_mode)


@dataclass
class ImuZero:
    raw_pitch_zero_deg: float = 0.0

    @classmethod
    def load(cls, path):
        path = Path(path)
        result = cls(**json.loads(path.read_text())) if path.exists() else cls()
        if not math.isfinite(result.raw_pitch_zero_deg):
            raise ValueError("Invalid saved IMU zero")
        return result

    def angle(self, raw_pitch_deg):
        if not math.isfinite(raw_pitch_deg):
            raise ValueError("Invalid raw IMU pitch")
        return self.raw_pitch_zero_deg - raw_pitch_deg

    def save(self, path):
        if not math.isfinite(self.raw_pitch_zero_deg):
            raise ValueError("Invalid IMU zero")
        path = Path(path)
        temp = path.with_suffix(path.suffix + ".tmp")
        temp.write_text(json.dumps(self.__dict__, indent=2) + "\n")
        temp.replace(path)


@dataclass
class WallZeros:
    rear_zero_us: float | None = None
    front_zero_us: float | None = None
    rear_wall_us: float | None = None
    front_wall_us: float | None = None
    front_down_us: float | None = None
    front_wall_estimated: bool = False

    @classmethod
    def load(cls, path, legacy=None):
        path = Path(path)
        if path.exists():
            data = json.loads(path.read_text())
            if "rear_wall_us" in data:
                return cls(*(data.get(key) for key in
                             ("rear_zero_us", "front_zero_us", "rear_wall_us", "front_wall_us",
                              "front_down_us")), bool(data.get("front_wall_estimated", False)))
        return cls()

    def save(self, path):
        path = Path(path)
        temp = path.with_suffix(path.suffix + ".tmp")
        temp.write_text(json.dumps(self.__dict__, indent=2) + "\n")
        temp.replace(path)

    def track_pulses(self, theta_deg, front_mode="staged", climb_deg=0.0):
        if not math.isfinite(theta_deg) or not ANGLE_MIN_DEG <= theta_deg <= ANGLE_MAX_DEG:
            raise ValueError("Chassis angle must be between -10° and 100° for wall tracking")
        if any(v is None for v in (self.rear_zero_us, self.front_zero_us, self.rear_wall_us)):
            raise ValueError("Save rear up/wall and front up poses first")
        if self.front_down_us is None or not 500 <= self.front_down_us <= 2500:
            raise ValueError("Save the front down-facing pose before tracking")
        control_theta = min(90.0, max(0.0, theta_deg))
        pulse_from_marks(self.rear_zero_us, self.rear_wall_us, 90)
        rear_us = rear_pulse_for_mode(self.rear_zero_us, self.rear_wall_us,
                                     control_theta, front_mode, climb_deg)
        front_us = front_pulse_from_up_down(self.front_zero_us, self.front_down_us,
                                            control_theta, front_mode, climb_deg)
        if not 500 <= front_us <= 2500:
            raise ValueError("Front servo target exceeds 500–2500 µs")
        return rear_us, front_us


def firmware_command_for_pulse(pulse_us, firmware_zero_deg, direction, deg_per_us=.150):
    if not math.isfinite(pulse_us) or not 500 <= pulse_us <= 2500:
        raise ValueError("Servo pulse outside 500–2500 µs")
    return ((pulse_us - 1500) * deg_per_us - firmware_zero_deg) / direction
