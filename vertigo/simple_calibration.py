"""Two-point physical servo calibration from visually observed pulse positions."""
from dataclasses import asdict, dataclass, field
import json
import math
from pathlib import Path
import numpy as np

from .hardware import HardwareCalibration, HardwareError, ServoCalibration, measured_slope_from_down_pose


@dataclass
class PulseServo:
    zero_us: float | None = None
    down_us: float | None = None
    lower_us: float = 500.0
    upper_us: float = 2500.0
    lower_saved: bool = False
    upper_saved: bool = False
    firmware_zero_deg: float | None = None

    def bounds(self):
        if not (500 <= self.lower_us <= self.upper_us <= 2500):
            raise HardwareError("Safe pulse endpoints must fit within 500–2500 µs")
        if self.zero_us is not None and not self.lower_us <= self.zero_us <= self.upper_us:
            raise HardwareError("Saved up-facing zero must lie inside the safe pulse range")


@dataclass
class PulseCalibration:
    rear: PulseServo = field(default_factory=PulseServo)
    front: PulseServo = field(default_factory=PulseServo)

    @classmethod
    def load(cls, path):
        data = json.loads(Path(path).read_text())
        return cls(PulseServo(**data["rear"]), PulseServo(**data["front"]))

    def save(self, path):
        path = Path(path)
        temporary = path.with_suffix(path.suffix + ".tmp")
        temporary.write_text(json.dumps(asdict(self), indent=2) + "\n")
        temporary.replace(path)

    def required_pulses(self, trajectory, firmware_zeros):
        """Pulse envelope of stored servo commands, before any hardware motion."""
        mapping = self.hardware_mapping(firmware_zeros)
        needed = {}
        for side, field, initial_field in (("rear", "al", "actual_al"),
                                           ("front", "ar", "actual_ar")):
            servo = getattr(mapping, side)
            angles = np.degrees(np.r_[trajectory.controls[field], trajectory.controls[initial_field][0]])
            if not np.all(np.isfinite(angles)):
                raise HardwareError("Trajectory contains invalid servo angles")
            pulses = servo.reference_pulse_us + servo.direction * np.array(
                [servo.relative_from_model(float(angle)) for angle in angles]) / servo.measured_deg_per_us
            low, high = float(np.min(pulses)), float(np.max(pulses))
            if low < 500 - 1e-6 or high > 2500 + 1e-6:
                raise HardwareError(f"{side}: simulation requires {low:.0f}–{high:.0f} µs, "
                                    "outside the Teensy's 500–2500 µs pulse range")
            needed[side] = (low, high)
        return needed

    def hardware_mapping(self, firmware_zeros):
        result = []
        for side, reported in zip(("rear", "front"), firmware_zeros):
            p = getattr(self, side)
            p.bounds()
            if p.zero_us is None or p.down_us is None or p.firmware_zero_deg is None:
                raise HardwareError(f"{side}: save up-facing zero and mark face-down pose")
            if abs(p.firmware_zero_deg - reported) > .11:
                raise HardwareError(f"{side}: Teensy zero changed; save the up-facing zero again")
            delta = p.down_us - p.zero_us
            if not math.isfinite(delta) or abs(delta) < 50:
                raise HardwareError(f"{side}: face-down mark is too close to zero")
            # Verified jog directions on this build: increasing pulse is CCW
            # on rear; decreasing pulse is CCW on mirrored front.
            direction = 1 if side == "rear" else -1
            signed_down = 180 if delta * direction > 0 else -180
            slope = measured_slope_from_down_pose(p.zero_us, p.down_us, direction, signed_down)
            # The visually checked up-to-down movement is the initial safe span.
            # Optional low/high marks may extend it, but never need to be set
            # merely to replay a trajectory inside the two observed poses.
            lower_us = p.lower_us if p.lower_saved else min(p.zero_us, p.down_us)
            upper_us = p.upper_us if p.upper_saved else max(p.zero_us, p.down_us)
            if not (lower_us <= min(p.zero_us, p.down_us)
                    and upper_us >= max(p.zero_us, p.down_us)):
                raise HardwareError(f"{side}: saved pulse bound excludes the up/down calibration path")
            endpoints = [(pulse - p.zero_us) * direction * slope for pulse in (lower_us, upper_us)]
            clockwise = signed_down < 0
            low = max(min(endpoints), -270 if clockwise else 0)
            high = min(max(endpoints), 0 if clockwise else 270)
            if not low - 1e-6 <= signed_down <= high + 1e-6:
                raise HardwareError(f"{side}: saved safe pulse bounds do not include its face-down 180° pose")
            result.append(ServoCalibration(
                reference_pulse_us=p.zero_us, reference_model_deg=90, direction=direction,
                measured_deg_per_us=slope, minimum_deg=low, maximum_deg=high,
                safe_deg=0, clockwise_branch=clockwise,
                firmware_zero_deg=p.firmware_zero_deg, calibrated=True))
        return HardwareCalibration(*result)
