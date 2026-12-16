"""Measured, motor-specific ESC pulse ↔ static thrust interpolation."""
from dataclasses import dataclass
import csv
import math
from pathlib import Path
from collections import defaultdict
import numpy as np


HARD_MAX_THRUST_N = 1.5 * 9.81
KGF_TO_N = 9.81


@dataclass(frozen=True)
class ThrustCurve:
    motor: str
    pulse_us: tuple[float, ...]
    thrust_N: tuple[float, ...]
    current_A: tuple[float, ...]

    @classmethod
    def from_static_curve_csv(cls, path, motor):
        """Load the settled PWM-to-thrust fit made from the new bench recording."""
        with Path(path).open(newline="") as file:
            reader = csv.DictReader(line for line in file if not line.startswith("#"))
            if not {"pwm_us", "thrust_n"}.issubset(reader.fieldnames or ()):
                raise ValueError("Static thrust curve needs pwm_us and thrust_n columns")
            rows = [(float(row["pwm_us"]), float(row["thrust_n"])) for row in reader]
        if (len(rows) < 2 or rows[0] != (1000.0, 0.0)
                or any(not all(math.isfinite(v) for v in row) for row in rows)
                or any(not 1000 <= pulse <= 2000 or thrust < 0 for pulse, thrust in rows)
                or any(b[0] <= a[0] or b[1] <= a[1] for a, b in zip(rows, rows[1:]))):
            raise ValueError("Static thrust curve must rise from 1000 us and 0 N")
        return cls(motor, tuple(p for p, _ in rows), tuple(n for _, n in rows),
                   tuple(float("nan") for _ in rows))

    @classmethod
    def from_ramp_csv(cls, path, motor):
        """Build a monotone manual lookup from repeated PWM/force ramp samples."""
        by_pulse = defaultdict(list)
        with Path(path).open(newline="") as file:
            reader = csv.DictReader(file)
            if not {"PWM (us)", "Thrust (kgf)"}.issubset(reader.fieldnames or ()):
                raise ValueError("Ramp curve needs PWM (us) and Thrust (kgf) columns")
            for row in reader:
                pulse, kgf = float(row["PWM (us)"]), float(row["Thrust (kgf)"])
                if not math.isfinite(pulse) or not math.isfinite(kgf) or not 1000 <= pulse <= 2000 or kgf < 0:
                    raise ValueError("Ramp curve contains invalid PWM or thrust")
                by_pulse[pulse].append(kgf * KGF_TO_N)
        if len(by_pulse) < 2:
            raise ValueError("Need at least two measured PWM levels")
        by_pulse[1000.0].append(0.0)
        pulses = sorted(by_pulse)
        medians = [0.0 if pulse == 1000 else float(np.median(by_pulse[pulse])) for pulse in pulses]
        # Weighted pool-adjacent-violators fit removes small measurement dips
        # without inventing a thrust extrapolation beyond the last bench PWM.
        blocks = []
        for index, (value, pulse) in enumerate(zip(medians, pulses)):
            blocks.append([index, index, len(by_pulse[pulse]), value])
            while len(blocks) > 1 and blocks[-2][3] > blocks[-1][3]:
                right = blocks.pop()
                left = blocks.pop()
                weight = left[2] + right[2]
                blocks.append([left[0], right[1], weight,
                               (left[2]*left[3] + right[2]*right[3]) / weight])
        fitted = [0.0] * len(pulses)
        for start, end, _, value in blocks:
            fitted[start:end+1] = [value] * (end-start+1)
        keep = [0]
        for index in range(1, len(pulses)):
            if fitted[index] > fitted[keep[-1]] + 1e-9:
                keep.append(index)
        return cls(motor, tuple(pulses[i] for i in keep),
                   tuple(fitted[i] for i in keep), tuple(float("nan") for _ in keep))

    @classmethod
    def from_bench_csv(cls, path, motor, require_motor_label=True):
        """CSV columns: motor,esc,thr,I; esc in µs, thr in kgf, I in A."""
        if motor not in ("rear", "front", "unlabeled"):
            raise ValueError("Motor must be rear, front or unlabeled preview")
        with Path(path).open(newline="") as file:
            reader = csv.DictReader(file)
            if not {"esc", "thr", "I"}.issubset(reader.fieldnames or ()):
                raise ValueError("ESC curve needs esc,thr,I columns (pulse µs, kgf, amps)")
            if require_motor_label and "motor" not in reader.fieldnames:
                raise ValueError("Powered curve needs a motor column naming rear or front")
            rows = []
            for row in reader:
                if require_motor_label and row["motor"].strip().lower() != motor:
                    raise ValueError(f"Curve for {motor} contains another motor label")
                rows.append((float(row["esc"]), float(row["thr"]) * KGF_TO_N, float(row["I"])))
        rows.sort()
        if len(rows) < 2 or any(not all(math.isfinite(x) for x in row) for row in rows):
            raise ValueError("Need at least two finite measured ESC points")
        if rows[0][0] <= 1000 or rows[-1][0] > 2000:
            raise ValueError("Measured ESC pulse widths must be inside (1000,2000] µs")
        if any(a[0] >= b[0] or a[1] >= b[1] for a, b in zip(rows, rows[1:])):
            raise ValueError("ESC pulse and thrust measurements must strictly increase")
        if any(p < 1000 or thrust < 0 or current < 0 for p, thrust, current in rows):
            raise ValueError("ESC curve contains negative thrust/current or an invalid pulse")
        rows.insert(0, (1000.0, 0.0, 0.0))
        return cls(motor, tuple(r[0] for r in rows), tuple(r[1] for r in rows),
                   tuple(r[2] for r in rows))

    def pulse_for_thrust(self, thrust_N):
        if not math.isfinite(thrust_N) or not 0 <= thrust_N <= HARD_MAX_THRUST_N + 1e-9:
            raise ValueError("Requested thrust exceeds the 14.715 N per-motor hard limit")
        return self.pulse_for_manual_bench_thrust(thrust_N)

    def pulse_for_manual_bench_thrust(self, thrust_N):
        """Manual bench request through measured points; never extrapolate past them."""
        if not math.isfinite(thrust_N) or thrust_N < 0:
            raise ValueError("Manual thrust request must be finite and nonnegative")
        if thrust_N > self.thrust_N[-1]:
            raise ValueError(f"{self.motor} ESC curve only covers {self.thrust_N[-1]:.2f} N")
        return float(np.interp(thrust_N, self.thrust_N, self.pulse_us))

    def expected_current_A(self, thrust_N):
        pulse = self.pulse_for_thrust(thrust_N)
        return float(np.interp(pulse, self.pulse_us, self.current_A))

    def estimated_thrust_for_pulse(self, pulse_us):
        """Static bench estimate, not a thrust sensor reading."""
        if not math.isfinite(pulse_us) or not 1000 <= pulse_us <= 2000:
            raise ValueError("ESC pulse must be within 1000–2000 µs")
        return float(np.interp(pulse_us, self.pulse_us, self.thrust_N))


@dataclass(frozen=True)
class MotorCurves:
    rear: ThrustCurve
    front: ThrustCurve

    @classmethod
    def load(cls, rear_path, front_path):
        rear_path, front_path = Path(rear_path), Path(front_path)
        if rear_path.resolve() == front_path.resolve():
            raise ValueError("Rear and front motors need separate labeled ESC measurements")
        return cls(ThrustCurve.from_bench_csv(rear_path, "rear"),
                   ThrustCurve.from_bench_csv(front_path, "front"))

    @classmethod
    def shared(cls, path):
        """Use one unlabeled bench curve for both motors only by operator choice."""
        return cls(ThrustCurve.from_bench_csv(path, "rear", require_motor_label=False),
                   ThrustCurve.from_bench_csv(path, "front", require_motor_label=False))

    @classmethod
    def shared_ramp(cls, path):
        """Use one unlabeled measured ramp for both manual sliders by operator choice."""
        return cls(ThrustCurve.from_ramp_csv(path, "rear"),
                   ThrustCurve.from_ramp_csv(path, "front"))

    @classmethod
    def shared_static(cls, path):
        """Use the one-motor settled fit for both wall-dashboard thrust estimates."""
        return cls(ThrustCurve.from_static_curve_csv(path, "rear"),
                   ThrustCurve.from_static_curve_csv(path, "front"))

    def commands_for_trajectory(self, trajectory):
        c = trajectory.config
        if c.F_max > HARD_MAX_THRUST_N + 1e-9:
            raise ValueError("Simulation thrust exceeds 14.715 N per motor")
        result = []
        for fl, fr in zip(trajectory.controls["fl"], trajectory.controls["fr"]):
            rear_N, front_N = float(fl * c.F_max), float(fr * c.F_max)
            result.append((self.rear.pulse_for_thrust(rear_N),
                           self.front.pulse_for_thrust(front_N)))
        return result


def preview_shared_bench_curve(trajectory, path):
    """Estimate pulse range from unlabeled bench data; never authorizes power."""
    curve = ThrustCurve.from_bench_csv(path, "unlabeled", require_motor_label=False)
    pulses = []
    for fl, fr in zip(trajectory.controls["fl"], trajectory.controls["fr"]):
        pulses.append((curve.pulse_for_thrust(float(fl * trajectory.config.F_max)),
                       curve.pulse_for_thrust(float(fr * trajectory.config.F_max))))
    return np.asarray(pulses)
