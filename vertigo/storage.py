"""Save and reload complete trajectories without requiring robot hardware."""
import csv
from datetime import datetime
import json
from pathlib import Path
import numpy as np
from .analysis import summarize
from .config import Config
from .simulator import Trajectory, SAMPLE_FIELDS, CONTROL_FIELDS


def _write_csv(path, columns):
    with path.open("w", newline="") as file:
        writer = csv.writer(file)
        names = list(columns)
        writer.writerow(names)
        writer.writerows(zip(*(columns[name] for name in names)))


def _read_csv(path):
    with path.open(newline="") as file:
        rows = list(csv.DictReader(file))
    if not rows:
        raise ValueError(f"No trajectory rows in {path}")
    return {name: np.array([float(row[name]) for row in rows]) for name in rows[0]}


def save_trajectory(traj, root="experiments"):
    root = Path(root)
    root.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().strftime("experiment_%Y_%m_%d_%H_%M_%S")
    folder = root / stamp
    suffix = 1
    while folder.exists():
        folder = root / f"{stamp}_{suffix}"
        suffix += 1
    folder.mkdir()
    (folder / "plots").mkdir()
    (folder / "config.json").write_text(json.dumps(traj.config.to_dict(), indent=2) + "\n")
    _write_csv(folder / "simulation.csv", traj.samples)
    _write_csv(folder / "control_commands.csv", traj.controls)
    (folder / "summary.json").write_text(json.dumps(summarize(traj), indent=2) + "\n")
    (folder / "warnings.json").write_text(json.dumps(traj.warnings, indent=2) + "\n")
    return folder


def load_trajectory(folder):
    folder = Path(folder)
    c = Config.from_dict(json.loads((folder / "config.json").read_text()))
    samples = _read_csv(folder / "simulation.csv")
    controls = _read_csv(folder / "control_commands.csv")
    missing = set(SAMPLE_FIELDS) - set(samples) | set(CONTROL_FIELDS) - set(controls)
    if missing:
        raise ValueError(f"Missing trajectory fields: {sorted(missing)}")
    summary = json.loads((folder / "summary.json").read_text())
    warnings_path = folder / "warnings.json"
    warnings = json.loads(warnings_path.read_text()) if warnings_path.exists() else []
    return Trajectory(c, samples, controls, summary["status"], warnings)


def save_playback_log(folder, rows):
    folder = Path(folder)
    names = ("scheduled_s", "transmitted_s", "error_s", "scheduled_monotonic_ns",
             "transmitted_monotonic_ns", "rear_servo_deg", "front_servo_deg",
             "rear_firmware_deg", "front_firmware_deg", "rear_esc_pulse_us",
             "front_esc_pulse_us", "status")
    with (folder / "hardware_playback.csv").open("w", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=names)
        writer.writeheader()
        writer.writerows(rows)


def save_imu_log(folder, rows):
    """Write every received 20 Hz IMU sample with raw and software-referenced values."""
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    names = ("received_monotonic_ns", "teensy_time_ms", "raw_pitch_deg",
             "raw_roll_deg", "raw_yaw_deg", "accel_x_g", "accel_y_g", "accel_z_g",
             "chassis_angle_deg", "estimated_pitch_rate_deg_s", "raw_pitch_rate_dps", "rate_source", "simulation_time_s",
             "simulated_angle_deg", "angle_error_deg", "rear_esc_pct", "front_esc_pct",
             "rear_thrust_est_N", "front_thrust_est_N")
    with (folder / "imu_telemetry.csv").open("w", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=names)
        writer.writeheader()
        writer.writerows(rows)
