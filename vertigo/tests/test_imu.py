import csv
import math

import pytest
import numpy as np
from matplotlib.figure import Figure

from vertigo.hardware import parse_telemetry_line
from vertigo.imu import ImuReference
from vertigo.storage import save_imu_log
from vertigo.config import Config
from vertigo.analytical_model import geometry
from vertigo.visualization import draw_imu_chassis_overlay


def test_real_teensy_telemetry_fields_and_software_reference(tmp_path):
    raw = "T,29831,-150.0,-154.1,0.0,0.0,0,0.0,0.0,0.0,54.3,178.2,0.5,0.808,0.018,-0.582"
    sample = parse_telemetry_line(raw, received_monotonic_ns=123)
    assert sample["time_ms"] == 29831
    assert sample["pitch_deg"] == 54.3
    assert sample["roll_deg"] == 178.2
    assert sample["accel_g"] == (.808, .018, -.582)
    assert math.isnan(sample["pitch_rate_dps"])
    newer = parse_telemetry_line(raw + ",-2.125", received_monotonic_ns=124)
    assert newer["pitch_rate_dps"] == pytest.approx(-2.125)
    assert sample["received_monotonic_ns"] == 123
    ref = ImuReference(raw_pitch_at_reference_deg=54.3, chassis_at_reference_deg=40, sign=1)
    assert ref.chassis_angle(54.3) == 40
    assert ref.chassis_angle(59.3) == pytest.approx(45)
    path = tmp_path / "imu_reference.json"
    ref.save(path)
    assert ImuReference.load(path) == ref
    assert ImuReference(54.3, 40, -1).chassis_angle(59.3) == pytest.approx(35)
    assert math.isnan(ref.chassis_angle(float("nan")))
    with pytest.raises(ValueError): parse_telemetry_line("T,1,2")


def test_imu_csv_keeps_raw_and_referenced_values(tmp_path):
    save_imu_log(tmp_path, [{
        "received_monotonic_ns": 123, "teensy_time_ms": 100,
        "raw_pitch_deg": 54.3, "raw_roll_deg": 2, "raw_yaw_deg": 1,
        "accel_x_g": 0.1, "accel_y_g": 0.2, "accel_z_g": 0.9,
        "chassis_angle_deg": 40, "estimated_pitch_rate_deg_s": 0,
    }])
    with (tmp_path / "imu_telemetry.csv").open() as f:
        row = next(csv.DictReader(f))
    assert float(row["raw_pitch_deg"]) == 54.3
    assert float(row["chassis_angle_deg"]) == 40
    assert row["received_monotonic_ns"] == "123"


def test_live_imu_overlay_uses_shared_contact_geometry():
    c = Config()
    ax = Figure().subplots()
    assert draw_imu_chassis_overlay(ax, c, 40)
    rear, front, *_ = geometry(np.radians(40), c)
    assert np.allclose(ax.lines[0].get_xdata(), [rear[0], front[0]])
    assert np.allclose(ax.lines[0].get_ydata(), [rear[1], front[1]])
    assert not draw_imu_chassis_overlay(ax, c, float("nan"))
