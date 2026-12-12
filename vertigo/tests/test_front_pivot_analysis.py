import numpy as np
import pytest

from vertigo.config import Config
from vertigo.front_pivot_analysis import analyze, local_angular_acceleration, save_plots
from vertigo.thrust import MotorCurves


def test_gyro_local_fit_irregular_samples():
    t = np.arange(0, 1, .05) + np.sin(np.arange(20)) * .002
    rate = 4 + 30 * t
    alpha = local_angular_acceleration(t, rate)
    assert np.allclose(alpha[3:-3], np.deg2rad(30), atol=1e-8)


def test_front_torque_and_static_thrust_estimate(tmp_path):
    curve = MotorCurves.shared("vertigo/esc_bench_shared.csv").front
    samples = [dict(monotonic_ns=int(i * 50_000_000), imu_pitch_deg=0,
                    imu_pitch_rate_deg_s=i * .5, front_motor_facing_command_deg=270,
                    front_esc_reported_pct=20, armed=True) for i in range(20)]
    data = analyze(samples, curve)
    c = Config()
    assert data["thrust_N"][10] == pytest.approx(curve.estimated_thrust_for_pulse(1200))
    assert data["motor_torque_Nm"][10] == pytest.approx((c.L / 2 + c.d) * data["thrust_N"][10])
    assert data["net_torque_Nm"][10] == pytest.approx(data["motor_torque_Nm"][10] - c.m*c.g*c.L/2)
    assert data["alpha_rad_s2"][10] == pytest.approx(np.deg2rad(10))
    path = save_plots(samples, curve, tmp_path / "test.png")
    assert path.stat().st_size > 1000
