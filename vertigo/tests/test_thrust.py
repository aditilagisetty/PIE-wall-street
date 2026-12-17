import time
from pathlib import Path

import numpy as np
import pytest

from vertigo.config import Config
from vertigo.analysis import summarize_angle_comparison
from vertigo.hardware import HardwareError, PoweredPiLink
from vertigo.imu import ImuReference, compare_to_simulation
from vertigo.playback import PoweredPlayback
from vertigo.simulator import simulate
from vertigo.thrust import HARD_MAX_THRUST_N, MotorCurves, ThrustCurve
from vertigo.tests.test_hardware import calibration
from vertigo.wall_panel import P_DEFAULT_BASE_N, P_DEFAULT_EXTRA_N, p_flip_pulses


BENCH = Path(__file__).parents[1] / "esc_bench_shared.csv"
RAMP = Path(__file__).parents[1] / "thrust_vs_pwm_dec01_ramp_up.csv"
SETTLED = Path(__file__).parents[2] / "pi_bridge" / "thrust_curve.csv"


def test_shared_bench_curve_inverts_thrust_to_esc_pulse_with_hard_cap():
    curves = MotorCurves.shared(BENCH)
    assert curves.rear.pulse_for_thrust(0) == 1000
    assert np.isclose(curves.front.pulse_for_thrust(.9981 * 9.81), 1322)
    assert curves.rear.pulse_for_thrust(HARD_MAX_THRUST_N) < 1435
    with pytest.raises(ValueError, match="14.715"):
        curves.front.pulse_for_thrust(15)
    assert curves.front.pulse_for_manual_bench_thrust(curves.front.thrust_N[-1]) == pytest.approx(1435)
    with pytest.raises(ValueError, match="only covers"):
        curves.front.pulse_for_manual_bench_thrust(curves.front.thrust_N[-1] + .01)
    traj = simulate(Config(duration=.2))
    commands = curves.commands_for_trajectory(traj)
    assert len(commands) == len(traj.controls["time"])
    assert all(1000 <= pulse <= 2000 for pair in commands for pulse in pair)


def test_new_ramp_curve_expands_manual_only_to_measured_range():
    curves = MotorCurves.shared_ramp(RAMP)
    curve = curves.front
    assert curve.pulse_us[0] == 1000
    assert curve.pulse_us[-1] <= 1603
    assert 24.9 < curve.thrust_N[-1] < 25.3
    assert np.all(np.diff(curve.thrust_N) > 0)
    assert curve.pulse_for_manual_bench_thrust(curve.thrust_N[-1]) <= 1603
    with pytest.raises(ValueError, match="only covers"):
        curve.pulse_for_manual_bench_thrust(curve.thrust_N[-1] + .1)
    with pytest.raises(ValueError, match="14.715"):
        curve.pulse_for_thrust(20)


def test_new_thrust_estimates_keep_known_p_flip_pwm_commands():
    previous = MotorCurves.shared_ramp(RAMP)
    updated = MotorCurves.shared_static(SETTLED)
    rear_us, front_us = p_flip_pulses(previous, P_DEFAULT_BASE_N, P_DEFAULT_EXTRA_N)
    assert P_DEFAULT_BASE_N + P_DEFAULT_EXTRA_N == 17
    assert rear_us == pytest.approx(previous.rear.pulse_for_manual_bench_thrust(5))
    assert front_us[0] == pytest.approx(previous.front.pulse_for_manual_bench_thrust(17))
    assert front_us[-1] == pytest.approx(previous.front.pulse_for_manual_bench_thrust(11))
    assert len(front_us) == 91
    assert all(front_us[i] >= front_us[i + 1] for i in range(90))
    assert updated.front.estimated_thrust_for_pulse(front_us[0]) == pytest.approx(18.14, abs=.05)
    assert updated.rear.estimated_thrust_for_pulse(rear_us) == pytest.approx(5.54, abs=.05)
    assert updated.front.pulse_for_manual_bench_thrust(17) < front_us[0]
    assert updated.front.thrust_N[-1] == pytest.approx(21.612)


def test_powered_transport_requires_arm_and_maps_pulse_to_percent():
    class FakeSocket:
        def __init__(self): self.messages = []
        def sendall(self, data): self.messages.append(data)
    link = PoweredPiLink()
    link.closed = False
    link.sock = FakeSocket()
    link.zeros = (0, 0)
    link.last_rx = time.monotonic()
    link.latest = {"armed": False}
    with pytest.raises(HardwareError, match="not armed"):
        link.send_actuators(0, 0, 1300, 1400)
    assert not link.sock.messages
    link.latest["armed"] = True
    link.send_actuators(0, 0, 1300, 1400)
    assert link.sock.messages == [b"s 0.0000 0.0000 30.0000 40.0000\n"]
    with pytest.raises(HardwareError): link.send_actuators(0, 0, 999, 1400)


def test_powered_playback_never_arms_before_explicit_start():
    class FakePoweredLink:
        def __init__(self):
            self.latest = {"gimbal_deg": (0.0, 0.0), "pitch_deg": 40.0, "armed": False}
            self.zeros = (120.0, -150.0)
            self.closed = False
            self.sent = []
        def assert_telemetry(self): pass
        def assert_safe(self): pass
        def send_stop(self): self.latest["armed"] = False; self.sent.append("x")
        def send_servos(self, rear, front):
            self.sent.append("servos")
            self.latest["gimbal_deg"] = (rear, front)
        def arm_escs(self): self.latest["armed"] = True; self.sent.append("a")
        def send_actuators(self, rear, front, rear_us, front_us):
            assert self.latest["armed"]
            self.sent.append((rear_us, front_us))
    link = FakePoweredLink()
    traj = simulate(Config(duration=.1, servo_speed_deg_s=120))
    playback = PoweredPlayback(link, calibration(), traj, MotorCurves.shared(BENCH),
                               ImuReference(40, 40))
    assert not link.sent
    playback.initialize()
    assert "a" not in link.sent
    playback.enable()
    with pytest.raises(HardwareError): playback.start(authorized=False)
    assert "a" not in link.sent
    playback.start(authorized=True)
    time.sleep(.15)
    assert "a" in link.sent
    assert not link.latest["armed"]  # disarmed after the stored run completes


def test_real_imu_sample_aligns_with_same_playback_clock():
    traj = simulate(Config(duration=.1))
    comparison = compare_to_simulation(traj, ImuReference(0, 40), 1.0,
                                       received_monotonic_ns=1_050_000_000,
                                       playback_epoch_s=1.0)
    assert comparison["simulation_time_s"] == pytest.approx(.05)
    assert comparison["measured_chassis_angle_deg"] == 41
    assert comparison["angle_error_deg"] == pytest.approx(
        41 - comparison["simulated_angle_deg"])
    summary = summarize_angle_comparison([
        {"angle_error_deg": float("nan")},
        {"angle_error_deg": comparison["angle_error_deg"],
         "chassis_angle_deg": 41, "simulated_angle_deg": comparison["simulated_angle_deg"]},
    ])
    assert summary["aligned_imu_samples"] == 1
