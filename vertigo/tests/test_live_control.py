import time

import numpy as np
import pytest

from vertigo.hardware import HardwareError
from vertigo.imu import ImuReference
from vertigo.live_control import LiveController, ManualThrust, imu_state
from vertigo.thrust import MotorCurves
from vertigo.config import Config
from vertigo.simulator import simulate


def test_imu_state_uses_fresh_pitch_samples_and_reference_sign():
    ref = ImuReference(20, 40, -1)
    first = {"pitch_deg": 20, "received_monotonic_ns": 1_000_000_000}
    second = {"pitch_deg": 19.5, "received_monotonic_ns": 1_050_000_000}
    state, rate = imu_state(second, first, ref)
    assert np.allclose(np.degrees(state), [40.5, 10])
    assert rate == pytest.approx(10)
    with pytest.raises(HardwareError):
        imu_state(second, second, ref)
    gyro_sample = {**second, "pitch_rate_dps": -6.0}
    gyro_state, gyro_rate = imu_state(gyro_sample, None, ref)
    assert gyro_rate == pytest.approx(6.0)
    assert np.degrees(gyro_state[1]) == pytest.approx(6.0)


class FakePoweredLink:
    def __init__(self):
        self.latest = {"armed": False, "gimbal_deg": (0, 0)}
        self.commands = []
        self.armed_count = 0
        self.stop_count = 0

    def assert_telemetry(self):
        pass

    def arm_escs(self):
        self.armed_count += 1
        self.latest["armed"] = True

    def send_actuators(self, *values):
        self.commands.append(values)

    def send_stop(self):
        self.stop_count += 1
        self.latest["armed"] = False


def test_manual_thrust_requires_authorization_and_separate_bench_curve(monkeypatch):
    monkeypatch.setattr("vertigo.live_control.ESC_ARM_HOLD_S", .05)
    link = FakePoweredLink()
    curves = MotorCurves.shared("vertigo/esc_bench_shared.csv")
    bench = ManualThrust(link, curves)
    with pytest.raises(HardwareError):
        bench.start()
    assert link.armed_count == 0 and not link.commands
    with pytest.raises(HardwareError):
        bench.set_targets(14.716, 0)
    bench.set_targets(2, 0)
    with pytest.raises(HardwareError):
        bench.start(authorized=True)
    assert link.armed_count == 0
    bench.set_targets(0, 0)
    bench.start(authorized=True)
    bench.set_targets(2, 3)
    time.sleep(.18)
    bench.stop()
    assert link.armed_count == 1 and link.stop_count >= 1
    assert any(command[2] > 1000 and command[3] > 1000 for command in link.commands)
    assert link.commands[0][2:] == (1000, 1000)


def test_live_controller_cannot_arm_before_initialization_or_authorization():
    link = FakePoweredLink()
    link.zeros = (0, 0)
    link.servo_only = False

    class Calibration:
        def validate(self, config, zeros):
            assert zeros == (0, 0)

    curves = MotorCurves.shared("vertigo/esc_bench_shared.csv")
    runner = LiveController(link, Calibration(), Config(), curves, ImuReference(0, 40))
    with pytest.raises(HardwareError):
        runner.start(authorized=True)
    runner.state = "READY"
    with pytest.raises(HardwareError):
        runner.start(authorized=False)
    assert link.armed_count == 0 and not link.commands


def test_ten_hz_controller_keeps_independent_physics_frequency():
    trajectory = simulate(Config(start_angle_deg=58, end_angle_deg=63,
                                 control_freq=10, physics_freq=1000, duration=.2))
    assert trajectory.status == "Completed"
    assert np.allclose(trajectory.controls["time"], [0, .1, .2])
    assert len(trajectory.samples["time"]) == 201
