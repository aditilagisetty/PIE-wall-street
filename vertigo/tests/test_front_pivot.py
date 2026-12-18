import time

import pytest

from vertigo.front_pivot import FrontPivotControl
from vertigo.hardware import HardwareCalibration, HardwareError, ServoCalibration
from vertigo.thrust import MotorCurves


class FakeLink:
    def __init__(self):
        self.zeros = (-105.0, 75.0)
        self.servo_only = False
        self.servo_only_confirmed = False
        self.latest = {"gimbal_deg": (0.0, 0.0), "armed": False}
        self.servo_commands = []
        self.actuator_commands = []
        self.arm_count = 0
        self.stop_count = 0

    def assert_telemetry(self):
        pass

    def send_servos(self, rear, front):
        self.servo_commands.append((rear, front))
        self.latest["gimbal_deg"] = (rear, front)

    def arm_escs(self):
        self.arm_count += 1
        self.latest["armed"] = True

    def send_actuators(self, rear, front, rear_us, front_us):
        self.actuator_commands.append((rear, front, rear_us, front_us))
        self.latest["gimbal_deg"] = (rear, front)

    def send_stop(self):
        self.stop_count += 1
        self.latest["armed"] = False


def calibration():
    return HardwareCalibration(
        ServoCalibration(reference_pulse_us=800, direction=1, measured_deg_per_us=.15,
                         minimum_deg=0, maximum_deg=180, firmware_zero_deg=-105, calibrated=True),
        ServoCalibration(reference_pulse_us=2000, direction=-1, measured_deg_per_us=.15,
                         minimum_deg=0, maximum_deg=180, firmware_zero_deg=75, calibrated=True),
    )


def make_control():
    link = FakeLink()
    curve = MotorCurves.shared("vertigo/esc_bench_shared.csv").front
    return link, FrontPivotControl(link, calibration(), curve)


def test_front_angle_uses_saved_mapping_without_thrust_offset():
    link, control = make_control()
    assert control.front_angle_deg == pytest.approx(90)
    control.set_front_angle(270)
    assert link.servo_commands[-1] == pytest.approx((0, 180))
    assert not link.actuator_commands and link.arm_count == 0
    with pytest.raises(HardwareError): control.set_front_angle(271)
    with pytest.raises(HardwareError): control.set_front_thrust(2)
    with pytest.raises(HardwareError): control.set_front_thrust(14.716)


def test_front_only_arm_hold_and_rear_output_zero(monkeypatch):
    monkeypatch.setattr(FrontPivotControl, "ARM_HOLD_S", .05)
    link, control = make_control()
    control.set_front_angle(270)
    with pytest.raises(HardwareError): control.arm()
    assert link.arm_count == 0
    control.arm(authorized=True)
    deadline = time.monotonic() + .5
    while control.state == "ARMING" and time.monotonic() < deadline:
        time.sleep(.01)
    assert control.state == "ACTIVE", control.error
    control.set_front_thrust(2)
    time.sleep(.14)
    control.stop()
    assert link.arm_count == 1 and link.stop_count >= 1
    assert link.actuator_commands[0][2:] == (1000, 1000)
    assert all(row[2] == 1000 for row in link.actuator_commands)
    assert any(row[3] > 1000 for row in link.actuator_commands)
