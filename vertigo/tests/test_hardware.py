import time
import numpy as np
import pytest
from vertigo.config import Config
from vertigo.hardware import (HardwareCalibration, HardwareError, PiLink, ServoCalibration,
                              physical_to_firmware, reachable_travel_deg,
                              measured_slope_from_down_pose,
                              reference_pulse_from_firmware_zero,
                              small_direction_test_to_firmware,
                              validate_trajectory)
from vertigo.playback import ServoPlayback
from vertigo.simulator import simulate


def calibration():
    # Illustrative test-only mapping. Actual hardware calibration must be measured.
    return HardwareCalibration(
        ServoCalibration(reference_pulse_us=2300, reference_model_deg=90, direction=1,
                         minimum_deg=-270, maximum_deg=0, safe_deg=0,
                         clockwise_branch=True, firmware_zero_deg=120, measured_deg_per_us=.15, calibrated=True),
        ServoCalibration(reference_pulse_us=500, reference_model_deg=90, direction=1,
                         minimum_deg=0, maximum_deg=270, safe_deg=0,
                         clockwise_branch=False, firmware_zero_deg=-150, measured_deg_per_us=.15, calibrated=True))


def test_mapping_has_no_second_thrust_reversal():
    c = Config()
    cal = calibration()
    assert np.isclose(physical_to_firmware(90, cal.rear, c, 1), 0)
    assert np.isclose(physical_to_firmware(90, cal.front, c, -1), 0)
    # Both end at model 270° / upward thrust, using opposite travel from clicked zero.
    assert np.isclose(physical_to_firmware(270, cal.rear, c, 1), -180)
    assert np.isclose(physical_to_firmware(270, cal.front, c, -1), -180)
    assert cal.rear.relative_from_model(270) == -180  # clockwise from up-facing zero
    assert cal.front.relative_from_model(270) == 180  # counterclockwise from up-facing zero
    assert np.isclose(physical_to_firmware(180, cal.rear, c, 1), -270)
    assert np.isclose(physical_to_firmware(180, cal.front, c, -1), -90)
    assert np.isclose(reference_pulse_from_firmware_zero(0, c.deg_per_us), 1500)
    assert np.isclose(small_direction_test_to_firmware(-5, 2300, 1, 120, .15, 1), -5)
    assert np.isclose(small_direction_test_to_firmware(5, 500, 1, -150, .15, -1), -5)
    assert reachable_travel_deg(1500, 1, .15) == (-150, 150)
    assert np.allclose(reachable_travel_deg(873.33, -1, .15), (-244.0005, 55.9995))
    with pytest.raises(HardwareError): physical_to_firmware(100, cal.rear, c, 1)
    with pytest.raises(HardwareError): physical_to_firmware(271, cal.rear, c, 1)
    with pytest.raises(HardwareError): ServoCalibration().validate(c.deg_per_us)
    with pytest.raises(HardwareError): small_direction_test_to_firmware(-10, 2300, 1, 120, .15, 1)


def test_trajectory_rate_validation():
    t = simulate(Config(duration=.2, servo_speed_deg_s=120))
    assert len(validate_trajectory(t, calibration())) == len(t.controls["time"])
    c = calibration(); c.firmware_speed_deg_s = .1
    with pytest.raises(HardwareError, match="Simulation expects"):
        validate_trajectory(t, c)
    rated_speed = simulate(Config(duration=.2, servo_speed_deg_s=240))
    c = calibration(); c.firmware_speed_deg_s = 120
    with pytest.raises(HardwareError, match="Simulation expects"):
        validate_trajectory(rated_speed, c)


def test_measured_servo_mapping_overrides_nominal_300_degree_assumption():
    # A five-turn servo can turn 180 physical degrees in 200 us.
    rear = ServoCalibration(reference_pulse_us=1500, reference_model_deg=90, direction=1,
                            minimum_deg=-180, maximum_deg=0, safe_deg=0,
                            clockwise_branch=True, firmware_zero_deg=0, measured_deg_per_us=.9, calibrated=True)
    front = ServoCalibration(reference_pulse_us=873.33, reference_model_deg=90, direction=-1,
                             minimum_deg=0, maximum_deg=180, safe_deg=0,
                             firmware_zero_deg=-94, measured_deg_per_us=.9, calibrated=True)
    rear.validate(.15)
    front.validate(.15)
    c = Config()
    assert np.isclose(physical_to_firmware(270, rear, c, 1), -30)
    assert np.isclose(physical_to_firmware(270, front, c, -1), 30, atol=.1)
    assert measured_slope_from_down_pose(1500, 1300, 1, -180) == .9
    assert measured_slope_from_down_pose(873.33, 673.33, -1, 180) == .9
    with pytest.raises(HardwareError, match="opposite"):
        measured_slope_from_down_pose(873.33, 673.33, 1, 180)


class FakeLink:
    def __init__(self):
        self.latest = {"gimbal_deg": (0.0, 0.0), "armed": False}
        self.zeros = (120.0, -150.0)
        self.closed = False
        self.sent = []
    def assert_safe(self):
        if self.latest["armed"]: raise HardwareError("ESC armed")
    def send_stop(self): self.sent.append("x")
    def send_servos(self, rear, front):
        self.sent.append(f"s {rear} {front} 0 0")
        self.latest["gimbal_deg"] = (rear, front)  # firmware command estimate, not physical feedback


def test_no_commands_before_authorization_and_no_esc_commands(tmp_path):
    t = simulate(Config(duration=.1, servo_speed_deg_s=120))
    link = FakeLink()
    playback = ServoPlayback(link, calibration(), t)
    with pytest.raises(HardwareError): playback.start(authorized=True)
    assert not link.sent
    playback.initialize()
    assert all(x == "x" or x.startswith("s ") and x.endswith(" 0 0") for x in link.sent)
    with pytest.raises(HardwareError): playback.start(authorized=False)
    playback.enable()
    with pytest.raises(HardwareError): playback.start(authorized=False)
    playback.start(authorized=True)
    time.sleep(.2)
    playback.stop()
    assert all(x == "x" or x.startswith("s ") and x.endswith(" 0 0") for x in link.sent)
    assert not any(x.startswith("a") for x in link.sent)
    from vertigo.storage import save_playback_log
    save_playback_log(tmp_path, playback.logs)
    assert "scheduled_monotonic_ns" in (tmp_path / "hardware_playback.csv").read_text().splitlines()[0]


def test_transport_rejects_arm_command_without_network():
    class FakeSocket:
        def __init__(self): self.messages = []
        def sendall(self, data): self.messages.append(data)
    link = PiLink()
    link.closed = False
    link.servo_only_confirmed = True
    link.sock = FakeSocket()
    with pytest.raises(HardwareError, match="forbidden"):
        link._send("a")
    link.send_servos(10, -10)
    assert link.sock.messages == [b"s 10.0000 -10.0000 0 0\n"]


def test_click_zero_uses_existing_Z_acknowledgement():
    link = PiLink()
    link.closed = False
    link.latest = {"armed": False}
    link.last_rx = time.monotonic()
    link.zeros = (0.0, 0.0)
    link.servo_only_confirmed = True
    sent = []
    def send(line):
        sent.append(line)
        link.zeros = (120.0, -150.0)
        link.zero_version += 1
    link._send = send
    assert link.capture_servo_zeros() == (120.0, -150.0)
    assert sent == ["Z"]


def test_hardware_seek_uses_stored_commands_without_optimizer(monkeypatch):
    t = simulate(Config(duration=.1, servo_speed_deg_s=120))
    link = FakeLink()
    playback = ServoPlayback(link, calibration(), t)
    playback.initialize()
    playback.enable()
    from vertigo import controller
    monkeypatch.setattr(controller.Controller, "allocate", lambda *args, **kwargs: (_ for _ in ()).throw(AssertionError("optimizer ran")))
    playback.seek(.05)
    assert playback.state == "PAUSED"
    assert playback.elapsed() == .05
    assert all(x == "x" or x.endswith(" 0 0") for x in link.sent)


def test_wheel_zero_commands_and_limits():
    import pytest
    from vertigo.hardware import HardwareError, PoweredPiLink
    link = PoweredPiLink()
    sent = []
    link._send = sent.append
    link.assert_safe = lambda: None
    link.set_steer_zero(0, -4.5)
    link.set_steer_zero(1, 2)
    assert sent == ["z 3 -4.5", "z 4 2.0"]
    for wheel, deg in ((2, 0), (0, 91), (1, float("nan"))):
        with pytest.raises(HardwareError):
            link.set_steer_zero(wheel, deg)
