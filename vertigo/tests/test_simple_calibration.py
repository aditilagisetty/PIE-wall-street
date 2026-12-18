import numpy as np
import pytest

from vertigo.config import Config
from vertigo.hardware import HardwareError, physical_to_firmware
from vertigo.hardware import validate_trajectory
from vertigo.simple_calibration import PulseCalibration
from vertigo.simple_dashboard import command_for_pulse, pulse_for_command
from vertigo.simulator import simulate


def test_pulse_slider_command_round_trip_and_bounds():
    for zero, direction in ((0, 1), (-94, -1)):
        for pulse in (500, 900, 1500, 2000, 2500):
            command = command_for_pulse(pulse, zero, direction)
            assert np.isclose(pulse_for_command(command, zero, direction), pulse)
    with pytest.raises(HardwareError): command_for_pulse(2510, 0, 1)


def test_two_visual_marks_make_independent_hardware_mappings(tmp_path):
    cal = PulseCalibration()
    for side, zero, down, firmware_zero in (("rear", 1500, 1300, 0),
                                            ("front", 873.333333, 673.333333, -94)):
        p = getattr(cal, side)
        p.zero_us, p.down_us, p.firmware_zero_deg = zero, down, firmware_zero
        p.lower_us, p.upper_us = 500, 2500
        p.lower_saved = p.upper_saved = True
    path = tmp_path / "servo_pulses.json"
    cal.save(path)
    mapping = PulseCalibration.load(path).hardware_mapping((0, -94))
    mapping.validate(Config(), (0, -94))
    assert np.isclose(mapping.rear.measured_deg_per_us, .9)
    assert np.isclose(mapping.front.measured_deg_per_us, .9)
    assert np.isclose(physical_to_firmware(270, mapping.rear, Config(), 1), -30)
    assert np.isclose(physical_to_firmware(270, mapping.front, Config(), -1), 30, atol=.1)
    with pytest.raises(HardwareError, match="zero changed"):
        cal.hardware_mapping((1, -94))


def test_playback_requires_up_and_down_marks():
    with pytest.raises(HardwareError, match="save up-facing zero"):
        PulseCalibration().hardware_mapping((0, 0))


def test_up_down_marks_suffice_until_trajectory_needs_more_travel():
    cal = PulseCalibration()
    for side, zero, down, firmware_zero in (("rear", 1000, 750, -75),
                                            ("front", 1900, 1650, 60)):
        p = getattr(cal, side)
        p.zero_us, p.down_us, p.firmware_zero_deg = zero, down, firmware_zero
    mapping = cal.hardware_mapping((-75, 60))
    assert mapping.rear.minimum_deg == -180
    traj = simulate(Config())
    required = cal.required_pulses(traj, (-75, 60))
    assert required["rear"][0] < cal.rear.down_us
    with pytest.raises(HardwareError, match="outside calibrated travel"):
        validate_trajectory(traj, mapping, allow_servo_lag=True)
    cal.rear.lower_us, cal.rear.lower_saved = np.floor(required["rear"][0]), True
    mapping = cal.hardware_mapping((-75, 60))
    assert len(validate_trajectory(traj, mapping, allow_servo_lag=True)) == len(traj.controls["time"])


def test_rear_down_mark_may_be_higher_pulse_and_survives_new_zero(tmp_path):
    cal = PulseCalibration()
    cal.rear.zero_us, cal.rear.down_us, cal.rear.firmware_zero_deg = 761.3, 1951.7, -110.8
    cal.front.zero_us, cal.front.down_us, cal.front.firmware_zero_deg = 2030, 875.9, 79.5
    cal.rear.zero_us, cal.rear.firmware_zero_deg = 829, -100.7
    path = tmp_path / "cal.json"
    cal.save(path)
    loaded = PulseCalibration.load(path)
    assert loaded.rear.down_us == 1951.7
    mapping = loaded.hardware_mapping((-100.7, 79.5))
    assert not mapping.rear.clockwise_branch
    assert not mapping.front.clockwise_branch
    traj = simulate(Config())
    assert len(validate_trajectory(traj, mapping, allow_servo_lag=True)) == len(traj.controls["time"])


def test_real_saved_mark_rounding_does_not_reject_exact_180_endpoint():
    cal = PulseCalibration()
    cal.rear.zero_us, cal.rear.down_us, cal.rear.firmware_zero_deg = (
        750.6527415143603, 1967.3629242819843, -112.4)
    cal.front.zero_us, cal.front.down_us, cal.front.firmware_zero_deg = (
        2066.579634464752, 886.4229765013055, 85.0)
    mapping = cal.hardware_mapping((-112.4, 85.0))
    assert mapping.rear.maximum_deg == pytest.approx(180)
    assert mapping.front.maximum_deg == pytest.approx(180)
    assert len(validate_trajectory(simulate(Config()), mapping, allow_servo_lag=True)) == 101
