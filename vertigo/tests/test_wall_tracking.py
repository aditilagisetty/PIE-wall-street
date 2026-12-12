import json
import pytest

from vertigo.wall_tracking import ImuZero, WallZeros, firmware_command_for_pulse


def test_imu_zero_is_persistent_and_applied_to_tracking_angle(tmp_path):
    path = tmp_path / "imu_zero.json"
    ImuZero(41.4).save(path)
    loaded = ImuZero.load(path)
    assert loaded.angle(41.4) == pytest.approx(0)
    assert loaded.angle(11.4) == pytest.approx(30)
    assert loaded.angle(71.4) == pytest.approx(-30)
    assert ImuZero(109.9).angle(19.9) == pytest.approx(90)


def test_saved_up_and_wall_marks_define_each_servo_direction(tmp_path):
    path = tmp_path / "zeros.json"
    marks = WallZeros(1000, 2000, 1600, 1400, 800)
    marks.save(path)
    assert json.loads(path.read_text())["rear_wall_us"] == 1600
    loaded = WallZeros.load(path)
    assert loaded.track_pulses(0, "both_wall") == pytest.approx((1600, 1400))
    assert loaded.track_pulses(45, "both_wall") == pytest.approx((1300, 1700))
    assert loaded.track_pulses(90, "both_wall") == pytest.approx((1000, 2000))
    assert loaded.track_pulses(0, "staged") == pytest.approx((1600, 800))
    assert loaded.track_pulses(30, "staged") == pytest.approx((1400, 1600))
    assert loaded.track_pulses(-10, "both_wall") == loaded.track_pulses(0, "both_wall")
    assert loaded.track_pulses(100, "both_wall") == loaded.track_pulses(90, "both_wall")


def test_old_one_point_calibration_is_not_used_as_wall_direction(tmp_path):
    path = tmp_path / "zeros.json"
    path.write_text('{"rear_zero_us": 1950, "front_zero_us": 2065, '
                    '"rear_deg_per_us": 0.15, "front_deg_per_us": 0.15}')
    assert WallZeros.load(path) == WallZeros()


def test_tracking_requires_all_four_marks_and_valid_range():
    with pytest.raises(ValueError, match="Save rear up/wall"):
        WallZeros().track_pulses(40)
    with pytest.raises(ValueError, match="Chassis angle"):
        WallZeros(1000, 2000, 1600, 1400).track_pulses(100.1)
    with pytest.raises(ValueError, match="Chassis angle"):
        WallZeros(1000, 2000, 1600, 1400).track_pulses(-10.1)
    with pytest.raises(ValueError, match="too close"):
        WallZeros(1000, 2000, 1020, 1400, 800).track_pulses(0, "both_wall")
    with pytest.raises(ValueError, match="down-facing"):
        WallZeros(1000, 1000, 1600, 1400, 2600).track_pulses(0, "both_wall")


def test_front_staged_uses_measured_down_pose_not_extrapolation():
    marks = WallZeros(1970, 2094, 2495, 1500, 906, True)
    assert marks.track_pulses(0, "staged") == pytest.approx((2495, 906))
    assert marks.track_pulses(30, "staged")[1] == pytest.approx(1698)
    assert marks.track_pulses(30.001, "staged")[1] == pytest.approx(1698, abs=.01)
    assert marks.track_pulses(90, "staged") == pytest.approx((1970, 2094))
    with pytest.raises(ValueError, match="down-facing"):
        WallZeros(1970, 2094, 2495, 1500).track_pulses(0, "staged")
    assert marks.track_pulses(0, "both_wall")[1] == pytest.approx(1500)


def test_raw_pulse_to_existing_teensy_command_has_no_extra_reversal():
    for pulse, fw_zero, direction in ((1300, -119.1, 1), (1700, 86.9, -1)):
        command = firmware_command_for_pulse(pulse, fw_zero, direction)
        returned_pulse = 1500 + (fw_zero + direction * command) / .15
        assert returned_pulse == pytest.approx(pulse)
