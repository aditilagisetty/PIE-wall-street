import pytest

from pi_bridge.wall_tracker import WallTracker, front_ccw_from_up


def tracker(**kwargs):
    return WallTracker(1000, 2000, 1600, 1400, 800, -75, 75, **kwargs)


def test_pi_tracker_uses_saved_direction_and_keeps_thrust_zero():
    t = tracker()
    for pitch, expected_rear_pulse, expected_front_pulse in (
            (0, 1600, 800), (30, 1400, 1600), (45, 1300, 1700), (90, 1000, 2000)):
        fields = t.command_for_pitch(-pitch).decode().split()
        assert fields[0] == "s"
        rear_fw, front_fw = float(fields[1]), float(fields[2])
        assert 1500 + (-75 + rear_fw)/.15 == pytest.approx(expected_rear_pulse, abs=.001)
        assert 1500 + (75 - front_fw)/.15 == pytest.approx(expected_front_pulse, abs=.001)
        assert fields[3:] == ["0.0000", "0.0000"]
    t.set_thrust(10, 20)
    assert t.command_for_pitch(-45).decode().split()[3:] == ["10.0000", "20.0000"]
    assert front_ccw_from_up(0) == pytest.approx(180)
    assert front_ccw_from_up(30) == pytest.approx(60)
    at_30 = t.command_for_pitch(-30).decode().split()[2]
    just_after_30 = t.command_for_pitch(-30.001).decode().split()[2]
    assert float(just_after_30) == pytest.approx(float(at_30), abs=.01)
    assert front_ccw_from_up(0, "both_wall") == pytest.approx(90)
    for pitch in (0, 15, 30, 45, 90):
        assert pitch + 90 + front_ccw_from_up(pitch, "both_wall") == pytest.approx(180)
    for pitch in (30, 45, 90):
        assert pitch + 90 + front_ccw_from_up(pitch, "staged") == pytest.approx(180)
    for pitch in (30, 45, 90):
        assert tracker(front_mode="staged").command_for_pitch(-pitch) == tracker(front_mode="both_wall").command_for_pitch(-pitch)
    assert tracker(front_mode="both_wall").command_for_pitch(0).startswith(b"s ")
    zeroed = tracker(front_mode="staged", imu_zero_raw_deg=41.4)
    assert zeroed.command_for_pitch(41.4) == tracker().command_for_pitch(0)
    assert zeroed.command_for_pitch(46.4) == zeroed.command_for_pitch(41.4)
    assert zeroed.command_for_pitch(11.4) == tracker().command_for_pitch(-30)
    assert t.command_for_pitch(10) == t.command_for_pitch(0)
    assert t.command_for_pitch(-100) == t.command_for_pitch(-90)


def test_pi_tracker_rejects_unreachable_marked_path_and_invalid_pitch():
    with pytest.raises(ValueError, match="down-facing"):
        WallTracker(1000, 1000, 1600, 1400, 2600, -75, 75)
    t = tracker()
    with pytest.raises(ValueError, match="IMU angle"):
        t.command_for_pitch(95)
    with pytest.raises(ValueError, match="IMU angle"):
        t.command_for_pitch(-100.1)
    with pytest.raises(ValueError, match="ESC percentages"):
        t.set_thrust(-1, 0)
    assert t.expired(t.last_client_s + .6)


def test_pflip_thrust_follows_angle_on_pi_and_eases_in():
    t = tracker()
    table = [40 - 10 * a / 90 for a in range(91)]   # 40 % flat -> 30 % at the wall
    t.set_pflip(16, 2.0, table)
    start = t.pflip_start_s
    assert t.pflip_pct(0, now=start) == pytest.approx((0, 0))
    assert t.pflip_pct(0, now=start + 1) == pytest.approx((8, 20))
    assert t.pflip_pct(0, now=start + 5) == pytest.approx((16, 40))
    assert t.pflip_pct(45.5, now=start + 5)[1] == pytest.approx(40 - 10 * 45.5 / 90)
    assert t.pflip_pct(95, now=start + 5)[1] == pytest.approx(30)      # clamped at the wall
    t.pflip_start_s -= 10                                              # ease-in finished
    assert t.command_for_pitch(-90).decode().split()[3:] == ["16.0000", "30.0000"]
    with pytest.raises(ValueError):
        t.set_thrust(10, 10)                                           # laptop can't override


def test_pflip_rejects_bad_tables():
    t = tracker()
    with pytest.raises(ValueError):
        t.set_pflip(10, 2.0, [10] * 90)
    with pytest.raises(ValueError):
        t.set_pflip(10, 2.0, [10] * 90 + [101])
    with pytest.raises(ValueError):
        t.set_pflip(10, 0, [10] * 91)
