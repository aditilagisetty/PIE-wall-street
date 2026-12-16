import pytest

from pi_bridge.wall_tracker import (WallTracker, backout_rear_pulse,
                                   backout_rear_target_pulse, front_ccw_from_up)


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
        assert fields[3:] == ["0.0000", "0.0000", "0.0000"]
    t.set_thrust(10, 20)
    assert t.command_for_pitch(-45).decode().split()[3:] == ["10.0000", "20.0000", "0.0000"]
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


def test_auto_p_flip_front_reaches_wall_pose_at_45_without_changing_manual_flip():
    auto = tracker(front_mode="staged_45")
    manual = tracker(front_mode="staged")
    wall = tracker(front_mode="both_wall")
    for angle, expected_from_up in ((0, 180), (30, 90), (45, 45), (60, 30), (90, 0)):
        assert front_ccw_from_up(angle, "staged_45") == pytest.approx(expected_from_up)
        fields = auto.command_for_pitch(-angle).decode().split()
        assert fields[5] == "0.0000"  # saved straight-ahead steering trims
    assert auto.command_for_pitch(-30) != wall.command_for_pitch(-30)
    assert auto.command_for_pitch(-45) == wall.command_for_pitch(-45)
    assert auto.command_for_pitch(-45.001) == wall.command_for_pitch(-45.001)
    assert manual.command_for_pitch(-30) == wall.command_for_pitch(-30)
    assert manual.command_for_pitch(-30) != auto.command_for_pitch(-30)


def test_wall_backout_rear_transition_and_manual_thrust_without_p_controller():
    rear_up, rear_wall = 750.591, 1365.248
    t = WallTracker(rear_up, 2087.379, rear_wall, 1536.408, 985.437,
                    -112.4, 88.1, front_mode="backout")
    start = rear_up + 180 / .150
    assert backout_rear_pulse(rear_up, rear_wall, 90) == pytest.approx(start)
    assert backout_rear_pulse(rear_up, rear_wall, 45) == pytest.approx((start + 2400) / 2)
    assert backout_rear_pulse(rear_up, rear_wall, 0) == pytest.approx(2400)
    for chassis in (90, 65, 39, 20, 0):
        fields = t.command_for_pitch(-chassis).decode().split()
        assert fields[0] == "s"
        assert fields[3:] == ["0.0000", "0.0000", "0.0000"]
        rear_pulse = 1500 + (-112.4 + float(fields[1])) / .150
        assert rear_pulse == pytest.approx(backout_rear_pulse(rear_up, rear_wall, chassis), abs=.001)
        assert front_ccw_from_up(chassis, "backout") == pytest.approx(90 - chassis + 70)
    t.set_thrust(10, 20)
    assert t.command_for_pitch(-20).decode().split()[3:] == ["10.0000", "20.0000", "0.0000"]
    with pytest.raises(ValueError, match="not available"):
        t.set_pflip(1, 1, [1] * 91)
    with pytest.raises(ValueError, match="outside"):
        backout_rear_pulse(1400, 1900, 39)   # up + 180° = 2600 µs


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
    assert t.command_for_pitch(-90).decode().split()[3:] == ["16.0000", "30.0000", "0.0000"]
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


def _softfall_tracker():
    return WallTracker(750.591, 2087.379, 1365.248, 1536.408, 985.437,
                       -112.4, 88.1, front_mode="softfall")


def test_soft_fall_ramps_on_wall_then_switches_below_80_and_ramps_front_to_final():
    from pi_bridge.wall_tracker import away_rear_pulse, front_pulse_from_up_down, pulse_from_marks
    t = _softfall_tracker()
    with pytest.raises(ValueError, match="not available"):
        t.set_pflip(1, 1, [1] * 91)
    t.set_softfall(30.0, 20.0, 3.0, 2.0, 45.0, 1.0, 1.0, 0.5)
    with pytest.raises(ValueError, match="soft fall"):
        t.set_thrust(1, 1)
    s = t.softfall_start_s
    assert t.softfall_pct(90, s + 1.5) == pytest.approx((0.0, 15.0))     # front ramps first
    assert t.softfall_pct(88, s + 4.0) == pytest.approx((10.0, 30.0))    # rear ramping, front holds
    assert t.softfall_pct(88, s + 4.5) == pytest.approx((15.0, 37.5))    # 1 s into rear: front -> final
    assert t.softfall_pct(88, s + 5.0) == pytest.approx((20.0, 45.0))
    assert t.softfall_pct(88, s + 5.4) == pytest.approx((20.0, 45.0))    # rear holds 0.5 s after its ramp
    assert t.softfall_pct(88, s + 5.5) == pytest.approx((0.0, 45.0))     # then rear off
    assert t.softfall_switch_s is None                                    # gimbals wait for the angle
    assert t.softfall_pct(84.9, s + 7.0) == pytest.approx((0.0, 45.0))
    assert t.softfall_switch_s is not None                                # switch latched below 85°
    assert t.softfall_pct(88, s + 7.5) == pytest.approx((0.0, 45.0))
    assert t.softfall_switch_s is not None                                # and stays latched
    # Poses: on the wall front faces the wall, rear pulls away; after the switch
    # the rear faces the wall and the front goes to wall-facing + 55° CCW.
    t2 = _softfall_tracker()
    fields = t2.command_for_pitch(-85).decode().split()
    assert 1500 + (-112.4 + float(fields[1])) / .150 == pytest.approx(away_rear_pulse(750.591, 1365.248, 85), abs=.01)
    assert 1500 + (88.1 - float(fields[2])) / .150 == pytest.approx(
        2087.379 + (90 - 85 + 65) * (985.437 - 2087.379) / 180, abs=.01)   # wall-facing + 65° CCW
    t2.set_softfall(0, 0, 3, 2, 0, 1, 1, 0.5)
    t2.command_for_pitch(-75)
    assert t2.softfall_switch_s is not None
    for chassis in (75, 30, 10.1):
        fields = t2.command_for_pitch(-chassis).decode().split()
        assert 1500 + (-112.4 + float(fields[1])) / .150 == pytest.approx(
            pulse_from_marks(750.591, 1365.248, 90 - chassis), abs=.01)
        per_deg = (985.437 - 2087.379) / 180
        assert 1500 + (88.1 - float(fields[2])) / .150 == pytest.approx(
            2087.379 + (90 - chassis + 55) * per_deg, abs=.01)   # wall-facing + 55° CCW
        assert fields[3:5] == ["0.0000", "0.0000"]


def test_soft_fall_stops_both_motors_at_10_degrees():
    t = _softfall_tracker()
    t.command_for_pitch(-5)                       # no cutoff before the sequence starts
    t.set_softfall(30.0, 20.0, 3.0, 2.0, 45.0, 0.5, 1.0, 0.5)
    t.command_for_pitch(-10.5)
    for chassis in (10, 3, -4):
        with pytest.raises(ValueError, match="soft fall finished"):
            t.command_for_pitch(-chassis)


def test_soft_fall_cuts_rear_for_good_once_tipping():
    t = _softfall_tracker()
    t.set_softfall(30.0, 20.0, 3.0, 2.0, 45.0, 0.5, 0.8, 0.5)
    s = t.softfall_start_s
    assert t.softfall_pct(87, s + 2.0) == pytest.approx((0.0, 20.0))     # rear not started: no latch
    assert t.softfall_pct(89, s + 4.8) == pytest.approx((18.0, 45.0))
    assert t.softfall_pct(87.9, s + 4.9) == pytest.approx((0.0, 45.0))   # tipping: rear cut, front kept
    assert t.softfall_pct(89, s + 5.0) == pytest.approx((0.0, 45.0))     # stays cut


def test_soft_fall_rejects_bad_settings_and_wrong_mode():
    for bad in ((101, 1, 1, 1, 1, 1, 1, 1), (1, 1, 0, 1, 1, 1, 1, 1), (1, 1, 1, 1, 1, 11, 1, 1),
                (1, 1, 1, 1, float("nan"), 1, 1, 1), (1, 1, 1, 1, 1, 1, -1, 1), (1, 1, 1, 1, 1, 1, 1, 11)):
        with pytest.raises(ValueError):
            _softfall_tracker().set_softfall(*bad)
    backout = WallTracker(750.591, 2087.379, 1365.248, 1536.408, 985.437, -112.4, 88.1, front_mode="backout")
    with pytest.raises(ValueError, match="Start soft-fall"):
        backout.set_softfall(1, 1, 1, 1, 1, 1, 1, 1)
