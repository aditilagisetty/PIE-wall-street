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
    assert t.softfall_pct(79.9, s + 7.0) == pytest.approx((0.0, 45.0))
    assert t.softfall_switch_s is not None                                # switch latched below 80°
    assert t.softfall_pct(88, s + 7.5) == pytest.approx((0.0, 45.0))
    assert t.softfall_switch_s is not None                                # and stays latched
    # Poses: on the wall front faces the wall, rear pulls away; after the switch
    # the rear servo stays put and the front goes to wall-facing + 85° CCW.
    t2 = _softfall_tracker()
    fields = t2.command_for_pitch(-88).decode().split()
    assert 1500 + (-112.4 + float(fields[1])) / .150 == pytest.approx(away_rear_pulse(750.591, 1365.248, 88), abs=.01)
    assert 1500 + (88.1 - float(fields[2])) / .150 == pytest.approx(
        2087.379 + (90 - 88 + 72) * (985.437 - 2087.379) / 180, abs=.01)   # wall-facing + 72° CCW
    t2.set_softfall(0, 0, 3, 2, 0, 1, 1, 0.5)
    t2.command_for_pitch(-75)
    assert t2.softfall_switch_s is not None
    for chassis in (75, 30, 10.1):
        fields = t2.command_for_pitch(-chassis).decode().split()
        assert 1500 + (-112.4 + float(fields[1])) / .150 == pytest.approx(
            away_rear_pulse(750.591, 1365.248, 80), abs=.01)                 # rear servo stays put
        per_deg = (985.437 - 2087.379) / 180
        assert 1500 + (88.1 - float(fields[2])) / .150 == pytest.approx(
            2087.379 + (90 - chassis + 85) * per_deg, abs=.01)   # wall-facing + 85° CCW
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
    assert t.softfall_pct(79, s + 2.0) == pytest.approx((0.0, 20.0))     # rear not started: no latch
    assert t.softfall_pct(81, s + 4.8) == pytest.approx((18.0, 45.0))
    assert t.softfall_pct(79.9, s + 4.9) == pytest.approx((0.0, 45.0))   # tipping: rear cut, front kept
    assert t.softfall_pct(89, s + 5.0) == pytest.approx((0.0, 45.0))     # stays cut


def test_soft_fall_rejects_bad_settings_and_wrong_mode():
    for bad in ((101, 1, 1, 1, 1, 1, 1, 1), (1, 1, 0, 1, 1, 1, 1, 1), (1, 1, 1, 1, 1, 11, 1, 1),
                (1, 1, 1, 1, float("nan"), 1, 1, 1), (1, 1, 1, 1, 1, 1, -1, 1), (1, 1, 1, 1, 1, 1, 1, 11)):
        with pytest.raises(ValueError):
            _softfall_tracker().set_softfall(*bad)
    backout = WallTracker(750.591, 2087.379, 1365.248, 1536.408, 985.437, -112.4, 88.1, front_mode="backout")
    with pytest.raises(ValueError, match="Start soft-fall"):
        backout.set_softfall(1, 1, 1, 1, 1, 1, 1, 1)


def _teensy_step(f, state, angle, t, fall_dps=0.0):
    """Line-for-line Python copy of softFallStep in test_rig/test_rig.ino (after the angle checks)."""
    (dry, zero, trigger, cut, off, ra, rb, rda, rdb, fa, fb, fda, fdb,
     front_pct, rear_pct, front_ramp, rear_ramp, final_pct, final_ramp, final_delay, rear_hold,
     tip_dps, tip_hold) = f
    front = front_pct * min(1.0, t / front_ramp)
    rear = rear_pct * min(1.0, max(0.0, (t - front_ramp) / rear_ramp))
    if t >= front_ramp + rear_ramp + rear_hold:
        rear = 0.0
    if t > front_ramp and angle < cut:
        state["cut"] = True
    if state["cut"]:
        rear = 0.0
    k = min(1.0, max(0.0, (t - front_ramp - final_delay) / final_ramp))
    front += (final_pct - front_pct) * k
    if angle < trigger:
        state["switched"] = True
    if tip_dps > 0 and t > front_ramp and fall_dps > tip_dps:
        state.setdefault("since", t)
    else:
        state.pop("since", None)
    if state["switched"] or ("since" in state and t - state["since"] >= tip_hold - 1e-9):
        state["jumped"] = True
    c = min(90.0, max(0.0, angle))
    rear_deg = rda + rdb * c if state["switched"] else ra + rb * min(90.0, max(trigger, angle))
    return rear, front, (rear_deg, fda + fdb * c if state.get("jumped") else fa + fb * c)


def test_front_jumps_early_on_tipping_speed_only_once_the_rear_pulls():
    t = _softfall_tracker()
    t.set_softfall(30.0, 20.0, 3.0, 2.0, 45.0, 0.5, 0.8, 0.5)
    f = [float(v) for v in t.teensy_softfall_command().split()[1:]]
    wall, falling = t.gimbal_fw(89.0, "softfall")[1], t.gimbal_fw(89.0, "softfall_down")[1]
    state = {"cut": False, "switched": False}
    front = lambda time_s, dps: _teensy_step(f, state, 89.0, time_s, dps)[2][1]
    assert front(2.00, 50) == front(2.05, 50) == pytest.approx(wall, abs=1e-4)   # rear not pulling yet
    assert front(4.00, 12) == pytest.approx(wall, abs=1e-4)
    assert front(4.01, 3) == front(4.02, 12) == pytest.approx(wall, abs=1e-4)    # a blip starts over
    assert front(4.04, 12) == pytest.approx(falling, abs=1e-4)                   # 20 ms in a row: start
    assert front(4.10, 0) == pytest.approx(falling, abs=1e-4)                    # latched
    assert state["switched"] is False and state["cut"] is False                  # rear keeps pulling


def test_teensy_soft_fall_line_matches_the_pi_reference_through_a_whole_fall():
    settings = (30.0, 20.0, 3.0, 2.0, 45.0, 0.5, 0.8, 0.5)
    reference = _softfall_tracker()
    reference.set_softfall(*settings)
    start = reference.softfall_start_s
    sent = _softfall_tracker()
    sent.set_softfall(*settings)
    line = sent.teensy_softfall_command()
    assert line.startswith(b"f ") and line.endswith(b"\n")
    assert len(line) < 320                               # the Teensy's line buffer
    f = [float(v) for v in line.split()[1:]]
    assert len(f) == 23 and f[0] == 0 and f[1] == 0 and f[2:5] == [80, 80, 10] and f[13:21] == list(settings) and f[21:] == [8, 0.02]
    state = {"cut": False, "switched": False}
    # On the wall, wobbling around the cut and trigger angles, then falling.
    path = ([(90.0, i * 0.1) for i in range(40)] + [(89.0, 4.0), (87.5, 4.1), (89.5, 4.2),
            (86.0, 4.4), (84.5, 4.6), (86.0, 4.7)]
            + [(84.0 - i, 4.8 + i * 0.02) for i in range(73)])
    for angle, t in path:
        rear_ref, front_ref = reference.softfall_pct(angle, start + t)
        mode = "softfall_down" if reference.softfall_switch_s is not None else "softfall"
        gimbal_ref = reference.gimbal_fw(min(90.0, max(0.0, angle)), mode)
        rear, front, gimbals = _teensy_step(f, state, angle, t)
        assert (rear, front) == pytest.approx((rear_ref, front_ref), abs=1e-9), (angle, t)
        assert gimbals == pytest.approx(gimbal_ref, abs=1e-4), (angle, t)
    assert state == {"cut": True, "switched": True, "jumped": True}


def test_after_handing_soft_fall_to_the_teensy_the_pi_only_sends_heartbeats():
    t = _softfall_tracker()
    telemetry = b"T,1,0,0,0,0,1,0,0,0,-89.0,0,0,0,0,1,0\n"
    assert t.command_for_telemetry(telemetry).startswith(b"s ")
    with pytest.raises(ValueError, match="Set the soft fall"):
        t.teensy_softfall_command()
    t.set_softfall(0, 0, 3, 2, 0, 1, 1, 0.5)
    assert t.teensy_softfall_command(dry=True).split()[1] == b"1.000000"
    assert t.command_for_telemetry(telemetry) == b"h\n"
    with pytest.raises(ValueError, match="IMU"):
        t.command_for_telemetry(b"T,1,0,0,0,0,1,0,0,0,nan,0,0,0,0,1,0\n")


def _bridge_with_softfall():
    import importlib.util
    import pathlib
    import queue
    import sys
    import threading
    here = pathlib.Path(__file__).parents[2] / "pi_bridge"
    sys.path.insert(0, str(here))                 # pi_bridge.py imports wall_tracker directly
    spec = importlib.util.spec_from_file_location("pi_bridge_script", here / "pi_bridge.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    bridge = module.Bridge.__new__(module.Bridge)   # no UART or socket
    bridge.lock, bridge.uart_lock = threading.Lock(), threading.Lock()
    bridge.out_q, bridge.client = queue.Queue(), object()
    bridge.uart_writes = []
    bridge.write_uart = bridge.uart_writes.append
    tracker = _softfall_tracker()
    tracker.set_softfall(0, 0, 3, 2, 0, 1, 1, 0.5)
    tracker.teensy_softfall_command()
    bridge.wall_tracker = tracker
    return bridge


def _sent(bridge):
    out = []
    while not bridge.out_q.empty():
        out.append(bridge.out_q.get_nowait())
    return out


def test_bridge_relays_teensy_soft_fall_reports_and_stops_when_it_ends():
    b = _bridge_with_softfall()
    b.softfall_message("# softfall active (dry: ESCs held at 0)")
    b.softfall_message("# softfall switched")
    assert _sent(b) == [b"# pi: softfall active\n", b"# pi: softfall switched\n"]
    b.softfall_message("# softfall done: 9.9 deg is at or below 10.0 deg, both motors off")
    assert b.wall_tracker is None and b.uart_writes == [b"x\n"]
    assert _sent(b) == [b"# pi: wall tracking stopped: soft fall finished: 9.9 deg is at or below "
                        b"10.0 deg, both motors off\n"]
    for report, reason in (("# softfall aborted: no command for 0.5 s", b"Teensy soft fall aborted: no command"),
                           ("# softfall refused: ESCs are not armed", b"Teensy soft fall refused: ESCs"),
                           ("# unknown command (s a x v z Z i u b e)", b"Teensy firmware has no soft fall")):
        b = _bridge_with_softfall()
        b.softfall_message(report)
        assert b.wall_tracker is None and reason in _sent(b)[0]


def test_wall_climb_turns_both_thrusts_equally_from_wall_to_up():
    rear_up, rear_wall, front_up, front_down = 750.591, 1365.248, 2073.620, 874.233
    t = WallTracker(rear_up, front_up, rear_wall, 1473.9, front_down, -75, 75, front_mode="climb")

    def pulses(chassis):
        fields = [float(v) for v in t.command_for_pitch(-chassis).decode().split()[1:]]
        return 1500 + (-75 + fields[0]) / .15, 1500 + (75 - fields[1]) / .15

    assert pulses(90) == pytest.approx((rear_up, front_up), abs=.01)       # starts pushing into the wall
    t.set_climb_angle(90)
    t.climb_deg = 90.0
    # straight up on the wall = the poses that push toward the wall with the chassis flat
    assert pulses(90) == pytest.approx((rear_wall, (front_up + front_down) / 2), abs=.01)
    t.climb_deg = t.climb_target_deg = 60.0
    rear, front = pulses(90)
    assert (rear - rear_up) / (rear_wall - rear_up) == pytest.approx(60 / 90, abs=1e-4)
    assert (front - front_up) / (front_down - front_up) == pytest.approx(60 / 180, abs=1e-4)
    # the chassis counts as 90 degrees whatever the IMU reads, so the servos stay locked
    for reading in (60, 81, 83, 87, 90, 97, 108):
        assert pulses(reading) == pytest.approx((rear, front), abs=.01)


def test_wall_climb_glides_and_refuses_bad_angles():
    t = tracker(front_mode="climb")
    t.climb_step_s = 100.0
    t.set_climb_angle(6)
    t.step_climb(100.05)
    assert t.climb_deg == pytest.approx(3)
    t.step_climb(100.15)
    assert t.climb_deg == pytest.approx(6)
    for bad in (-1, 91, float("nan")):
        with pytest.raises(ValueError):
            t.set_climb_angle(bad)
    assert t.climb_target_deg == 6
    with pytest.raises(ValueError):
        tracker(front_mode="staged").set_climb_angle(30)


def test_flip_up_hands_over_to_climb_without_a_jump():
    t = tracker(front_mode="staged_45")
    t.climb_requested = True
    t.command_for_pitch(-90)
    assert t.climb_note == "refused: P flip-up is not running" and t.front_mode == "staged_45"
    t.set_pflip(19, 7, [46.0] * 90 + [36.0])
    t.pflip_start_s -= 10
    t.climb_requested = True
    t.command_for_pitch(-40)                 # too early: the flip-up keeps running
    assert t.climb_note.startswith("refused") and t.pflip is not None
    before = t.command_for_pitch(-90)
    t.climb_requested = True
    assert t.command_for_pitch(-90) == before   # same servo targets and same motor thrust
    assert t.climb_note == "active" and t.front_mode == "climb" and t.pflip is None
    t.set_thrust(43, 43)                     # the laptop now sets thrust
    t.set_climb_angle(65)
    assert t.command_for_pitch(-90).split()[3:5] == [b"43.0000", b"43.0000"]


def test_p_flip_front_faces_wall_from_35_degrees():
    for angle, expected in ((0, 180), (35, 55), (60, 30), (90, 0)):
        assert front_ccw_from_up(angle, "staged_35") == pytest.approx(expected)
    assert front_ccw_from_up(34.999, "staged_35") == pytest.approx(55, abs=.01)


def test_flip_down_from_climb_turns_rear_only_when_off_and_meets_soft_fall(monkeypatch):
    import pi_bridge.wall_tracker as wt
    clock = [100.0]
    monkeypatch.setattr(wt.time, "monotonic", lambda: clock[0])
    t = WallTracker(750.591, 2073.620, 1365.248, 1473.9, 874.233, -75, 75, front_mode="climb")
    t.set_climb_angle(65)

    def step(reading=-88):
        clock[0] += .02
        return [float(v) for v in t.command_for_pitch(reading).decode().split()[1:]]

    t.set_thrust(45, 45)
    for _ in range(100): start = step()
    t.flipdown_requested = True
    step(-70)                                     # leaning: refused, climb carries on
    assert t.climb_note.startswith("flipdown refused") and not t.flipdown
    t.flipdown_requested = True
    step()
    assert t.climb_note == "flipdown started"
    for _ in range(100): now = step()             # rear motor still on: rear servo must not move
    assert now[0] == pytest.approx(start[0]) and t.flipdown
    t.set_thrust(0, 20)
    t.set_thrust(30, 20)                          # the rear cannot come back on
    assert t.rear_pct == 0
    for _ in range(35): now = step()
    assert now[0] == pytest.approx(start[0])      # still spinning down
    last, biggest = now, 0.0
    for _ in range(300):
        now = step()
        biggest, last = max(biggest, abs(now[0] - last[0])), now
        if t.front_mode == "softfall": break
    assert t.climb_note == "flipdown ready" and biggest < 3
    after = step()                                # no jump into the soft fall pose
    assert after[:2] == pytest.approx(now[:2], abs=.01)
    assert t.imu_zero_raw_deg == pytest.approx(2)  # 88 degrees now counts as 90
    t.set_softfall(20, 15, .05, 2, 49, .5, .8, .5)
    assert t.teensy_softfall_command().startswith(b"f 0.000000 2.000000 80.0")


def test_steering_only_during_wall_climb():
    t = tracker(front_mode="climb")
    t.set_steer(8)
    assert t.command_for_pitch(-90).split()[5] == b"8.0000"
    t.set_steer(-20)
    assert t.command_for_pitch(-90).split()[5] == b"-20.0000"
    for bad in (21, float("nan")):
        with pytest.raises(ValueError):
            t.set_steer(bad)
    assert t.steer_deg == -20
    with pytest.raises(ValueError):
        tracker(front_mode="staged_35").set_steer(5)
    full = WallTracker(750.591, 2073.620, 1365.248, 1473.9, 874.233, -75, 75, front_mode="climb")
    full.set_steer(8)
    full.flipdown_requested = True
    assert full.command_for_pitch(-90).split()[5] == b"0.0000"   # flip down straightens the wheels
    with pytest.raises(ValueError):
        full.set_steer(5)


def test_teensy_flip_up_gimbal_lines_match_the_pi():
    def telemetry(angle): return ("T" + ",0" * 9 + f",{110.3 - angle}" + ",0" * 6).encode()
    for mode, end in (("staged", 30), ("staged_45", 45)):
        t = WallTracker(750.591, 2073.620, 1365.248, 1473.9, 874.233, -75, 75, front_mode=mode, imu_zero_raw_deg=110.3)
        first, second = t.command_for_telemetry(telemetry(0)).splitlines()
        assert first.startswith(b"k ") and second.startswith(b"s ")
        assert t.command_for_telemetry(telemetry(1)).startswith(b"s ")      # sent once
        zero, brk, ra, rb, la, lb, ha, hb = (float(v) for v in first.split()[1:])
        assert (zero, brk) == (pytest.approx(110.3), end)
        for angle in (0, 10, end - .1, end + .1, 60, 90):                   # trackStep in test_rig.ino
            rear, front = (float(v) for v in t.command_for_pitch(110.3 - angle).split()[1:3])
            assert ra + rb * angle == pytest.approx(rear, abs=.01)
            assert (la + lb * angle if angle <= brk else ha + hb * angle) == pytest.approx(front, abs=.01)
    t.set_pflip(20, 7, [40.0] * 91)
    t.command_for_telemetry(telemetry(90))
    t.climb_requested = True
    assert t.command_for_telemetry(telemetry(90)).splitlines()[0] == b"k"   # climb: the Pi aims again
    assert tracker(front_mode="climb").command_for_telemetry(telemetry(90)).startswith(b"s ")
