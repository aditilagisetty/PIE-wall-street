import asyncio
import json
import math

import pytest

from pi_bridge.rc_server import (ARM_HOLD_S, DEFAULT_CONFIG, HERE, LOG_FIELDS, LOG_TAIL_S, Controller, DriveLog,
                                 ThrustCurve, firmware_deg_for_pulse, parse_speed, save_drive_poses, WsReader, ws_accept_key,
                                 ws_frame)

ZEROS = "# zero: 10.0 -20.0 1.5 -0.5 0.0 0.0"
LINEAR = ThrustCurve([(0, 0), (100, 50)])    # 1 % = 0.5 N, so the tests' numbers stay simple
N_PER_PCT = 0.5


def telemetry(g1=0.0, g2=0.0, armed=False, steer=0.0):
    return f"T,1000,{g1},{g2},0.0,0.0,{1 if armed else 0},{steer},0,0,1.0,0.5,0.0,0.01,0.02,1.0,0.0"


def ready(now=0.0, curve=LINEAR, **config):
    c = Controller({**DEFAULT_CONFIG, **config}, curve)
    c.on_line(ZEROS, now)
    c.on_line("# steering limit: 30.6", now)
    c.on_line(telemetry(), now)
    c.on_phone({"t": "drive", "thr": 0, "steer": 0, "max": 20}, now)
    return c


def s_fields(lines):
    s = [line for line in lines if line.startswith("s ")]
    assert len(s) == 1
    return [float(x) for x in s[0].split()[1:]]


def speed_line(v=0.0, a=0.0, still=False):
    return f"E,{v},{a},{1 if still else 0}"


def arm_fully(c, now=0.0, with_speed=False, **drive):
    """Walk the arm sequence with a cooperating Teensy; returns the time at ARMED."""
    msg = {"t": "drive", "thr": 0, "steer": 0, "max": 20, **drive}
    c.on_phone(msg, now)
    if with_speed:
        c.on_line(speed_line(still=True), now)
    lines, error = c.on_phone({"t": "arm"}, now)
    assert error is None and c.state == "posing"
    g1, g2 = c.gimbal_cmd
    for step, armed in ((.05, False), (.05, True), (ARM_HOLD_S + .01, True)):
        now += step
        c.on_line(telemetry(g1, g2, armed=armed), now)
        if with_speed:
            c.on_line(speed_line(still=True), now)
        c.on_phone(msg, now)
        lines = c.tick(now)
        if step == .05 and not armed:
            assert "a" in lines and c.state == "arming"
    assert c.state == "armed"
    return now


def drive_step(c, now, thr, v, a=0.0, **drive):
    """One 20 Hz step while armed: Teensy reports, phone stick, tick. Returns (rear %, front %)."""
    g1, g2 = c.gimbal_cmd
    c.on_line(telemetry(g1, g2, armed=True), now)
    c.on_line(speed_line(v, a), now)
    c.on_phone({"t": "drive", "thr": thr, "steer": 0, "max": 20, **drive}, now)
    _, _, rear, front, _ = s_fields(c.tick(now))
    return rear, front


def test_drive_pose_matches_existing_drive_panel_conversion():
    # Same formula as vertigo.wall_tracking.firmware_command_for_pulse
    assert firmware_deg_for_pulse(1500, 0, 1) == 0
    assert firmware_deg_for_pulse(1600, 10, -1) == pytest.approx(-(15 - 10))
    with pytest.raises(ValueError):
        firmware_deg_for_pulse(2600, 0, 1)


def test_disarmed_sends_zero_throttle_and_holds_gimbals_still():
    c = ready()
    c.on_phone({"t": "drive", "thr": 1, "steer": 0.5, "max": 20}, 0.0)
    g1, g2, p1, p2, steer = s_fields(c.tick(0.0))
    assert (g1, g2) == (0.0, 0.0)            # from telemetry, not the drive pose
    assert (p1, p2) == (0, 0)
    assert steer == pytest.approx(-0.5 * 30.6, abs=.05)   # stick right = negative (Teensy + = left)


def test_arm_needs_throttle_released_and_fresh_teensy():
    c = ready()
    c.on_phone({"t": "drive", "thr": .5, "steer": 0, "max": 20}, 0.0)
    assert c.on_phone({"t": "arm"}, 0.0)[1] == "let go of the throttle stick first"
    c = ready()
    assert c.on_phone({"t": "arm"}, 1.0)[1] == "no telemetry from the Teensy"


def test_full_arm_sequence_then_both_props_idle_and_one_speeds_up():
    c = ready()                              # idle_pct 10 by default
    now = arm_fully(c)
    expected = [firmware_deg_for_pulse(DEFAULT_CONFIG["drive_pose_rear_us"], 10.0, 1),
                firmware_deg_for_pulse(DEFAULT_CONFIG["drive_pose_front_us"], -20.0, -1)]
    assert c.gimbal_cmd == pytest.approx(expected)
    c.on_phone({"t": "drive", "thr": 0, "steer": 0, "max": 20}, now)
    _, _, rear, front, _ = s_fields(c.tick(now))
    assert (rear, front) == (10.0, 10.0)     # stick centered: both props at idle
    c.on_phone({"t": "drive", "thr": 0.5, "steer": 0, "max": 20}, now)
    _, _, rear, front, _ = s_fields(c.tick(now))
    assert (rear, front) == (15.0, 10.0)     # forward motor is rear by default; halfway from idle to max
    c.on_phone({"t": "drive", "thr": -1, "steer": 0, "max": 20}, now)
    _, _, rear, front, _ = s_fields(c.tick(now))
    assert (rear, front) == (10.0, 20.0)
    c.on_phone({"t": "drive", "thr": 1, "steer": 0, "max": 20, "swap": True}, now)
    _, _, rear, front, _ = s_fields(c.tick(now))
    assert (rear, front) == (20.0, 10.0)     # swap is ignored while armed


def test_idle_comes_from_the_phone_and_is_capped():
    c = ready()
    now = arm_fully(c)
    c.on_phone({"t": "drive", "thr": 0, "steer": 0, "max": 20, "base": 5}, now)
    assert s_fields(c.tick(now))[2:4] == [5.0, 5.0]
    c.on_phone({"t": "drive", "thr": 0, "steer": 0, "max": 20, "base": 0}, now)
    assert s_fields(c.tick(now))[2:4] == [0.0, 0.0]      # idle 0 = the old one-prop driving
    c.on_phone({"t": "drive", "thr": 1, "steer": 0, "max": 20, "base": 0}, now)
    assert s_fields(c.tick(now))[2:4] == [20.0, 0.0]
    c.on_phone({"t": "drive", "thr": 1, "steer": 0, "max": 20, "base": 500}, now)
    assert s_fields(c.tick(now))[2:4] == [40.0, 40.0]    # idle capped by max_throttle_pct
    c.on_phone({"t": "drive", "thr": 1, "steer": 0, "max": 20, "base": 25}, now)
    assert s_fields(c.tick(now))[2:4] == [25.0, 25.0]    # max below idle: the stick adds nothing


def test_swap_applies_while_idle():
    c = ready()
    now = arm_fully(c, swap=True)
    c.on_phone({"t": "drive", "thr": 1, "steer": 0, "max": 20, "swap": True}, now)
    _, _, rear, front, _ = s_fields(c.tick(now))
    assert (rear, front) == (10.0, 20.0)


def test_max_throttle_is_capped_by_config():
    c = ready(max_throttle_pct=30)
    now = arm_fully(c)
    c.on_phone({"t": "drive", "thr": 1, "steer": 0, "max": 95}, now)
    _, _, rear, _, _ = s_fields(c.tick(now))
    assert rear == 30.0


def test_no_throttle_during_three_second_hold():
    c = ready()
    c.on_phone({"t": "arm"}, 0.0)
    g1, g2 = c.gimbal_cmd
    c.on_line(telemetry(g1, g2), .05)
    c.on_phone({"t": "drive", "thr": 0, "steer": 0, "max": 20}, .05)
    c.tick(.05)
    c.on_line(telemetry(g1, g2, armed=True), .1)
    c.on_phone({"t": "drive", "thr": 1, "steer": 0, "max": 20}, .1)
    _, _, rear, front, _ = s_fields(c.tick(.1))
    assert c.state == "hold" and (rear, front) == (0, 0)


def test_phone_silence_stops():
    c = ready()
    now = arm_fully(c)
    c.on_line(telemetry(*c.gimbal_cmd, armed=True), now + .5)
    lines = c.tick(now + .5)                # last drive message was at `now`
    assert lines[0] == "x" and c.state == "idle"
    assert c.last_stop_reason == "phone signal lost"
    assert s_fields(lines)[2:4] == [0, 0]


def test_stale_telemetry_and_teensy_disarm_stop():
    c = ready()
    now = arm_fully(c)
    c.on_phone({"t": "drive", "thr": 0, "steer": 0, "max": 20}, now + .6)
    assert c.tick(now + .6)[0] == "x" and c.last_stop_reason == "Teensy telemetry lost"
    c = ready()
    now = arm_fully(c)
    c.on_line(telemetry(*c.gimbal_cmd, armed=False), now + .05)
    c.on_phone({"t": "drive", "thr": 0, "steer": 0, "max": 20}, now + .05)
    assert c.tick(now + .05)[0] == "x" and c.last_stop_reason == "Teensy disarmed itself"


def test_unexpected_armed_teensy_gets_stop_while_idle():
    c = ready()
    c.on_line(telemetry(armed=True), 0.0)
    assert c.tick(0.0)[0] == "x"


def test_gimbals_that_never_arrive_abort_arming():
    c = ready()
    c.on_phone({"t": "arm"}, 0.0)
    for k in range(1, 100):
        now = k * .05
        c.on_line(telemetry(), now)          # gimbals stuck at 0
        c.on_phone({"t": "drive", "thr": 0, "steer": 0, "max": 20}, now)
        lines = c.tick(now)
        assert "a" not in lines
        if c.state == "idle":
            break
    assert c.last_stop_reason == "gimbals did not reach the drive poses"


def test_trim_only_while_disarmed():
    c = ready()
    assert c.on_phone({"t": "trim", "wheel": 1, "delta": .5}, 0.0) == (["z 4 0.0"], None)
    assert c.on_phone({"t": "trim", "wheel": 0, "delta": 5}, 0.0)[1] == "bad trim request"
    arm_fully(c)
    assert c.on_phone({"t": "trim", "wheel": 0, "delta": .5}, 0.0)[1].startswith("STOP")


def gimbal(c, action, which=None, delta=None, now=0.0):
    return c.on_phone({"t": "gimbal", "action": action, "which": which, "delta": delta}, now)


def test_gimbal_nudge_moves_disarmed_gimbals_from_the_drive_pose():
    c = ready()
    pose = c.pose_cmd()
    assert gimbal(c, "nudge", 0, 5) == ([], None)
    g1, g2, p1, p2, _ = s_fields(c.tick(0.0))
    assert (g1, g2) == pytest.approx((pose[0] + 5, pose[1]), abs=.01)   # moved, not held still
    assert (p1, p2) == (0, 0) and c.state == "idle"                      # props stay off
    assert c.pose_pulses()[0] == pytest.approx(DEFAULT_CONFIG["drive_pose_rear_us"] + 5 / .150)
    assert gimbal(c, "nudge", 1, -1) == ([], None)
    assert c.pose_pulses()[1] == pytest.approx(DEFAULT_CONFIG["drive_pose_front_us"] + 1 / .150)  # front servo runs backwards


def test_gimbal_nudge_limits():
    c = ready()
    assert gimbal(c, "nudge", 0, 6)[1] == "bad gimbal request"           # one step at most 5 deg
    assert gimbal(c, "nudge", 2, 1)[1] == "bad gimbal request"
    for _ in range(6):
        assert gimbal(c, "nudge", 0, 5)[1] is None
    assert gimbal(c, "nudge", 0, 1)[1].startswith("gimbal adjust stops at 30")
    assert c.gimbal_offset[0] == 30
    # front pose is 2427 us: two -5 steps reach 2494 us, a third would pass 2500 us
    assert gimbal(c, "nudge", 1, -5)[1] is None and gimbal(c, "nudge", 1, -5)[1] is None
    assert "500-2500" in gimbal(c, "nudge", 1, -5)[1]
    assert c.gimbal_offset[1] == -10
    c = Controller(dict(DEFAULT_CONFIG))
    assert gimbal(c, "nudge", 0, 1)[1] == "waiting for the Teensy's saved zeros"


def test_gimbal_nudge_while_armed_applies_live_and_survives_reconnect():
    c = ready()
    now = arm_fully(c)
    before = list(c.gimbal_cmd)
    gimbal(c, "nudge", 1, 2, now)
    c.on_phone({"t": "drive", "thr": 0, "steer": 0, "max": 20}, now)
    g1, g2, rear, front, _ = s_fields(c.tick(now))
    assert (g1, g2) == pytest.approx((before[0], before[1] + 2), abs=.01)
    assert c.state == "armed" and (rear, front) == (10, 10)
    c.reset()                                # phone reconnects
    c.on_line(ZEROS, now)
    c.on_line(telemetry(), now)
    assert c.gimbal_offset == [0, 2]
    arm_fully(c, now)
    assert c.gimbal_cmd == pytest.approx((before[0], before[1] + 2), abs=.01)


def test_gimbal_save_and_reset():
    c = ready()
    gimbal(c, "nudge", 0, 3)
    cmd = list(c.gimbal_cmd)
    expected_rear = round(DEFAULT_CONFIG["drive_pose_rear_us"] + 3 / .150, 3)
    assert gimbal(c, "save") == ([], None)
    assert c.poses_to_save == (expected_rear, DEFAULT_CONFIG["drive_pose_front_us"])
    assert c.config["drive_pose_rear_us"] == expected_rear and c.gimbal_offset == [0, 0]
    assert c.gimbal_cmd == pytest.approx(cmd, abs=.01)        # saving does not move anything
    gimbal(c, "nudge", 1, 4)
    gimbal(c, "reset")
    assert c.gimbal_offset == [0, 0] and c.gimbal_cmd == pytest.approx(cmd, abs=.01)


def test_save_drive_poses_keeps_the_rest_of_the_file(tmp_path):
    path = tmp_path / "rc_config.json"
    path.write_text('{"access_code": "123456", "drive_pose_rear_us": 1000}')
    save_drive_poses(1100.5, 2400.0, path)
    assert json.loads(path.read_text()) == {"access_code": "123456", "drive_pose_rear_us": 1100.5,
                                            "drive_pose_front_us": 2400.0}


def test_drive_log_records_from_arm_until_after_stop(tmp_path):
    c = ready()
    log = DriveLog(tmp_path)
    assert log.update(c, 0.0) is None and not list(tmp_path.iterdir())   # nothing while idle
    now = arm_fully(c, with_speed=True, mode="speed")
    assert log.update(c, now, wall_time=0) is None                       # armed: file opens
    t = now
    for _ in range(4):                       # drive forward
        t += .05
        drive_step(c, t, 1.0, 0.2, mode="speed", vmax=0.5)
        log.update(c, t)
    c.on_phone({"t": "stop"}, t)
    while True:
        t += .05
        c.on_line(telemetry(*c.gimbal_cmd), t)
        c.on_phone({"t": "drive", "thr": 0, "steer": 0, "max": 20}, t)
        c.tick(t)
        message = log.update(c, t)
        if message:
            break
    assert message.startswith("drive log saved") and t >= now + LOG_TAIL_S
    [path] = tmp_path.iterdir()
    assert path.name.endswith("_speed.csv")
    lines = path.read_text().splitlines()
    assert lines[0].startswith("# config: {") and '"speed_kd_n": 1.5' in lines[0]
    assert lines[1].split(",") == list(LOG_FIELDS)
    rows = [dict(zip(LOG_FIELDS, line.split(","))) for line in lines[2:]]
    assert rows[0]["state"] == "armed" and rows[0]["t"] == "0.0"
    driving = [r for r in rows if r["thr"] == "1.0"]
    assert len(driving) == 4 and all(float(r["rear_cmd"]) > 10 and r["speed"] == "0.2" for r in driving)
    assert rows[-1]["state"] == "idle" and rows[-1]["stop_reason"] == "operator STOP"


def test_speed_lines_from_old_and_new_firmware():
    old = parse_speed("E,0.250,0.10,0")
    assert old["speed"] == 0.25 and not old["still"] and old["prop_idle"] is None and old["acc_dev"] is None
    new = parse_speed("E,0.000,0.00,1,0.0042,0.31,1")
    assert new["still"] and new["prop_idle"] and new["acc_dev"] == 0.0042 and new["gyro_dev"] == 0.31
    for bad in ("E,1,2", "E,1,2,0,5", "T,1,2,0"):
        with pytest.raises(ValueError):
            parse_speed(bad)
    c = ready()                                    # the drive log records the new fields
    now = arm_fully(c)
    c.on_line("E,0.000,0.00,1,0.0042,0.31,1", now)
    row = dict(zip(LOG_FIELDS, c.log_row(now)))
    assert (row["still"], row["acc_dev"], row["gyro_dev"], row["prop_idle"]) == (1, 0.0042, 0.31, 1)


def test_bench_thrust_curve_file():
    curve = ThrustCurve.from_csv(HERE / DEFAULT_CONFIG["thrust_curve"])
    assert curve.max_pct >= DEFAULT_CONFIG["max_throttle_pct"]
    assert curve.thrust(0) == 0 and curve.thrust(5) < 1          # motor not spinning yet
    assert 5.0 < curve.thrust(21.4) < 6.5                          # bench plateau: 5.91 N
    assert 14.0 < curve.thrust(40.4) < 15.0                        # bench plateau: 14.48 N
    for pct in (8, 12.5, 20, 33, 40):
        assert curve.throttle(curve.thrust(pct)) == pytest.approx(pct, abs=1e-6)
    with pytest.raises(ValueError):
        ThrustCurve([(0, 0), (10, 2), (20, 1)])                    # must rise


def test_props_get_their_throttle_from_the_curve():
    curve = ThrustCurve.from_csv(HERE / DEFAULT_CONFIG["thrust_curve"])
    c = ready(curve=curve)
    now = arm_fully(c)
    c.on_phone({"t": "drive", "thr": 0, "steer": 0, "max": 30, "base": 10}, now)
    _, _, rear, front, _ = s_fields(c.tick(now))
    assert (rear, front) == (10.0, 10.0)
    c.on_phone({"t": "drive", "thr": 0.5, "steer": 0, "max": 30, "base": 10}, now)
    _, _, rear, front, _ = s_fields(c.tick(now))
    half_way_n = (curve.thrust(10) + curve.thrust(30)) / 2       # thrust mode: half stick = half the thrust
    assert rear == pytest.approx(curve.throttle(half_way_n), abs=.05) and front == 10.0
    assert c.cmd_n[0] == pytest.approx(half_way_n)
    with pytest.raises(ValueError):
        Controller({**DEFAULT_CONFIG, "max_throttle_pct": 90}, curve)   # past the bench data


def test_bad_numbers_from_phone_are_ignored():
    c = ready()
    c.on_phone({"t": "drive", "thr": "nan", "steer": math.inf, "max": None}, 0.0)
    assert (c.thr, c.steer) == (0.0, 0.0)


def test_websocket_handshake_and_frames():
    # Example key from RFC 6455 section 1.3
    assert ws_accept_key("dGhlIHNhbXBsZSBub25jZQ==") == "s3pPLMBiTxaQ9kYGzzhZRbK+xOo="

    def masked(opcode, payload, fin=True):
        mask = b"\x01\x02\x03\x04"
        body = bytes(c ^ mask[i % 4] for i, c in enumerate(payload))
        return bytes([(0x80 if fin else 0) | opcode, 0x80 | len(payload)]) + mask + body

    async def run():
        reader = asyncio.StreamReader()
        reader.feed_data(masked(1, b'{"t":', fin=False) + masked(9, b"hi") + masked(0, b'"stop"}'))
        reader.feed_eof()
        ws = WsReader(reader)
        assert await ws.read() == (9, b"hi")
        assert await ws.read() == (1, b'{"t":"stop"}')
    asyncio.run(run())
    assert ws_frame(1, b"ok") == b"\x81\x02ok"


# ---------------- speed mode ----------------

def test_speed_mode_needs_an_estimate_to_arm_and_asks_for_one():
    c = ready()
    c.on_phone({"t": "drive", "thr": 0, "steer": 0, "max": 20, "mode": "speed"}, 0.0)
    assert c.on_phone({"t": "arm"}, 0.0)[1].startswith("no speed estimate")
    asks = 0
    for t in (0.0, .05, 1.0, 2.0, 3.0, 4.0):
        c.on_line(telemetry(), t)            # Teensy alive, but no E lines (old firmware)
        asks += c.tick(t).count("e 1")
    assert asks == 3                         # asks once a second, then gives up
    c.on_line(speed_line(still=True), 4.0)
    c.on_line(telemetry(), 4.0)
    c.on_phone({"t": "drive", "thr": 0, "steer": 0, "max": 20, "mode": "speed"}, 4.0)
    assert c.on_phone({"t": "arm"}, 4.0)[1] is None


def test_speed_mode_pushes_then_brakes_with_the_other_prop_then_idles():
    c = ready()
    now = arm_fully(c, with_speed=True, mode="speed")
    rear, front = drive_step(c, now + .05, 1.0, 0.0, mode="speed", vmax=0.5)
    assert rear > 15 and front == 10         # asks for 0.5 m/s: forward prop above idle
    rear, front = drive_step(c, now + .10, 0.0, 0.8)
    assert rear == 10 and front == 20        # let go at 0.8 m/s: brake hard (capped by max)
    assert c.braking
    rear, front = drive_step(c, now + .15, 0.0, 0.1)
    assert rear == 10 and 10 < front < 20    # slower: brake less
    rear, front = drive_step(c, now + .20, 0.0, 0.05)
    assert (rear, front) == (10, 10)         # stopped: both props back to idle
    rear, front = drive_step(c, now + .25, 0.0, 0.3)
    assert (rear, front) == (10, 10)         # estimate drifting afterwards does not restart braking


def settle_accel(c, t, thr, v, a, **drive):
    """Several steps at a steady accel so the D term's smoothing catches up. Returns (time, rear, front)."""
    for _ in range(20):
        t += .05
        rear, front = drive_step(c, t, thr, v, a, **drive)
    return t, rear, front


def test_pushing_prop_gets_p_other_prop_gets_d():
    cfg = DEFAULT_CONFIG
    c = ready(speed_ki_n=0.0)
    now = arm_fully(c, with_speed=True, mode="speed")
    # forward, too slow, speeding up at 0.5 m/s^2: rear (forward) = FF + P, front = D (in N, then %)
    t, rear, front = settle_accel(c, now, 1.0, 0.1, 0.5, mode="speed", vmax=0.5)
    assert rear == pytest.approx(10 + (cfg["speed_kff_n"] * .5 + cfg["speed_kp_n"] * .4) / N_PER_PCT, abs=.1)
    assert front == pytest.approx(10 + cfg["speed_kd_n"] * .5 / N_PER_PCT, abs=.1)
    # slowing down while driving forward: D only ever pushes back, never pulls
    t, rear, front = settle_accel(c, t, 1.0, 0.1, -0.5, mode="speed", vmax=0.5)
    assert front == pytest.approx(10, abs=.1)
    # too fast: P side reversed onto the back prop, rear at idle
    t, rear, front = settle_accel(c, t, 1.0, 0.8, 0.0, mode="speed", vmax=0.5)
    reversed_n = cfg["speed_kp_n"] * .3 - cfg["speed_kff_n"] * .5
    assert rear == 10 and front == pytest.approx(10 + reversed_n / N_PER_PCT, abs=.1)


def test_backward_driving_mirrors_the_props():
    cfg = DEFAULT_CONFIG
    c = ready(speed_ki_n=0.0)
    now = arm_fully(c, with_speed=True, mode="speed")
    # backward, speeding up backward (accel -0.5): front pushes (P), rear damps (D)
    _, rear, front = settle_accel(c, now, -1.0, -0.1, -0.5, mode="speed", vmax=0.5)
    assert front == pytest.approx(10 + (cfg["speed_kff_n"] * .5 + cfg["speed_kp_n"] * .4) / N_PER_PCT, abs=.1)
    assert rear == pytest.approx(10 + cfg["speed_kd_n"] * .5 / N_PER_PCT, abs=.1)


def test_braking_damps_with_the_other_prop_and_ends_early():
    cfg = DEFAULT_CONFIG
    c = ready()
    now = arm_fully(c, with_speed=True, mode="speed")
    t, _, _ = settle_accel(c, now, 1.0, 0.5, 0.0, mode="speed", vmax=0.5)
    # let go at 0.5 m/s, decelerating at 0.5 m/s^2: front brakes (P on speed), rear eases off (D)
    for _ in range(10):
        t += .05
        rear, front = drive_step(c, t, 0.0, 0.5, -0.5)
    assert c.braking
    assert front == pytest.approx(10 + cfg["brake_kp_n"] * .5 / N_PER_PCT, abs=.1)
    assert rear == pytest.approx(10 + cfg["speed_kd_n"] * .5 / N_PER_PCT, abs=.3)
    # still at 0.15 m/s but slowing fast: the speed 0.4 s ahead is ~0, so braking ends now
    t, rear, front = t + .05, *drive_step(c, t + .05, 0.0, 0.15, -0.5)
    assert (rear, front) == (10, 10) and not c.braking


def test_braking_gives_up_after_brake_max_s():
    c = ready()
    now = arm_fully(c, with_speed=True, mode="speed")
    drive_step(c, now + .05, 1.0, 0.0, vmax=0.5)
    t = now + .1
    while t < now + .1 + DEFAULT_CONFIG["brake_max_s"] - .05:
        assert drive_step(c, t, 0.0, 0.6)[1] > 10
        t += .05
    t += .1
    assert drive_step(c, t, 0.0, 0.6) == (10, 10)


def test_speed_reading_backwards_stops():
    c = ready()
    now = arm_fully(c, with_speed=True, mode="speed")
    t = now
    for _ in range(20):                      # pushing forward, IMU says speeding up backwards
        t += .05
        drive_step(c, t, 1.0, -0.1 * (t - now), a=-1.0, vmax=0.5)
        if c.state == "idle":
            break
    assert c.state == "idle" and c.last_stop_reason.startswith("speed reads backwards")


def test_stale_speed_estimate_stops_in_speed_mode():
    c = ready()
    now = arm_fully(c, with_speed=True, mode="speed")
    g1, g2 = c.gimbal_cmd
    c.on_line(telemetry(g1, g2, armed=True), now + .4)
    c.on_phone({"t": "drive", "thr": 0, "steer": 0, "max": 20}, now + .4)
    assert c.tick(now + .4)[0] == "x" and c.last_stop_reason == "speed estimate lost"


def test_speed_sign_follows_swap_and_flip_and_mode_is_locked_while_armed():
    c = ready()
    c.on_line(speed_line(0.4, 1.0), 0.0)
    assert c.speed_now(0.0)["speed"] == 0.4
    c.on_phone({"t": "drive", "thr": 0, "steer": 0, "max": 20, "swap": True}, 0.0)
    assert c.speed_now(0.0)["speed"] == -0.4
    c.on_phone({"t": "drive", "thr": 0, "steer": 0, "max": 20, "swap": True, "sflip": True}, 0.0)
    assert c.speed_now(0.0)["speed"] == 0.4
    c = ready()
    now = arm_fully(c, with_speed=True, mode="speed")
    c.on_phone({"t": "drive", "thr": 0, "steer": 0, "max": 20, "mode": "thrust"}, now)
    assert c.mode == "speed"


def test_speed_mode_will_not_arm_on_a_stuck_estimate():
    c = ready()
    c.on_phone({"t": "drive", "thr": 0, "steer": 0, "max": 20, "mode": "speed"}, 0.0)
    c.on_line(speed_line(20.0), 0.0)
    assert c.on_phone({"t": "arm"}, 0.0)[1].startswith("speed estimate not at 0")
    c.on_line(speed_line(0.0, still=True), 0.0)
    assert c.on_phone({"t": "arm"}, 0.0)[1] is None
