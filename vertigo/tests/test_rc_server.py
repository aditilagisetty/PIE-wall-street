import asyncio
import math

import pytest

from pi_bridge.rc_server import (ARM_HOLD_S, DEFAULT_CONFIG, Controller, firmware_deg_for_pulse,
                                 WsReader, ws_accept_key, ws_frame)

ZEROS = "# zero: 10.0 -20.0 1.5 -0.5 0.0 0.0"


def telemetry(g1=0.0, g2=0.0, armed=False, steer=0.0):
    return f"T,1000,{g1},{g2},0.0,0.0,{1 if armed else 0},{steer},0,0,1.0,0.5,0.0,0.01,0.02,1.0,0.0"


def ready(now=0.0, **config):
    c = Controller({**DEFAULT_CONFIG, **config})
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


def test_full_arm_sequence_then_one_motor_per_direction():
    c = ready()
    now = arm_fully(c)
    expected = [firmware_deg_for_pulse(DEFAULT_CONFIG["drive_pose_rear_us"], 10.0, 1),
                firmware_deg_for_pulse(DEFAULT_CONFIG["drive_pose_front_us"], -20.0, -1)]
    assert c.gimbal_cmd == pytest.approx(expected)
    c.on_phone({"t": "drive", "thr": 0.5, "steer": 0, "max": 20}, now)
    _, _, rear, front, _ = s_fields(c.tick(now))
    assert (rear, front) == (10.0, 0.0)      # forward motor is rear by default
    c.on_phone({"t": "drive", "thr": -1, "steer": 0, "max": 20}, now)
    _, _, rear, front, _ = s_fields(c.tick(now))
    assert (rear, front) == (0.0, 20.0)
    c.on_phone({"t": "drive", "thr": 1, "steer": 0, "max": 20, "swap": True}, now)
    _, _, rear, front, _ = s_fields(c.tick(now))
    assert (rear, front) == (20.0, 0.0)      # swap is ignored while armed


def test_swap_applies_while_idle():
    c = ready()
    now = arm_fully(c, swap=True)
    c.on_phone({"t": "drive", "thr": 1, "steer": 0, "max": 20, "swap": True}, now)
    _, _, rear, front, _ = s_fields(c.tick(now))
    assert (rear, front) == (0.0, 20.0)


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


def test_speed_mode_pushes_then_brakes_with_the_other_prop_then_cuts():
    c = ready()
    now = arm_fully(c, with_speed=True, mode="speed")
    rear, front = drive_step(c, now + .05, 1.0, 0.0, mode="speed", vmax=0.5)
    assert rear > 5 and front == 0           # asks for 0.5 m/s: forward prop pushes
    rear, front = drive_step(c, now + .10, 0.0, 0.6)
    assert rear == 0 and front == 20         # let go at 0.6 m/s: brake hard (capped by max)
    assert c.braking
    rear, front = drive_step(c, now + .15, 0.0, 0.1)
    assert rear == 0 and 0 < front < 20      # slower: brake less
    rear, front = drive_step(c, now + .20, 0.0, 0.05)
    assert (rear, front) == (0, 0)           # stopped: props off
    rear, front = drive_step(c, now + .25, 0.0, 0.3)
    assert (rear, front) == (0, 0)           # estimate drifting afterwards does not restart braking


def test_braking_gives_up_after_brake_max_s():
    c = ready()
    now = arm_fully(c, with_speed=True, mode="speed")
    drive_step(c, now + .05, 1.0, 0.0, vmax=0.5)
    t = now + .1
    while t < now + .1 + DEFAULT_CONFIG["brake_max_s"] - .05:
        assert drive_step(c, t, 0.0, 0.6)[1] > 0
        t += .05
    t += .1
    assert drive_step(c, t, 0.0, 0.6) == (0, 0)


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
