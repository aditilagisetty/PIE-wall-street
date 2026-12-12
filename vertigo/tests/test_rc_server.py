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


def arm_fully(c, now=0.0):
    """Walk the arm sequence with a cooperating Teensy; returns the time at ARMED."""
    lines, error = c.on_phone({"t": "arm"}, now)
    assert error is None and c.state == "posing"
    g1, g2 = c.gimbal_cmd
    now += .05
    c.on_line(telemetry(g1, g2), now)
    c.on_phone({"t": "drive", "thr": 0, "steer": 0, "max": 20}, now)
    assert "a" in c.tick(now) and c.state == "arming"
    now += .05
    c.on_line(telemetry(g1, g2, armed=True), now)
    c.on_phone({"t": "drive", "thr": 0, "steer": 0, "max": 20}, now)
    c.tick(now)
    assert c.state == "hold"
    now += ARM_HOLD_S + .01
    c.on_line(telemetry(g1, g2, armed=True), now)
    c.on_phone({"t": "drive", "thr": 0, "steer": 0, "max": 20}, now)
    c.tick(now)
    assert c.state == "armed"
    return now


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
