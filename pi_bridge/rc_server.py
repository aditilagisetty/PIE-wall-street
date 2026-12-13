"""
RC controller: runs on the Raspberry Pi Zero 2 W next to pi_bridge.py.

Serves the phone controller page (rc_web/) on port 8080 and relays its stick
commands to the Teensy through pi_bridge's loopback TCP port, the same path
the laptop dashboards use:

    phone browser --Wi-Fi/WebSocket--> rc_server.py --TCP 127.0.0.1:8765-->
    pi_bridge.py --UART--> Teensy

Python standard library only (no pip installs on the Pi).

Driving (floor only):
    - Both gimbals hold their saved drive poses; the props face opposite ways.
      The phone can tilt each gimbal up to gimbal_adjust_max_deg away from its
      pose (armed or not) and save the result as the new drive pose.
    - Once armed, both props spin at the idle throttle (the phone's "Idle"
      slider), so their pushes cancel and neither prop starts and stops while
      driving. Left stick up = forward: the forward motor spins faster than idle,
      up to "Max throttle". Stick down = backward: the other motor spins faster.
    - Everything is worked out in newtons of thrust per prop and turned into
      throttle % through the bench thrust curve (thrust_curve.csv).
    - Speed mode: the stick asks for a speed. The Teensy estimates forward speed
      from its IMU ("e 1" -> E lines). The prop pushing toward the target speed
      gets the P term (plus feedforward and I); the other prop gets the D term,
      pushing back against the car's acceleration. Letting go brakes: the other
      prop pushes against the motion (P on speed) while the pushing prop damps
      the deceleration (D), until the speed predicted brake_predict_s ahead
      reaches 0; then both props go back to idle. Thrust mode: the stick sets
      the thrust directly.
    - Right stick = steering (front-wheel servos, Ackermann done on the Teensy).

Safety:
    - ESCs stay disarmed until the phone presses ARM. Arming moves the gimbals
      to the drive poses, sends "a", then holds 0 throttle for 3 s.
    - Phone silent for phone_timeout_s (page closed, phone locked, Wi-Fi gone)
      -> STOP. STOP always disarms; driving again needs a new ARM.
    - Teensy telemetry stale, or the Teensy reports disarmed while we think we
      are armed -> STOP.
    - Only one phone at a time. A phone needs the access code.
    - The bridge sends STOP when we disconnect, and the Teensy stops the
      props on its own after 0.5 s without commands.

Run:  python3 rc_server.py      (or the rc_server.service systemd unit)
"""

import asyncio
import base64
import csv
import hashlib
import json
import math
import secrets
import socket
import struct
import time
from pathlib import Path
from urllib.parse import parse_qs, urlsplit

HERE = Path(__file__).resolve().parent
WEB_DIR = HERE / "rc_web"
CONFIG_PATH = HERE / "rc_config.json"
LOG_DIR = HERE / "drive_logs"

DEFAULT_CONFIG = {
    "http_port": 8080,
    "bridge_port": 8765,
    "access_code": "",               # made on first start if empty
    # Saved floor-drive gimbal poses, servo pulse in microseconds
    # (same numbers as vertigo/drive_poses.json).
    "drive_pose_rear_us": 1047.486,
    "drive_pose_front_us": 2427.374,
    "forward_motor": "rear",         # which prop pushes the car forward: "rear" or "front"
    "max_throttle_pct": 40.0,        # hard cap; the phone's slider cannot go above it
    "idle_pct": 10.0,                # both props spin at this while armed (phone's starting value)
    "phone_timeout_s": 0.4,
    # Speed mode: the throttle stick asks for a speed, the Pi sets the thrust from
    # the Teensy's IMU speed estimate, and letting go brakes with the other prop.
    "gimbal_adjust_max_deg": 30.0,   # the phone can tilt each gimbal this far from its drive pose
    "speed_max_mps": 1.0,            # hard cap for the phone's max-speed slider
    # Thrust per prop is in newtons, turned into throttle % through thrust_curve.csv
    # (bench data, make_thrust_curve.py). Gains from the 2026-12-13 drive logs: the
    # car reacts ~0.5 s after a throttle change, 1 N of net thrust = ~0.16 m/s^2,
    # and holding 0.3-0.6 m/s takes only ~0.5 N.
    "thrust_curve": "thrust_curve.csv",
    "speed_kff_n": 0.75,             # pushing prop: N per m/s asked for (pushes against drag)
    "speed_kp_n": 6.5,               # pushing prop: N per m/s of speed error
    "speed_ki_n": 0.75,              # pushing prop: N per (m/s x s) of speed error
    "speed_kd_n": 1.5,               # other prop: N per m/s^2 of acceleration (driving and braking)
    "brake_kp_n": 7.5,               # brake prop: N per m/s while stopping
    "brake_min_n": 1.0,              # least brake thrust while stopping
    "brake_predict_s": 0.4,          # stop braking when the speed this far ahead (speed + accel x this) is 0
    "brake_max_s": 3.0,              # stop braking after this long, whatever the estimate says
    "stop_speed_mps": 0.08,          # slower than this counts as stopped
}

SEND_PERIOD_S = 0.05                 # 20 Hz to the Teensy (its watchdog is 0.5 s)
STATUS_PERIOD_S = 0.1                # 10 Hz to the phone
GIMBAL_DIR = (1, -1)                 # rear, front: same as the firmware and drive panel
GIMBAL_DEG_PER_US = 0.150            # goBILDA 300 deg over 500-2500 us
ARM_HOLD_S = 3.0
POSE_TOL_DEG = 3.0
POSE_TIMEOUT_S = 4.0
ARM_CONFIRM_TIMEOUT_S = 1.5
TELEMETRY_STALE_S = 0.5
PHONE_DROP_S = 5.0                   # close a silent phone socket so a new phone can connect
DEFAULT_STEER_LIMIT_DEG = 25.0       # until the Teensy reports its own limit
TRIM_STEP_LIMIT_DEG = 2.0
GIMBAL_STEP_LIMIT_DEG = 5.0          # biggest single gimbal nudge from the phone
SPEED_STALE_S = 0.3                  # speed mode stops if the estimate is older than this
SPEED_REQUEST_S = 1.0                # ask the Teensy for speed reports this often until they come
SPEED_REQUEST_TRIES = 3              # then give up (old firmware)
SIGN_CHECK_N = 3.0                   # pushing this much harder than the other prop (N) ...
SIGN_CHECK_ACCEL = 0.5               # ... while the IMU says we speed up the other way (m/s^2) ...
SIGN_CHECK_S = 0.5                   # ... for this long = the speed sign is backwards -> STOP
ACCEL_FILTER_S = 0.15                # smoothing of the IMU acceleration for the D term
WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
LOG_TAIL_S = 2.0                     # keep recording this long after a STOP (coasting)
LOG_FLUSH_S = 1.0
LOG_KEEP = 100                       # newest drive logs kept on the Pi
LOG_FIELDS = ("t", "state", "mode", "thr", "vmax", "vdes", "speed", "accel", "accel_f", "still", "acc_dev", "gyro_dev",
              "prop_idle", "net_n", "i_term",
              "braking", "idle", "max", "rear_n", "front_n", "rear_cmd", "front_cmd", "rear_esc", "front_esc",
              "gimbal_rear", "gimbal_front", "steer_cmd", "pitch", "roll", "yaw", "ax", "ay", "az",
              "stop_reason")
LOG_CONFIG_KEYS = ("forward_motor", "max_throttle_pct", "thrust_curve", "speed_max_mps", "speed_kff_n",
                   "speed_kp_n", "speed_ki_n", "speed_kd_n", "brake_kp_n", "brake_min_n", "brake_predict_s",
                   "brake_max_s", "stop_speed_mps",
                   "drive_pose_rear_us", "drive_pose_front_us")


def load_config(path=CONFIG_PATH):
    config = dict(DEFAULT_CONFIG)
    if path.exists():
        config.update(json.loads(path.read_text()))
    changed = not path.exists()
    if not str(config.get("access_code", "")).strip():
        config["access_code"] = f"{secrets.randbelow(1_000_000):06d}"
        changed = True
    if changed:
        write_json(path, config)
    if config["forward_motor"] not in ("rear", "front"):
        raise ValueError('forward_motor must be "rear" or "front"')
    if not 0 < float(config["max_throttle_pct"]) <= 100:
        raise ValueError("max_throttle_pct must be in (0, 100]")
    if not 0 <= float(config["idle_pct"]) <= float(config["max_throttle_pct"]):
        raise ValueError("idle_pct must be in [0, max_throttle_pct]")
    if not 0 < float(config["speed_max_mps"]) <= 5:
        raise ValueError("speed_max_mps must be in (0, 5]")
    if not 0 <= float(config["gimbal_adjust_max_deg"]) <= 90:
        raise ValueError("gimbal_adjust_max_deg must be in [0, 90]")
    return config


def write_json(path, data):
    temp = path.with_suffix(".json.tmp")
    temp.write_text(json.dumps(data, indent=2) + "\n")
    temp.replace(path)


def save_drive_poses(rear_us, front_us, path=CONFIG_PATH):
    """Write new drive poses into rc_config.json, keeping everything else in the file as it is."""
    data = json.loads(path.read_text()) if path.exists() else {}
    data["drive_pose_rear_us"] = rear_us
    data["drive_pose_front_us"] = front_us
    write_json(path, data)


class ThrustCurve:
    """Static thrust of one prop vs throttle %, from thrust_curve.csv (linear between points)."""

    def __init__(self, points):
        points = [(float(p), float(n)) for p, n in points]
        if len(points) < 2 or points[0] != (0.0, 0.0):
            raise ValueError("thrust curve must start at 0 %, 0 N and have at least two points")
        for (p0, n0), (p1, n1) in zip(points, points[1:]):
            if not (math.isfinite(p1) and math.isfinite(n1) and p1 > p0 and n1 > n0):
                raise ValueError("thrust curve must rise in both throttle and thrust")
        self.pct, self.n = zip(*points)

    @classmethod
    def from_csv(cls, path):
        with open(path, newline="") as f:
            rows = csv.DictReader(line for line in f if not line.startswith("#"))
            return cls((row["throttle_pct"], row["thrust_n"]) for row in rows)

    @property
    def max_pct(self):
        return self.pct[-1]

    @staticmethod
    def _interp(x, xs, ys):
        if x <= xs[0]:
            return ys[0]
        if x >= xs[-1]:
            return ys[-1]
        hi = next(i for i, v in enumerate(xs) if v >= x)
        x0, x1, y0, y1 = xs[hi - 1], xs[hi], ys[hi - 1], ys[hi]
        return y0 + (y1 - y0) * (x - x0) / (x1 - x0)

    def thrust(self, pct):
        """Throttle % -> N (held at the ends of the curve)."""
        return self._interp(pct, self.pct, self.n)

    def throttle(self, newtons):
        """N -> throttle % (held at the ends of the curve)."""
        return self._interp(newtons, self.n, self.pct)


def firmware_deg_for_pulse(pulse_us, firmware_zero_deg, direction):
    """Servo pulse -> the gimbal angle to put in an "s" command (vertigo.wall_tracking)."""
    if not math.isfinite(pulse_us) or not 500 <= pulse_us <= 2500:
        raise ValueError("drive pose pulse outside 500-2500 us")
    return ((pulse_us - 1500) * GIMBAL_DEG_PER_US - firmware_zero_deg) / direction


def parse_telemetry(line):
    """T,time,g1,g2,p1%,p2%,armed,steer,ax2_1,ax2_2,pitch,roll,yaw,ax,ay,az[,rate]"""
    parts = line.strip().split(",")
    if len(parts) < 16 or parts[0] != "T":
        raise ValueError("not a telemetry line")
    f = [float(x) for x in parts[1:]]
    return {
        "gimbal": [f[1], f[2]],
        "esc_pct": [f[3], f[4]],
        "armed": parts[6] == "1",
        "steer": f[6],
        "pitch": f[9], "roll": f[10], "yaw": f[11],
        "accel": [f[12], f[13], f[14]],
    }


def parse_speed(line):
    """E,speed m/s,accel m/s^2,still[,acc_dev g,gyro_dev deg/s,idle] (sent by the Teensy after "e 1").

    Newer firmware adds the stillness measures it uses (vibration filtered when
    the props idle) and whether it counts the props as idling; older firmware
    sends only the first four fields, and those three are then None."""
    parts = line.strip().split(",")
    if len(parts) not in (4, 7) or parts[0] != "E":
        raise ValueError("not a speed line")
    speed, accel = float(parts[1]), float(parts[2])
    if not (math.isfinite(speed) and math.isfinite(accel)):
        raise ValueError("no speed estimate")
    est = {"speed": speed, "accel": accel, "still": parts[3].strip() == "1",
           "acc_dev": None, "gyro_dev": None, "prop_idle": None}
    if len(parts) == 7:
        est["acc_dev"], est["gyro_dev"] = finite(parts[4], None), finite(parts[5], None)
        est["prop_idle"] = parts[6].strip() == "1"
    return est


def finite(value, default=0.0):
    try:
        value = float(value)
    except (TypeError, ValueError):
        return default
    return value if math.isfinite(value) else default


class Controller:
    """All driving and safety decisions; no sockets, so it can be tested."""

    def __init__(self, config, curve=None):
        self.config = config
        self.curve = curve or ThrustCurve.from_csv(HERE / config["thrust_curve"])
        self.cap_pct = float(config["max_throttle_pct"])
        if self.cap_pct > self.curve.max_pct:
            raise ValueError(f"max_throttle_pct {self.cap_pct:g} is past the end of the thrust curve "
                             f"({self.curve.max_pct:g} %)")
        self.timeout_s = float(config["phone_timeout_s"])
        # The phone's gimbal adjustments, firmware degrees on top of the drive poses.
        # Kept when the phone reconnects (it disconnects whenever the screen locks).
        self.gimbal_offset = [0.0, 0.0]
        self.poses_to_save = None            # (rear us, front us) for the server to write to rc_config.json
        self.reset()

    def reset(self):
        self.state = "idle"                  # idle, posing, arming, hold, armed
        self.state_since = 0.0
        self.zeros = None                    # firmware zeros: g1 g2 steer1 steer2 ...
        self.steer_limit = DEFAULT_STEER_LIMIT_DEG
        self.telemetry = None
        self.telemetry_at = None
        self.gimbal_cmd = None               # what we keep sending for the gimbals
        self.posed = False                   # gimbal_cmd follows the drive poses (after ARM or a gimbal adjust)
        self.last_phone = None
        self.thr = 0.0                       # -1..1, + = forward
        self.steer = 0.0                     # -1..1, + = right
        self.max_pct = min(15.0, self.cap_pct)
        self.base_pct = min(float(self.config["idle_pct"]), self.cap_pct)   # both props, while armed
        self.swap = False
        self.cmd_pct = [0.0, 0.0]            # rear, front throttle % sent
        self.cmd_n = [0.0, 0.0]              # rear, front thrust asked for (N)
        self.cmd_net_n = 0.0                 # forward prop minus back prop, N above idle (for the drive log)
        self.cmd_steer_deg = 0.0
        self.last_stop_reason = ""
        # speed mode
        self.speed_cap = float(self.config["speed_max_mps"])
        self.mode = "thrust"                 # "speed" or "thrust"; the phone picks, only while idle
        self.vmax = min(0.5, self.speed_cap) # phone's max-speed slider, m/s
        self.speed_flip = False              # phone setting: IMU forward is our back
        self.speed = None                    # latest E line
        self.speed_at = None
        self.speed_requested_at = None
        self.speed_requests = 0
        self.reset_speed_loop()

    def reset_speed_loop(self):
        self.vdes = 0.0
        self.i_term = 0.0
        self.brake_start = None
        self.brake_dir = 0
        self.brake_done = True               # nothing to stop: we start at rest
        self.braking = False
        self.sign_bad_since = None
        self.last_speed_tick = None
        self.accel_f = 0.0                   # smoothed IMU acceleration (driver frame) for the D term
        self.drive_dir = 0                   # +1 / -1 while the stick asks for a speed

    # ----- inputs -----
    def on_line(self, line, now):
        """A line from the bridge. Returns a message for the phone log, or None."""
        if line.startswith("T,"):
            try:
                self.telemetry = parse_telemetry(line)
            except ValueError:
                return None
            self.telemetry_at = now
            if self.gimbal_cmd is None:
                self.gimbal_cmd = list(self.telemetry["gimbal"])   # hold still until ARM
            return None
        if line.startswith("E,"):
            try:
                self.speed = parse_speed(line)
            except ValueError:
                return None
            self.speed_at = now
            self.speed_requests = 0
            return None
        if line.startswith("# speed reports"):
            return None
        if line.startswith("# zero:"):
            try:
                values = [float(x) for x in line.split(":", 1)[1].split()]
            except ValueError:
                return line
            if len(values) >= 4 and all(math.isfinite(v) for v in values):
                self.zeros = values
            return None
        if line.startswith("# steering limit:"):
            limit = finite(line.split(":", 1)[1], 0.0)
            if 0 < limit <= 60:
                self.steer_limit = limit
            return None
        return line if line.startswith("#") else None

    def on_phone(self, msg, now):
        """A message from the phone. Returns (lines for the Teensy, error text or None)."""
        kind = msg.get("t")
        if kind == "drive":
            self.last_phone = now
            self.thr = max(-1.0, min(1.0, finite(msg.get("thr"))))
            self.steer = max(-1.0, min(1.0, finite(msg.get("steer"))))
            self.max_pct = max(0.0, min(self.cap_pct, finite(msg.get("max"), self.max_pct)))
            self.base_pct = max(0.0, min(self.cap_pct, finite(msg.get("base"), self.base_pct)))
            self.vmax = max(0.0, min(self.speed_cap, finite(msg.get("vmax"), self.vmax)))
            if self.state == "idle":         # never change how the stick works mid-drive
                self.swap = bool(msg.get("swap"))
                self.speed_flip = bool(msg.get("sflip"))
                self.mode = "speed" if msg.get("mode") == "speed" else "thrust"
            return [], None
        if kind == "stop":
            return self.stop("operator STOP"), None
        if kind == "arm":
            return self.arm(now)
        if kind == "trim":
            return self.trim(msg)
        if kind == "gimbal":
            return self.gimbal(msg)
        return [], None

    # ----- actions -----
    def stop(self, reason):
        if self.state != "idle":
            self.last_stop_reason = reason
        self.state = "idle"
        self.cmd_pct = [0.0, 0.0]
        return ["x"]

    def arm(self, now):
        if self.state != "idle":
            return [], "already arming or armed"
        error = self.not_ready(now)
        if error:
            return [], error
        if abs(self.thr) > 0.02:
            return [], "let go of the throttle stick first"
        if self.mode == "speed":
            est = self.speed_now(now)
            if est is None:
                return [], "no speed estimate from the Teensy (flash the new firmware, or use Thrust mode)"
            if abs(est["speed"]) > float(self.config["stop_speed_mps"]):
                return [], (f"speed estimate not at 0 ({est['speed']:+.2f} m/s): "
                            "leave the car still for a second and try again")
        self.reset_speed_loop()
        try:
            self.gimbal_cmd = self.pose_cmd()
        except (TypeError, ValueError) as error:
            return [], f"drive pose: {error}"
        self.posed = True
        self.state, self.state_since = "posing", now
        self.last_stop_reason = ""
        return [], None

    def trim(self, msg):
        if self.state != "idle" or (self.telemetry and self.telemetry["armed"]):
            return [], "STOP before trimming the steering"
        if self.zeros is None:
            return [], "waiting for the Teensy's saved zeros"
        wheel = msg.get("wheel")
        delta = finite(msg.get("delta"))
        if wheel not in (0, 1) or not 0 < abs(delta) <= TRIM_STEP_LIMIT_DEG:
            return [], "bad trim request"
        new = self.zeros[2 + wheel] + delta
        return [f"z {3 + wheel} {new:.1f}"], None

    def pose_pulses(self, offset=None):
        """Servo pulses (rear, front) for the drive poses plus the gimbal adjustments."""
        offset = self.gimbal_offset if offset is None else offset
        poses = (self.config["drive_pose_rear_us"], self.config["drive_pose_front_us"])
        pulses = [float(p) + o * d / GIMBAL_DEG_PER_US for p, o, d in zip(poses, offset, GIMBAL_DIR)]
        if not all(math.isfinite(p) and 500 <= p <= 2500 for p in pulses):
            raise ValueError("drive pose pulse outside 500-2500 us")
        return pulses

    def pose_cmd(self, offset=None):
        """Gimbal angles for an "s" command: the drive poses plus the gimbal adjustments."""
        return [firmware_deg_for_pulse(p, z, d)
                for p, z, d in zip(self.pose_pulses(offset), self.zeros[:2], GIMBAL_DIR)]

    def gimbal(self, msg):
        """Phone gimbal adjust: nudge one gimbal, go back to the saved poses, or save.

        Works armed or disarmed; the gimbals move to the drive poses (plus the
        adjustments) right away.
        """
        if self.zeros is None:
            return [], "waiting for the Teensy's saved zeros"
        action = msg.get("action")
        offset = list(self.gimbal_offset)
        if action == "nudge":
            which = msg.get("which")
            delta = finite(msg.get("delta"))
            if which not in (0, 1) or not 0 < abs(delta) <= GIMBAL_STEP_LIMIT_DEG:
                return [], "bad gimbal request"
            limit = float(self.config["gimbal_adjust_max_deg"])
            offset[which] = round(offset[which] + delta, 2)
            if abs(offset[which]) > limit + 1e-6:
                return [], f"gimbal adjust stops at {limit:g} deg from the saved drive pose"
        elif action == "reset":
            offset = [0.0, 0.0]
        elif action == "save":
            pass
        else:
            return [], "bad gimbal request"
        try:
            cmd = self.pose_cmd(offset)
            pulses = self.pose_pulses(offset)
        except (TypeError, ValueError) as error:
            return [], f"drive pose: {error}"
        if action == "save":
            pulses = [round(p, 3) for p in pulses]
            self.config["drive_pose_rear_us"], self.config["drive_pose_front_us"] = pulses
            self.poses_to_save = tuple(pulses)
            offset = [0.0, 0.0]
            cmd = self.pose_cmd(offset)
        self.gimbal_offset = offset
        self.gimbal_cmd = cmd
        self.posed = True
        return [], None

    def not_ready(self, now):
        if self.telemetry is None or now - self.telemetry_at > TELEMETRY_STALE_S:
            return "no telemetry from the Teensy"
        if self.zeros is None:
            return "waiting for the Teensy's saved zeros"
        if self.last_phone is None or now - self.last_phone > self.timeout_s:
            return "phone signal lost"
        return None

    def speed_now(self, now):
        """Speed estimate in the driver's frame (+ = forward), or None if stale."""
        if self.speed is None or now - self.speed_at > SPEED_STALE_S:
            return None
        sign = (-1 if self.swap else 1) * (-1 if self.speed_flip else 1)
        return {**self.speed, "speed": sign * self.speed["speed"], "accel": sign * self.speed["accel"]}

    def push_range(self):
        """How much thrust (N) the pushing prop may add above idle: up to the phone's Max throttle."""
        return max(0.0, self.curve.thrust(self.max_pct) - self.curve.thrust(self.base_pct))

    def speed_thrusts(self, now):
        """Speed mode: the stick asks for a speed.

        Returns (forward prop N, back prop N, stop reason), both N above idle.
        Driving toward a target: the prop pushing that way gets the P term (plus
        feedforward and I); the other prop gets the D term, pushing back in
        proportion to the acceleration toward the target. Braking: the prop
        against the motion gets P on the speed; the other prop gets D, easing
        off the deceleration so the car does not roll back.
        """
        c = self.config
        dt = SEND_PERIOD_S if self.last_speed_tick is None else min(0.2, max(0.0, now - self.last_speed_tick))
        self.last_speed_tick = now
        est = self.speed_now(now)
        if est is None:
            return 0.0, 0.0, "speed estimate lost"
        v, a = est["speed"], est["accel"]
        if abs(v) > 1.5 * self.speed_cap + 0.5:
            return 0.0, 0.0, f"speed estimate out of range ({v:+.1f} m/s)"
        self.accel_f += (a - self.accel_f) * min(1.0, dt / ACCEL_FILTER_S)
        af = self.accel_f
        cap = self.push_range()
        kd = float(c["speed_kd_n"])
        stop_v = float(c["stop_speed_mps"])
        self.vdes = self.thr * self.vmax

        if abs(self.vdes) < 0.01:
            # Stick released: brake until the speed predicted brake_predict_s ahead
            # (the props react ~0.5 s late) says stopped, then both props idle.
            # Braking ends after brake_max_s whatever the estimate says.
            self.i_term, self.drive_dir = 0.0, 0
            if self.brake_done:
                self.braking = False
                return 0.0, 0.0, None
            if self.brake_start is None:
                self.brake_start = now
                self.brake_dir = 1 if v > stop_v else -1 if v < -stop_v else 0
            m = self.brake_dir
            ahead = v + af * float(c["brake_predict_s"])
            if m == 0 or ahead * m <= stop_v or now - self.brake_start > float(c["brake_max_s"]):
                self.brake_done, self.brake_start, self.braking = True, None, False
                return 0.0, 0.0, None
            self.braking = True
            against = min(cap, max(float(c["brake_min_n"]), float(c["brake_kp_n"]) * abs(v)))
            along = min(cap, kd * max(0.0, -m * af))           # D: ease off a hard deceleration
            fwd, back = (along, against) if m > 0 else (against, along)
        else:
            self.brake_done, self.brake_start, self.braking = False, None, False
            s = 1 if self.vdes > 0 else -1                     # drive direction
            if s != self.drive_dir:
                self.i_term, self.drive_dir = 0.0, s
            err = s * (self.vdes - v)                          # + = too slow, in the drive direction
            p = float(c["speed_kff_n"]) * abs(self.vdes) + float(c["speed_kp_n"]) * err
            unsat = p + self.i_term
            if abs(unsat) < cap or (unsat > 0) != (err > 0):     # no wind-up while saturated
                self.i_term = max(-cap, min(cap, self.i_term + float(c["speed_ki_n"]) * err * dt))
            push = max(-cap, min(cap, p + self.i_term))
            along = max(0.0, push)                             # P (+ FF + I) on the pushing prop
            # D on the other prop, plus any push the P side wants reversed (too fast)
            against = min(cap, max(0.0, -push) + kd * max(0.0, s * af))
            fwd, back = (along, against) if s > 0 else (against, along)

        # Pushing one way while the IMU says we speed up the other way = sign backwards.
        net = fwd - back
        if (net > SIGN_CHECK_N and a < -SIGN_CHECK_ACCEL) or (net < -SIGN_CHECK_N and a > SIGN_CHECK_ACCEL):
            if self.sign_bad_since is None:
                self.sign_bad_since = now
            elif now - self.sign_bad_since > SIGN_CHECK_S:
                return 0.0, 0.0, "speed reads backwards: flip Speed sensor direction in Settings"
        else:
            self.sign_bad_since = None
        return fwd, back, None

    def throttle_split(self, fwd, back, base_pct=0.0):
        """N above idle for the forward and back props -> ([rear %, front %], [rear N, front N]).

        Both props spin at the idle throttle `base_pct`; each adds its own thrust
        on top, and the thrust curve turns the total into that prop's throttle.
        """
        forward = 0 if self.config["forward_motor"] == "rear" else 1
        if self.swap:
            forward = 1 - forward
        base = self.curve.thrust(base_pct)
        newtons = [base, base]
        newtons[forward] += fwd
        newtons[1 - forward] += back
        newtons = [min(n, self.curve.thrust(self.cap_pct)) for n in newtons]
        pct = [min(self.cap_pct, self.curve.throttle(n)) if n > 0 else 0.0 for n in newtons]
        return pct, newtons

    def tick(self, now):
        """Called every SEND_PERIOD_S. Returns lines for the Teensy."""
        lines = []
        t = self.telemetry
        fresh = t is not None and now - self.telemetry_at <= TELEMETRY_STALE_S
        phone_ok = self.last_phone is not None and now - self.last_phone <= self.timeout_s

        if self.state != "idle":
            if not phone_ok:
                lines += self.stop("phone signal lost")
            elif not fresh:
                lines += self.stop("Teensy telemetry lost")
            elif self.state in ("hold", "armed") and not t["armed"]:
                lines += self.stop("Teensy disarmed itself")
        elif fresh and t["armed"]:
            lines += self.stop("Teensy armed without ARM")   # e.g. left over from another app

        if self.state == "posing":
            if all(abs(a - b) <= POSE_TOL_DEG for a, b in zip(t["gimbal"], self.gimbal_cmd)):
                lines.append("a")
                self.state, self.state_since = "arming", now
            elif now - self.state_since > POSE_TIMEOUT_S:
                lines += self.stop("gimbals did not reach the drive poses")
        elif self.state == "arming":
            if t["armed"]:
                self.state, self.state_since = "hold", now
            elif now - self.state_since > ARM_CONFIRM_TIMEOUT_S:
                lines += self.stop("Teensy refused to arm")
        elif self.state == "hold" and now - self.state_since >= ARM_HOLD_S:
            self.state, self.state_since = "armed", now

        fwd = back = 0.0
        if self.state == "armed":
            if self.mode == "speed":
                fwd, back, reason = self.speed_thrusts(now)
                if reason:
                    lines += self.stop(reason)
                    fwd = back = 0.0
            else:
                push = self.thr * self.push_range()            # thrust mode: stick = N above idle
                fwd, back = max(0.0, push), max(0.0, -push)
        if self.state != "armed":
            self.reset_speed_loop()
        self.cmd_net_n = fwd - back
        self.cmd_pct, self.cmd_n = self.throttle_split(fwd, back, self.base_pct if self.state == "armed" else 0.0)
        self.cmd_steer_deg = -self.steer * self.steer_limit     # + on the Teensy = left
        if self.gimbal_cmd is not None:
            g0, g1 = self.gimbal_cmd
            p0, p1 = self.cmd_pct
            lines.append(f"s {g0:.2f} {g1:.2f} {p0:.1f} {p1:.1f} {self.cmd_steer_deg:.1f}")

        # Keep the Teensy's speed reports on (they reset when it reboots).
        if (fresh and (self.speed_at is None or now - self.speed_at > SPEED_REQUEST_S)
                and self.speed_requests < SPEED_REQUEST_TRIES
                and (self.speed_requested_at is None or now - self.speed_requested_at >= SPEED_REQUEST_S)):
            lines.append("e 1")
            self.speed_requested_at = now
            self.speed_requests += 1
        return lines

    def status(self, now):
        t = self.telemetry
        fresh = t is not None and now - self.telemetry_at <= TELEMETRY_STALE_S
        hold_left = ARM_HOLD_S - (now - self.state_since) if self.state == "hold" else 0.0
        est = self.speed_now(now)
        try:
            pose_us = [round(p) for p in self.pose_pulses()]
        except (TypeError, ValueError):
            pose_us = None
        return {
            "t": "status",
            "gimbal_offset": self.gimbal_offset,
            "gimbal_pose_us": pose_us,
            "gimbal_max": float(self.config["gimbal_adjust_max_deg"]),
            "gimbal_posed": self.posed,
            "state": self.state,
            "hold_left": round(max(0.0, hold_left), 1),
            "stop_reason": self.last_stop_reason,
            "teensy": fresh,
            "telemetry": t if fresh else None,
            "steer_zero": self.zeros[2:4] if self.zeros else None,
            "steer_limit": self.steer_limit,
            "cap_pct": self.cap_pct,
            "base_pct": self.base_pct,
            "forward_motor": self.config["forward_motor"],
            "cmd_pct": [round(v, 1) for v in self.cmd_pct],
            "cmd_n": [round(v, 2) for v in self.cmd_n],
            "cmd_steer": round(self.cmd_steer_deg, 1),
            "mode": self.mode,
            "speed_cap": self.speed_cap,
            "speed": None if est is None else round(est["speed"], 2),
            "still": None if est is None else est["still"],
            "vdes": round(self.vdes, 2),
            "braking": self.braking,
        }

    def log_row(self, now):
        """One drive-log row (LOG_FIELDS order) for what this tick sent; t is filled in by DriveLog."""
        t = self.telemetry
        fresh = t is not None and now - self.telemetry_at <= TELEMETRY_STALE_S
        est = self.speed_now(now)
        def r(value, digits=3):
            return "" if value is None else round(value, digits)

        def tv(key, i=None):                 # a telemetry value, blank when telemetry is stale
            if not fresh:
                return ""
            return round(t[key] if i is None else t[key][i], 2)

        return [None, self.state, self.mode, r(self.thr), r(self.vmax, 2), r(self.vdes),
                r(est and est["speed"]), r(est and est["accel"]), r(self.accel_f),
                "" if est is None else int(est["still"]),
                r(est and est["acc_dev"], 4), r(est and est["gyro_dev"], 2),
                "" if est is None or est["prop_idle"] is None else int(est["prop_idle"]),
                r(self.cmd_net_n, 3), r(self.i_term, 3), int(self.braking), r(self.base_pct, 1),
                r(self.max_pct, 1), r(self.cmd_n[0], 3), r(self.cmd_n[1], 3),
                r(self.cmd_pct[0], 2), r(self.cmd_pct[1], 2),
                tv("esc_pct", 0), tv("esc_pct", 1), tv("gimbal", 0), tv("gimbal", 1), r(self.cmd_steer_deg, 1),
                tv("pitch"), tv("roll"), tv("yaw"), tv("accel", 0), tv("accel", 1), tv("accel", 2),
                self.last_stop_reason if self.state == "idle" else ""]


# ---------------- Drive log ----------------

class DriveLog:
    """Records every tick from ARM until LOG_TAIL_S after the STOP, one CSV per drive.

    Files go to drive_logs/drive_<date>_<time>_<mode>.csv. The first line is a
    "# config: {...}" comment with the gains used (pandas: comment="#").
    """

    def __init__(self, directory=LOG_DIR):
        self.directory = directory
        self.file = None
        self.writer = None
        self.start = self.stopped_at = self.flushed_at = 0.0
        self.path = None

    def update(self, ctrl, now, wall_time=None):
        """Call after every Controller.tick. Returns a message when a log starts or ends."""
        message = None
        driving = ctrl.state != "idle"
        if self.file is None:
            if not driving:
                return None
            message = self.open(ctrl, now, time.time() if wall_time is None else wall_time)
            if self.file is None:
                return message
        if driving:
            self.stopped_at = None
        elif self.stopped_at is None:
            self.stopped_at = now
        row = ctrl.log_row(now)
        row[0] = round(now - self.start, 3)
        try:
            self.writer.writerow(row)
            if now - self.flushed_at >= LOG_FLUSH_S:
                self.file.flush()
                self.flushed_at = now
        except OSError as error:
            self.close()
            return f"drive log stopped: {error}"
        if self.stopped_at is not None and now - self.stopped_at >= LOG_TAIL_S:
            message = f"drive log saved: {self.path.name}"
            self.close()
        return message

    def open(self, ctrl, now, wall_time):
        try:
            self.directory.mkdir(exist_ok=True)
            stamp = time.strftime("%Y%m%d_%H%M%S", time.localtime(wall_time))
            self.path = self.directory / f"drive_{stamp}_{ctrl.mode}.csv"
            self.file = open(self.path, "w", newline="")
            config = {k: ctrl.config.get(k) for k in LOG_CONFIG_KEYS}
            self.file.write(f"# config: {json.dumps(config)}\n")
            self.writer = csv.writer(self.file)
            self.writer.writerow(LOG_FIELDS)
            self.prune()
        except OSError as error:
            self.close()
            return f"cannot record drive log: {error}"
        self.start = self.flushed_at = now
        self.stopped_at = None
        return None

    def prune(self):
        logs = sorted(self.directory.glob("drive_*.csv"))
        for old in logs[:-LOG_KEEP]:
            try:
                old.unlink()
            except OSError:
                pass

    def close(self):
        if self.file is not None:
            try:
                self.file.close()
            except OSError:
                pass
        self.file = self.writer = None


# ---------------- WebSocket (RFC 6455, just what a browser needs) ----------------

def ws_accept_key(key):
    return base64.b64encode(hashlib.sha1((key + WS_GUID).encode()).digest()).decode()


def ws_frame(opcode, payload=b""):
    head = bytes([0x80 | opcode])
    n = len(payload)
    if n < 126:
        head += bytes([n])
    elif n < 65536:
        head += bytes([126]) + struct.pack(">H", n)
    else:
        head += bytes([127]) + struct.pack(">Q", n)
    return head + payload


class WsReader:
    """Reads whole client messages; a control frame may arrive between fragments."""

    def __init__(self, reader):
        self.reader = reader
        self.partial, self.partial_opcode = b"", None

    async def read(self):
        """Returns (opcode, payload); raises on a bad frame or a closed socket."""
        reader = self.reader
        while True:
            b0, b1 = await reader.readexactly(2)
            fin, opcode = b0 & 0x80, b0 & 0x0F
            if not b1 & 0x80:
                raise ConnectionError("client frames must be masked")
            n = b1 & 0x7F
            if n == 126:
                n = struct.unpack(">H", await reader.readexactly(2))[0]
            elif n == 127:
                n = struct.unpack(">Q", await reader.readexactly(8))[0]
            if n > 65536 or len(self.partial) + n > 65536:
                raise ConnectionError("message too big")
            mask = await reader.readexactly(4)
            payload = bytes(c ^ mask[i % 4] for i, c in enumerate(await reader.readexactly(n)))
            if opcode >= 8:                  # control frame: always whole
                return opcode, payload
            if opcode != 0:
                self.partial_opcode = opcode
            self.partial += payload
            if fin:
                message = (self.partial_opcode, self.partial)
                self.partial, self.partial_opcode = b"", None
                return message


# ---------------- Server ----------------

CONTENT_TYPES = {".html": "text/html; charset=utf-8", ".js": "text/javascript; charset=utf-8",
                 ".css": "text/css; charset=utf-8", ".svg": "image/svg+xml"}


class RcServer:
    def __init__(self, config):
        self.config = config
        self.ctrl = Controller(config)
        self.drive_log = DriveLog()
        self.phone = None                    # writer of the connected phone
        self.bridge = None                   # (reader, writer) to pi_bridge
        self.tasks = []

    # ----- phone side -----
    async def handle_http(self, reader, writer):
        try:
            head = await asyncio.wait_for(reader.readuntil(b"\r\n\r\n"), 5)
        except (asyncio.TimeoutError, asyncio.IncompleteReadError, asyncio.LimitOverrunError):
            writer.close()
            return
        lines = head.decode("latin-1").split("\r\n")
        try:
            method, target, _ = lines[0].split(" ", 2)
        except ValueError:
            writer.close()
            return
        headers = {}
        for line in lines[1:]:
            if ":" in line:
                k, v = line.split(":", 1)
                headers[k.strip().lower()] = v.strip()
        url = urlsplit(target)
        if url.path == "/ws" and headers.get("upgrade", "").lower() == "websocket":
            await self.handle_ws(reader, writer, headers, parse_qs(url.query))
            return
        await self.serve_file(writer, method, url.path)

    async def serve_file(self, writer, method, path):
        name = "index.html" if path in ("/", "") else path.lstrip("/")
        file = (WEB_DIR / name).resolve()
        if method != "GET" or file.parent != WEB_DIR.resolve() or not file.is_file():
            body, status, ctype = b"not found\n", "404 Not Found", "text/plain"
        else:
            body, status = file.read_bytes(), "200 OK"
            ctype = CONTENT_TYPES.get(file.suffix, "application/octet-stream")
        writer.write(f"HTTP/1.1 {status}\r\nContent-Type: {ctype}\r\nContent-Length: {len(body)}\r\n"
                     f"Cache-Control: no-cache\r\nConnection: close\r\n\r\n".encode() + body)
        try:
            await writer.drain()
        finally:
            writer.close()

    async def handle_ws(self, reader, writer, headers, query):
        key = headers.get("sec-websocket-key")
        if not key:
            writer.close()
            return
        writer.write(("HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\n"
                      f"Connection: Upgrade\r\nSec-WebSocket-Accept: {ws_accept_key(key)}\r\n\r\n").encode())
        sock = writer.get_extra_info("socket")
        if sock is not None:
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        code = query.get("code", [""])[0]
        if not secrets.compare_digest(code.encode(), str(self.config["access_code"]).encode()):
            await self.close_ws(writer, 4001, "wrong access code")
            return
        if self.phone is not None:
            await self.close_ws(writer, 4002, "another phone is already driving")
            return
        self.phone = writer
        peer = writer.get_extra_info("peername")
        print(f"phone connected from {peer[0] if peer else '?'}", flush=True)
        self.ctrl.reset()
        curve = self.ctrl.curve
        self.send_phone({"t": "hello", "cap_pct": self.ctrl.cap_pct, "speed_cap": self.ctrl.speed_cap,
                         "idle_pct": self.ctrl.base_pct,
                         "curve": [[p, round(n, 3)] for p, n in zip(curve.pct, curve.n)]})
        self.tasks = [asyncio.create_task(self.tick_loop()), asyncio.create_task(self.status_loop())]
        await self.connect_bridge()          # adds its reader task to self.tasks
        ws = WsReader(reader)
        try:
            while True:
                try:
                    opcode, payload = await asyncio.wait_for(ws.read(), PHONE_DROP_S)
                except asyncio.TimeoutError:
                    print("phone silent, closing it", flush=True)
                    break
                if opcode == 8:              # close
                    break
                if opcode == 9:              # ping
                    writer.write(ws_frame(10, payload))
                    continue
                if opcode != 1:
                    continue
                try:
                    msg = json.loads(payload)
                except ValueError:
                    continue
                if not isinstance(msg, dict):
                    continue
                await self.on_phone(msg)
        except (asyncio.IncompleteReadError, ConnectionError, OSError):
            pass
        finally:
            for task in self.tasks:
                task.cancel()
            self.tasks = []
            self.drive_log.close()
            await self.bridge_send(["x", "e 0"])
            await self.close_bridge()
            self.ctrl.reset()
            self.phone = None
            try:
                writer.write(ws_frame(8, struct.pack(">H", 1000)))
                writer.close()
            except OSError:
                pass
            print("phone disconnected, sent STOP", flush=True)

    async def close_ws(self, writer, code, reason):
        try:
            writer.write(ws_frame(8, struct.pack(">H", code) + reason.encode()))
            await writer.drain()
            writer.close()
        except OSError:
            pass

    def send_phone(self, obj):
        if self.phone is None:
            return
        try:
            self.phone.write(ws_frame(1, json.dumps(obj, separators=(",", ":")).encode()))
        except (OSError, RuntimeError):
            pass

    async def on_phone(self, msg):
        now = time.monotonic()
        kind = msg.get("t")
        if kind == "ping":
            self.send_phone({"t": "pong", "id": msg.get("id")})
            return
        if kind == "reconnect":
            if self.bridge is None:
                await self.connect_bridge()
            return
        lines, error = self.ctrl.on_phone(msg, now)
        if error:
            self.send_phone({"t": "log", "text": f"refused: {error}"})
        if self.ctrl.poses_to_save:
            rear, front = self.ctrl.poses_to_save
            self.ctrl.poses_to_save = None
            try:
                save_drive_poses(rear, front)
                text = f"saved drive poses: rear {rear:.0f} us, front {front:.0f} us"
            except (OSError, ValueError) as error:
                text = f"could not save drive poses (used until restart): {error}"
            print(text, flush=True)
            self.send_phone({"t": "log", "text": text})
        if lines:
            await self.bridge_send(lines)

    # ----- bridge side -----
    async def connect_bridge(self):
        try:
            reader, writer = await asyncio.wait_for(
                asyncio.open_connection("127.0.0.1", int(self.config["bridge_port"])), 2)
        except (OSError, asyncio.TimeoutError) as error:
            self.send_phone({"t": "log", "text": f"cannot reach pi_bridge: {error}"})
            self.send_phone({"t": "bridge", "up": False})
            return
        sock = writer.get_extra_info("socket")
        if sock is not None:
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.bridge = (reader, writer)
        self.send_phone({"t": "bridge", "up": True})
        await self.bridge_send(["x", "z"])   # known safe state, then ask for the saved zeros
        self.tasks.append(asyncio.create_task(self.bridge_reader(reader)))

    async def bridge_reader(self, reader):
        try:
            while True:
                raw = await reader.readline()
                if not raw:
                    break
                line = raw.decode("ascii", "replace").strip()
                text = self.ctrl.on_line(line, time.monotonic())
                if text:
                    self.send_phone({"t": "log", "text": text.lstrip("# ")})
        except (OSError, asyncio.IncompleteReadError):
            pass
        if self.bridge is not None and self.bridge[0] is reader:
            self.ctrl.stop("robot link closed")
            await self.close_bridge()
            self.send_phone({"t": "log", "text": "robot link closed (a laptop app may have taken over)"})
            self.send_phone({"t": "bridge", "up": False})

    async def bridge_send(self, lines):
        if self.bridge is None:
            return
        writer = self.bridge[1]
        try:
            writer.write("".join(line + "\n" for line in lines).encode("ascii"))
            await writer.drain()
        except (OSError, RuntimeError):
            await self.close_bridge()
            self.send_phone({"t": "bridge", "up": False})

    async def close_bridge(self):
        if self.bridge is None:
            return
        writer = self.bridge[1]
        self.bridge = None
        try:
            writer.close()
        except OSError:
            pass

    # ----- loops -----
    async def tick_loop(self):
        next_t = time.monotonic()
        while True:
            next_t += SEND_PERIOD_S
            before = self.ctrl.state
            now = time.monotonic()
            lines = self.ctrl.tick(now)
            if self.bridge is not None and lines:
                await self.bridge_send(lines)
            if before != self.ctrl.state and self.ctrl.state == "idle" and self.ctrl.last_stop_reason:
                print(f"STOP: {self.ctrl.last_stop_reason}", flush=True)
            try:                             # a logging bug must never stop the driving loop
                message = self.drive_log.update(self.ctrl, now)
            except Exception as error:       # noqa: BLE001
                self.drive_log.close()
                message = f"drive log error: {error!r}"
            if message:
                print(message, flush=True)
                self.send_phone({"t": "log", "text": message})
            await asyncio.sleep(max(0.0, next_t - time.monotonic()))

    async def status_loop(self):
        while True:
            status = self.ctrl.status(time.monotonic())
            status["bridge"] = self.bridge is not None
            self.send_phone(status)
            await asyncio.sleep(STATUS_PERIOD_S)

    async def run(self):
        port = int(self.config["http_port"])
        server = await asyncio.start_server(self.handle_http, "0.0.0.0", port)
        print(f"rc_server: http://<pi address>:{port}  access code {self.config['access_code']}", flush=True)
        async with server:
            await server.serve_forever()


def main():
    config = load_config()
    asyncio.run(RcServer(config).run())


if __name__ == "__main__":
    main()
