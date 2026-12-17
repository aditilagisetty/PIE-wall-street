"""Servo-only transport over the existing SSH/Pi USB bridge and Teensy protocol."""
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path
import queue
import socket
import subprocess
import threading
import time
import numpy as np


class HardwareError(RuntimeError):
    pass


def parse_telemetry_line(line, received_monotonic_ns=None):
    """Parse existing 20 Hz Teensy telemetry without calling angles measured servo feedback."""
    parts = line.strip().split(",")
    if len(parts) not in (16, 17) or parts[0] != "T":
        raise ValueError("Invalid Teensy telemetry line")
    sample = {
        "time_ms": int(parts[1]),
        "gimbal_deg": (float(parts[2]), float(parts[3])),
        "armed": parts[6] == "1",
        "esc_pct": (float(parts[4]), float(parts[5])),
        "pitch_deg": float(parts[10]),
        "roll_deg": float(parts[11]),
        "yaw_deg": float(parts[12]),
        "accel_g": tuple(float(x) for x in parts[13:16]),
        "pitch_rate_dps": float(parts[16]) if len(parts) == 17 else float("nan"),
        "received_monotonic_ns": received_monotonic_ns if received_monotonic_ns is not None else time.monotonic_ns(),
    }
    if not all(math.isfinite(v) for v in sample["gimbal_deg"]):
        raise ValueError("Invalid Teensy gimbal command estimate")
    return sample


def parse_timing_ack(line, received_monotonic_ns=None):
    """Teensy receipt proof; host receive time is an upper bound, not one-way latency."""
    parts = line.strip().split()
    if len(parts) != 5 or parts[:3] != ["#", "timing", "ack"]:
        raise ValueError("Invalid timing acknowledgement")
    sequence, teensy_us = int(parts[3]), int(parts[4])
    if sequence < 0 or not 0 <= teensy_us <= 0xFFFFFFFF:
        raise ValueError("Invalid timing acknowledgement values")
    return (sequence, teensy_us,
            time.monotonic_ns() if received_monotonic_ns is None else received_monotonic_ns)


@dataclass
class ServoCalibration:
    reference_pulse_us: float = 0.0  # pulse at the operator's clicked reference pose
    reference_model_deg: float = 90.0  # motor facing up at horizontal chassis; thrust points down
    direction: int = 1
    minimum_deg: float = 0.0  # signed physical travel from clicked zero
    maximum_deg: float = 270.0
    safe_deg: float = 0.0  # signed travel from clicked zero
    clockwise_branch: bool = False  # rear: use equivalent negative-angle path to face down
    firmware_zero_deg: float = 0.0  # EEPROM zero reported by Teensy `z`
    measured_deg_per_us: float = 0.0  # physical travel, measured visually; 0 means unknown
    calibrated: bool = False

    def relative_from_model(self, angle_deg):
        relative = angle_deg - self.reference_model_deg
        if self.clockwise_branch and relative > 1e-8:
            relative -= 360.0
        return relative

    def validate(self, deg_per_us):
        if not self.calibrated:
            raise HardwareError("Both servo mappings must be explicitly calibrated")
        if self.direction not in (-1, 1) or not math.isfinite(self.measured_deg_per_us) or self.measured_deg_per_us <= 0:
            raise HardwareError("Measure each servo's physical degrees per microsecond before playback")
        if not (-270 <= self.minimum_deg <= 0 <= self.maximum_deg <= 270
                and self.minimum_deg <= self.safe_deg <= self.maximum_deg
                and self.maximum_deg - self.minimum_deg <= 270):
            raise HardwareError("Signed servo travel must include zero, span at most 270°, and contain the safe pose")
        if abs(self.reference_model_deg - 90.0) > 1e-7:
            raise HardwareError("Up-facing motor zero must correspond to model physical angle 90°")
        for angle in (self.minimum_deg, self.maximum_deg):
            pulse = self.reference_pulse_us + self.direction * angle / self.measured_deg_per_us
            if not 500 <= pulse <= 2500:
                lo, hi = reachable_travel_deg(self.reference_pulse_us, self.direction, self.measured_deg_per_us)
                raise HardwareError(f"Servo travel exceeds 500–2500 µs; from this zero only "
                                    f"{lo:.1f}° to {hi:.1f}° is pulse-reachable with the measured mapping")


def reachable_travel_deg(reference_pulse_us, direction, deg_per_us):
    """Signed angular travel possible from the captured zero based on PWM limits alone."""
    if direction not in (-1, 1) or deg_per_us <= 0 or not 500 <= reference_pulse_us <= 2500:
        raise HardwareError("Capture a valid zero and verify PWM direction first")
    endpoints = ((500 - reference_pulse_us) * direction * deg_per_us,
                 (2500 - reference_pulse_us) * direction * deg_per_us)
    return min(endpoints), max(endpoints)


def measured_slope_from_down_pose(reference_pulse_us, down_pulse_us, direction, signed_angle_deg):
    """Physical degrees per pulse microsecond from an operator-confirmed 180° pose."""
    if not all(math.isfinite(v) for v in (reference_pulse_us, down_pulse_us)):
        raise HardwareError("Servo pulse must be finite")
    if not 500 <= reference_pulse_us <= 2500 or not 500 <= down_pulse_us <= 2500:
        raise HardwareError("Marked pose pulse must be within 500–2500 µs")
    delta = down_pulse_us - reference_pulse_us
    if direction not in (-1, 1) or signed_angle_deg not in (-180, 180) or abs(delta) < 50:
        raise HardwareError("Mark a distinct down-facing pose with a verified direction")
    if delta * direction * signed_angle_deg <= 0:
        raise HardwareError("Marked pulse moved opposite the verified servo direction")
    return 180.0 / abs(delta)


@dataclass
class HardwareCalibration:
    rear: ServoCalibration
    front: ServoCalibration
    firmware_speed_deg_s: float = 200.0  # flashed test_rig.ino glide limit
    initialized: bool = False  # never persisted as authorized

    def validate(self, c, firmware_zeros=None):
        self.rear.validate(c.deg_per_us)
        self.front.validate(c.deg_per_us)
        if self.firmware_speed_deg_s <= 0:
            raise HardwareError("Firmware servo speed must be positive")
        if firmware_zeros is not None:
            if any(abs(given.firmware_zero_deg - reported) > .11 for given, reported in
                   zip((self.rear, self.front), firmware_zeros)):
                raise HardwareError("Teensy EEPROM servo zeros differ from calibration; recalibrate")
        return self

    def save(self, path):
        data = {"rear": asdict(self.rear), "front": asdict(self.front),
                "firmware_speed_deg_s": self.firmware_speed_deg_s}
        Path(path).write_text(json.dumps(data, indent=2) + "\n")

    @classmethod
    def load(cls, path):
        data = json.loads(Path(path).read_text())
        return cls(ServoCalibration(**data["rear"]), ServoCalibration(**data["front"]),
                   float(data.get("firmware_speed_deg_s", 200.0)))


def physical_to_firmware(angle_deg, cal, c, firmware_direction):
    """Model physical angle -> calibrated reference pulse -> firmware command. No thrust offset."""
    cal.validate(c.deg_per_us)
    if not math.isfinite(angle_deg) or not 0 <= angle_deg <= 270:
        raise HardwareError("Model physical servo angle must be within 0–270°")
    relative = cal.relative_from_model(angle_deg)  # explicit rear clockwise branch, never silent modulo-wrap
    return relative_to_firmware(relative, cal, c, firmware_direction)


def relative_to_firmware(relative_deg, cal, c, firmware_direction):
    """Signed motion from clicked zero: positive CCW, negative CW."""
    cal.validate(c.deg_per_us)
    if not cal.minimum_deg - 1e-7 <= relative_deg <= cal.maximum_deg + 1e-7:
        raise HardwareError(f"Servo motion {relative_deg:.2f}° from clicked zero outside calibrated travel")
    pulse = cal.reference_pulse_us + cal.direction * relative_deg / cal.measured_deg_per_us
    if not 500 <= pulse <= 2500:
        raise HardwareError("Servo pulse outside 500–2500 µs")
    firmware_deg = ((pulse - 1500) * c.deg_per_us - cal.firmware_zero_deg) / firmware_direction
    if abs(firmware_deg) > 270 + 1e-7:
        raise HardwareError("Firmware gimbal command exceeds ±270°")
    return firmware_deg


def reference_pulse_from_firmware_zero(firmware_zero_deg, deg_per_us):
    """After Teensy `Z`, command zero holds the clicked pose without a jump."""
    pulse = 1500 + firmware_zero_deg / deg_per_us
    if not 500 <= pulse <= 2500:
        raise HardwareError("Captured Teensy zero implies an out-of-range servo pulse")
    return pulse


def small_direction_test_to_firmware(relative_deg, reference_pulse_us, direction,
                                      firmware_zero_deg, deg_per_us, firmware_direction):
    """A bounded ±5 firmware-command-degree jog before physical travel is measured."""
    if (not math.isfinite(relative_deg) or abs(relative_deg) > 5
            or direction not in (-1, 1) or firmware_direction not in (-1, 1)):
        raise HardwareError("Direction check is limited to ±5 firmware command degrees from zero")
    pulse = reference_pulse_us + direction * relative_deg / deg_per_us
    if not 500 <= pulse <= 2500:
        raise HardwareError("Direction check pulse outside 500–2500 µs")
    firmware_deg = ((pulse - 1500) * deg_per_us - firmware_zero_deg) / firmware_direction
    if abs(firmware_deg) > 270:
        raise HardwareError("Direction check outside Teensy command range")
    return firmware_deg


def validate_trajectory(traj, cal, allow_servo_lag=False):
    c = traj.config
    cal.validate(c)
    physical_speed = min(cal.firmware_speed_deg_s * side.measured_deg_per_us / c.deg_per_us
                         for side in (cal.rear, cal.front))
    if not allow_servo_lag and c.servo_speed_deg_s > physical_speed + 1e-5:
        raise HardwareError(f"Simulation expects up to {c.servo_speed_deg_s:.1f}°/s physical servo motion; "
                            f"current firmware and measured mapping allow {physical_speed:.1f}°/s. "
                            "Lower simulation servo speed and recompute before playback.")
    u = traj.controls
    if len(u["time"]) < 2 or np.any(np.diff(u["time"]) <= 0):
        raise HardwareError("Trajectory needs increasing controller timestamps")
    if not np.all(np.isfinite(np.column_stack([u[k] for k in ("time", "al", "ar")]))):
        raise HardwareError("Trajectory contains invalid servo commands")
    commands = []
    physical_to_firmware(float(np.degrees(u["actual_al"][0])), cal.rear, c, 1)
    physical_to_firmware(float(np.degrees(u["actual_ar"][0])), cal.front, c, -1)
    for rear, front in zip(np.degrees(u["al"]), np.degrees(u["ar"])):
        commands.append((physical_to_firmware(rear, cal.rear, c, 1),
                         physical_to_firmware(front, cal.front, c, -1)))
    # Current firmware itself glides at 120 deg/s; reject a faster original trajectory.
    delta = np.abs(np.diff(np.asarray(commands), axis=0)) / np.diff(u["time"])[:, None]
    if not allow_servo_lag and np.max(delta) > cal.firmware_speed_deg_s + 1e-5:
        raise HardwareError(f"Trajectory requires {np.max(delta):.1f}°/s; firmware limit is "
                            f"{cal.firmware_speed_deg_s:.1f}°/s. Lower the simulation servo speed.")
    return commands


class PiLink:
    """A single-client connection through the existing loopback-only Pi bridge."""
    def __init__(self, ssh_host="wall_street_pi5", port=8765, servo_only=True):
        self.ssh_host, self.port = ssh_host, port
        self.servo_only = servo_only
        self.ssh = None
        self.sock = None
        self.local_port = None
        self.lock = threading.Lock()
        self.last_rx = 0.0
        self.latest = None
        self.telemetry_queue = queue.Queue(maxsize=2048)
        self.timing_queue = queue.Queue(maxsize=256)
        self.zeros = None
        self.zero_version = 0
        self.steer_zeros = None            # saved front-wheel zeros (left, right), degrees
        self.servo_only_confirmed = False
        self.last_arm_refusal = ""
        self.wall_tracking_confirmed = False
        self.wall_tracking_error = ""
        self.pflip_confirmed = False
        self.climb_confirmed, self.climb_refused = False, ""
        self.flipdown_note = ""            # "started", "ready" or "refused: ..."
        self.softfall_confirmed = self.softfall_switched = False
        self.errors = queue.Queue(maxsize=20)
        self.closed = True

    def connect(self):
        if not self.closed:
            return
        # Each dashboard instance needs its own forwarding port. A previous
        # dashboard can leave 8765 occupied even though the Pi is reachable.
        with socket.socket() as reservation:
            reservation.bind(("127.0.0.1", 0))
            self.local_port = reservation.getsockname()[1]
        self.ssh = subprocess.Popen(["ssh", "-N", "-o", "BatchMode=yes",
                                     "-o", "ExitOnForwardFailure=yes", "-o", "ServerAliveInterval=5",
                                     "-o", "ConnectTimeout=5",
                                     "-L", f"127.0.0.1:{self.local_port}:127.0.0.1:{self.port}", self.ssh_host],
                                    stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
        deadline = time.monotonic() + 8
        while time.monotonic() < deadline:
            if self.ssh.poll() is not None:
                detail = self.ssh.stderr.read().decode("utf-8", "replace").strip()
                self.disconnect()
                raise HardwareError(f"SSH tunnel failed: {detail or 'check the Pi SSH alias and bridge service'}")
            try:
                self.sock = socket.create_connection(("127.0.0.1", self.local_port), timeout=.25)
                break
            except OSError:
                time.sleep(.1)
        if self.sock is None:
            self.disconnect()
            raise HardwareError("Pi bridge did not respond through SSH tunnel")
        self.sock.settimeout(.2)
        self.closed = False
        threading.Thread(target=self._reader, daemon=True).start()
        self.send_stop()
        if self.servo_only:
            self._send("v")  # firmware lock refuses ESC arming until reset
        self._send("z")

    def _reader(self):
        buf = b""
        while not self.closed:
            try:
                data = self.sock.recv(4096)
            except socket.timeout:
                continue
            except OSError:
                break
            if not data:
                break
            buf += data
            *lines, buf = buf.split(b"\n")
            for raw in lines:
                line = raw.decode("ascii", "replace").strip()
                if line.startswith("# zero:"):
                    try:
                        every = [float(x) for x in line.split(":", 1)[1].split()]
                        if len(every) >= 4 and all(math.isfinite(x) for x in every[2:4]):
                            self.steer_zeros = tuple(every[2:4])
                        values = tuple(every[:2])
                        if len(values) != 2 or not all(math.isfinite(x) for x in values):
                            continue
                        self.zeros = values
                        self.zero_version += 1
                    except ValueError:
                        pass
                elif line.startswith("T,"):
                    try:
                        sample = parse_telemetry_line(line)
                        self.latest = sample
                        self.last_rx = time.monotonic()
                        try:
                            self.telemetry_queue.put_nowait(sample)
                        except queue.Full:
                            try: self.telemetry_queue.get_nowait()
                            except queue.Empty: pass
                            self.telemetry_queue.put_nowait(sample)
                    except ValueError:
                        pass
                elif line.startswith("#"):
                    if line.startswith("# timing ack "):
                        try:
                            ack = parse_timing_ack(line)
                            try: self.timing_queue.put_nowait(ack)
                            except queue.Full: pass
                        except ValueError:
                            pass
                    if line.startswith("# pi: pflip active"):
                        self.pflip_confirmed = True
                    if line.startswith("# pi: climb flipdown "):
                        self.flipdown_note = line[len("# pi: climb flipdown "):].strip()
                    if line.startswith("# pi: climb active"):
                        self.climb_confirmed = True
                    elif line.startswith("# pi: climb refused:"):
                        self.climb_refused = line.split(":", 2)[-1].strip()
                    if line.startswith("# pi: softfall active"):
                        self.softfall_confirmed = True
                    if line.startswith("# pi: softfall switched"):
                        self.softfall_switched = True
                    if line.startswith("# pi: wall tracking active"):
                        self.wall_tracking_confirmed = True
                        self.wall_tracking_error = ""
                    elif line.startswith("# pi: wall tracking stopped:"):
                        self.wall_tracking_confirmed = False
                        self.wall_tracking_error = line.split(":", 2)[-1].strip()
                    elif line.startswith("# pi: wall tracking refused:"):
                        self.wall_tracking_confirmed = False
                        self.wall_tracking_error = line.split(":", 2)[-1].strip()
                    if line.startswith("# servo-only mode active:"):
                        self.servo_only_confirmed = True
                    if "arm refused" in line.lower() or line.startswith("# not armed:"):
                        self.last_arm_refusal = line
                    try:
                        self.errors.put_nowait(line)
                    except queue.Full:
                        pass
        self.closed = True

    def _send(self, line):
        if self.closed or self.sock is None:
            raise HardwareError("Pi bridge is disconnected")
        if self.servo_only and line.startswith("a"):
            raise HardwareError("ESC arm command is forbidden in servo-only mode")
        try:
            with self.lock:
                self.sock.sendall((line + "\n").encode("ascii"))
        except OSError as error:
            self.closed = True
            raise HardwareError(f"Pi bridge write failed: {error}") from error

    def send_stop(self):
        self.wall_tracking_confirmed = False
        self._send("x")

    def send_timing_probe(self, sequence):
        """Ask Teensy to acknowledge all earlier UART commands; no actuator effect."""
        if not isinstance(sequence, int) or not 0 <= sequence <= 0xFFFFFFFF:
            raise ValueError("Timing sequence must be a uint32")
        self._send(f"p {sequence}")

    def start_wall_tracking(self, rear_zero_us, front_zero_us, rear_wall_us,
                            front_wall_us, front_down_us, rear_fw_zero, front_fw_zero, front_mode="staged",
                            imu_zero_raw_deg=0.0):
        self.assert_telemetry()
        if self.latest["armed"]:
            raise HardwareError("Disarm ESCs before starting wall tracking")
        self.wall_tracking_confirmed = False
        self.wall_tracking_error = ""
        values = (rear_zero_us, front_zero_us, rear_wall_us, front_wall_us,
                  0.0 if front_down_us is None else front_down_us,
                  rear_fw_zero, front_fw_zero, imu_zero_raw_deg)
        if not all(math.isfinite(v) for v in values):
            raise HardwareError("Invalid wall-tracking calibration")
        if front_mode not in ("staged", "staged_35", "staged_45", "both_wall", "backout", "softfall", "climb"):
            raise HardwareError("Unknown front-servo mode")
        self._send("!wall start " + " ".join(f"{v:.8f}" for v in values) + " " + front_mode)
        deadline = time.monotonic() + .7
        while time.monotonic() < deadline:
            if self.wall_tracking_confirmed:
                return
            if self.wall_tracking_error:
                raise HardwareError(self.wall_tracking_error)
            time.sleep(.01)
        raise HardwareError("Pi did not confirm wall tracking; update Pi bridge")

    def start_softfall(self, front_pct, rear_pct, front_ramp_s, rear_ramp_s, final_front_pct, final_ramp_s,
                       final_delay_s, rear_hold_s):
        """Hand the soft-fall (reverse flip-up) sequence to the Pi."""
        if not self.wall_tracking_confirmed:
            raise HardwareError("Pi wall tracking is not active")
        values = (front_pct, rear_pct, front_ramp_s, rear_ramp_s, final_front_pct, final_ramp_s)
        if not all(math.isfinite(v) for v in values) or not all(0 <= v <= 100 for v in
                                                                 (front_pct, rear_pct, final_front_pct)):
            raise HardwareError("Soft-fall ESC percentages must be 0–100")
        if not all(0 < v <= 10 for v in (front_ramp_s, rear_ramp_s, final_ramp_s)):
            raise HardwareError("Soft-fall ramps must be 0–10 s")
        if not all(math.isfinite(v) and 0 <= v <= 10 for v in (final_delay_s, rear_hold_s)):
            raise HardwareError("Soft-fall delay and rear hold must be 0–10 s")
        self.softfall_confirmed = self.softfall_switched = False
        self._send("!wall softfall " + " ".join(f"{v:.4f}" for v in values) + f" {final_delay_s:.4f} {rear_hold_s:.4f}")

    def set_steer_zero(self, wheel, deg):
        """Front wheel straight-ahead zero: 0 = left, 1 = right. The Teensy saves it and moves the wheel."""
        self.assert_safe()
        if wheel not in (0, 1) or not math.isfinite(deg) or abs(deg) > 90:
            raise HardwareError("Wheel zero must be within ±90°")
        self._send(f"z {3 + wheel} {deg:.1f}")

    def set_wall_steer(self, steer_deg):
        """Front-wheel steering during wall climb, degrees, + = left."""
        if not self.wall_tracking_confirmed:
            raise HardwareError("Pi wall tracking is not active")
        if not math.isfinite(steer_deg) or abs(steer_deg) > 20:
            raise HardwareError("Steering must be within ±20°")
        self._send(f"!wall steer {steer_deg:.2f}")

    def flip_down(self):
        """Ask the Pi to go from wall climb to the soft fall start pose; watch flipdown_note."""
        if not self.wall_tracking_confirmed:
            raise HardwareError("Pi wall tracking is not active")
        self.flipdown_note = ""
        self._send("!wall flipdown")

    def flip_to_climb(self):
        """Ask the Pi to turn a finished P flip-up into wall climb; watch climb_confirmed / climb_refused."""
        if not self.wall_tracking_confirmed:
            raise HardwareError("Pi wall tracking is not active")
        self.climb_confirmed, self.climb_refused = False, ""
        self._send("!wall toclimb")

    def set_climb_angle(self, climb_deg):
        """Wall climb: both thrusts, degrees from into-the-wall (0) toward straight up (90)."""
        if not self.wall_tracking_confirmed:
            raise HardwareError("Pi wall tracking is not active")
        if not math.isfinite(climb_deg) or not 0 <= climb_deg <= 90:
            raise HardwareError("Climb angle must be 0–90°")
        self._send(f"!wall climb {climb_deg:.3f}")

    def start_pflip(self, rear_pct, ramp_s, front_table_pct):
        """Hand the angle->thrust table to the Pi; it then sets thrust on every IMU sample."""
        if not self.wall_tracking_confirmed:
            raise HardwareError("Pi wall tracking is not active")
        values = [float(rear_pct)] + [float(v) for v in front_table_pct]
        if len(front_table_pct) != 91 or not all(math.isfinite(v) and 0 <= v <= 100 for v in values):
            raise HardwareError("P flip-up table must be 91 ESC percentages in 0–100")
        if not (math.isfinite(ramp_s) and 0 < ramp_s <= 10):
            raise HardwareError("P flip-up ramp must be 0–10 s")
        self.pflip_confirmed = False
        self._send(f"!wall pflip {rear_pct:.4f} {ramp_s:.3f} " + " ".join(f"{v:.4f}" for v in front_table_pct))

    def wall_heartbeat(self):
        if not self.wall_tracking_confirmed:
            raise HardwareError(f"Pi wall tracking stopped: {self.wall_tracking_error}")
        self._send("!wall heartbeat")

    def set_wall_thrust(self, rear_pct, front_pct):
        if not self.wall_tracking_confirmed:
            raise HardwareError("Pi wall tracking is not active")
        if not all(math.isfinite(v) and 0 <= v <= 100 for v in (rear_pct, front_pct)):
            raise HardwareError("ESC percentage must be 0–100")
        self._send(f"!wall thrust {rear_pct:.4f} {front_pct:.4f}")

    def capture_servo_zeros(self):
        """Save both current firmware-commanded poses as EEPROM zeros via existing Z command."""
        self.assert_safe()
        before = self.zero_version
        self._send("Z")
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            self.assert_safe()
            if self.zero_version > before and self.zeros is not None:
                return self.zeros
            time.sleep(.02)
        raise HardwareError("Teensy did not confirm saved servo zeros")

    def send_servos(self, rear_firmware_deg, front_firmware_deg):
        if not self.servo_only_confirmed:
            raise HardwareError("Teensy has not confirmed servo-only ESC lock; flash updated firmware")
        if not all(math.isfinite(x) and abs(x) <= 270 for x in (rear_firmware_deg, front_firmware_deg)):
            raise HardwareError("Invalid firmware servo command")
        self._send(f"s {rear_firmware_deg:.4f} {front_firmware_deg:.4f} 0 0")

    def assert_safe(self):
        self.assert_telemetry()
        if self.latest["armed"]:
            raise HardwareError("Teensy reports ESC armed; servo playback aborted")
        if not self.servo_only_confirmed:
            raise HardwareError("Teensy servo-only ESC lock not confirmed")

    def assert_telemetry(self):
        if self.closed or self.latest is None or time.monotonic() - self.last_rx > .5:
            raise HardwareError("Pi/Teensy telemetry stale or disconnected")
        if self.zeros is None:
            raise HardwareError("Teensy servo zeros have not been read")

    def disconnect(self):
        if not self.closed:
            try:
                self.send_stop()
            except HardwareError:
                pass
        self.closed = True
        if self.sock:
            try: self.sock.close()
            except OSError: pass
        if self.ssh:
            self.ssh.terminate()
            try: self.ssh.wait(timeout=1)
            except subprocess.TimeoutExpired: self.ssh.kill()
        self.sock, self.ssh = None, None
        self.local_port = None


class PoweredPiLink(PiLink):
    """Explicitly selected powered transport; never entered by the default dashboard connection."""
    def __init__(self, ssh_host="wall_street_pi5", port=8765):
        super().__init__(ssh_host, port, servo_only=False)

    def assert_safe(self):
        self.assert_telemetry()

    def send_servos(self, rear_firmware_deg, front_firmware_deg):
        self.assert_telemetry()
        if self.latest["armed"]:
            raise HardwareError("Disarm ESCs before positioning servos")
        if not all(math.isfinite(x) and abs(x) <= 270 for x in (rear_firmware_deg, front_firmware_deg)):
            raise HardwareError("Invalid firmware servo command")
        self._send(f"s {rear_firmware_deg:.4f} {front_firmware_deg:.4f} 0 0")

    def arm_escs(self):
        self.assert_telemetry()
        if self.latest["armed"]:
            raise HardwareError("ESCs already armed; stop and reconnect")
        if self.servo_only_confirmed:
            raise HardwareError("Teensy is locked in servo-only mode; reboot it before powered testing")
        self.last_arm_refusal = ""
        self._send("a")
        deadline = time.monotonic() + .4
        while time.monotonic() < deadline:
            self.assert_telemetry()
            if self.latest["armed"]:
                return
            if self.last_arm_refusal:
                raise HardwareError(f"Teensy refused ESC arm: {self.last_arm_refusal}")
            time.sleep(.01)
        raise HardwareError("Teensy did not confirm ESC arming")

    def send_actuators(self, rear_firmware_deg, front_firmware_deg,
                       rear_esc_pulse_us, front_esc_pulse_us):
        self.assert_telemetry()
        if not self.latest["armed"]:
            raise HardwareError("ESCs are not armed")
        values = (rear_firmware_deg, front_firmware_deg, rear_esc_pulse_us, front_esc_pulse_us)
        if not all(math.isfinite(v) for v in values):
            raise HardwareError("Non-finite actuator command")
        if any(abs(v) > 270 for v in values[:2]):
            raise HardwareError("Servo command outside Teensy range")
        if any(not 1000 <= v <= 2000 for v in values[2:]):
            raise HardwareError("ESC pulse outside 1000–2000 µs")
        rear_pct = (rear_esc_pulse_us - 1000) / 10
        front_pct = (front_esc_pulse_us - 1000) / 10
        self._send(f"s {rear_firmware_deg:.4f} {front_firmware_deg:.4f} "
                   f"{rear_pct:.4f} {front_pct:.4f}")
