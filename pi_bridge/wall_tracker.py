"""Pi-local IMU pitch to wall-normal servo commands; no motor arming here."""
import math
import time

ANGLE_MIN_DEG = -10.0
ANGLE_MAX_DEG = 100.0


def pulse_from_marks(up_us, wall_us, angle_from_up_deg):
    """Use the operator's measured 0° and 90° poses, including their direction."""
    if not all(math.isfinite(v) and 500 <= v <= 2500 for v in (up_us, wall_us)):
        raise ValueError("Save valid up and wall servo marks in the 500–2500 µs range")
    if abs(wall_us - up_us) < 50:
        raise ValueError("Up and wall marks are too close; position the servo at the wall pose")
    pulse = up_us + (wall_us - up_us) * angle_from_up_deg / 90.0
    if not 500 <= pulse <= 2500:
        raise ValueError("Wall-facing servo target exceeds 500–2500 µs; check saved marks")
    return pulse


def front_ccw_from_up(raw_pitch_deg, mode="staged"):
    """Keep the motor face at world 180° (thrust toward wall) after Flip-up."""
    if not math.isfinite(raw_pitch_deg) or not 0 <= raw_pitch_deg <= 90:
        raise ValueError("Raw IMU pitch outside 0–90° wall-tracking range")
    if mode not in ("staged", "both_wall"):
        raise ValueError("Unknown front-servo mode")
    if mode == "staged" and raw_pitch_deg <= 30:
        return 180.0 - 4.0 * raw_pitch_deg
    return 90.0 - raw_pitch_deg


def front_pulse_from_up_down(up_us, down_us, chassis_deg, mode="staged"):
    """Start at the 90° midpoint and compensate for chassis pitch."""
    if not all(math.isfinite(v) and 500 <= v <= 2500 for v in (up_us, down_us)):
        raise ValueError("Save valid front up/down servo marks")
    pulse = up_us + (down_us - up_us) * front_ccw_from_up(chassis_deg, mode) / 180.0
    if not 500 <= pulse <= 2500:
        raise ValueError("Front servo target exceeds 500–2500 µs")
    return pulse


class WallTracker:
    def __init__(self, rear_zero_us, front_zero_us, rear_wall_us,
                 front_wall_us, front_down_us, rear_firmware_zero_deg, front_firmware_zero_deg,
                 front_mode="staged", imu_zero_raw_deg=0.0):
        values = (rear_zero_us, front_zero_us, rear_wall_us, front_wall_us, front_down_us,
                  rear_firmware_zero_deg, front_firmware_zero_deg)
        if not all(math.isfinite(v) for v in values):
            raise ValueError("Non-finite wall-tracking calibration")
        pulse_from_marks(rear_zero_us, rear_wall_us, 90)
        if not 500 <= front_zero_us <= 2500:
            raise ValueError("Save a valid front up-facing pose")
        self.rear_zero_us, self.front_zero_us = rear_zero_us, front_zero_us
        self.rear_wall_us, self.front_wall_us = rear_wall_us, front_wall_us
        self.front_down_us = front_down_us
        self.rear_fw_zero, self.front_fw_zero = rear_firmware_zero_deg, front_firmware_zero_deg
        if front_mode not in ("staged", "both_wall"):
            raise ValueError("Unknown front-servo mode")
        if not 500 <= front_down_us <= 2500:
            raise ValueError("Save the front down-facing pose before tracking")
        for test_angle in (0, 30, 90):
            pulse_from_marks(rear_zero_us, rear_wall_us, 90 - test_angle)
            front_pulse_from_up_down(front_zero_us, front_down_us, test_angle, front_mode)
        if not math.isfinite(imu_zero_raw_deg):
            raise ValueError("Invalid IMU zero")
        self.front_mode = front_mode
        self.imu_zero_raw_deg = imu_zero_raw_deg
        self.rear_pct = self.front_pct = 0.0
        self.pflip = None          # (rear_pct, ramp_s, front_pct_by_degree[0..90]) when active
        self.pflip_start_s = 0.0
        self.last_client_s = time.monotonic()
        self.last_imu_s = time.monotonic()

    def heartbeat(self):
        self.last_client_s = time.monotonic()

    def set_pflip(self, rear_pct, ramp_s, front_table_pct):
        """Angle-based front thrust computed here on every IMU sample (no laptop in the loop).

        front_table_pct[i] is the front ESC % at chassis angle i degrees, i = 0..90.
        Both ESCs ease in from 0 over ramp_s seconds from this call.
        """
        table = [float(v) for v in front_table_pct]
        if len(table) != 91:
            raise ValueError("P flip-up table needs 91 values (0..90 degrees)")
        if not all(math.isfinite(v) and 0 <= v <= 100 for v in table + [float(rear_pct)]):
            raise ValueError("P flip-up ESC percentages must be 0–100")
        if not math.isfinite(ramp_s) or not 0 < ramp_s <= 10:
            raise ValueError("P flip-up ramp must be 0–10 s")
        self.pflip = (float(rear_pct), float(ramp_s), table)
        self.pflip_start_s = time.monotonic()
        self.heartbeat()

    def pflip_pct(self, control_theta_deg, now=None):
        rear_pct, ramp_s, table = self.pflip
        now = time.monotonic() if now is None else now
        ease = min(1.0, max(0.0, (now - self.pflip_start_s) / ramp_s))
        theta = min(90.0, max(0.0, control_theta_deg))
        i = min(89, int(theta))
        front = table[i] + (table[i + 1] - table[i]) * (theta - i)
        return rear_pct * ease, front * ease

    def set_thrust(self, rear_pct, front_pct):
        if self.pflip is not None:
            raise ValueError("manual thrust refused while P flip-up is running")
        if not all(math.isfinite(v) and 0 <= v <= 100 for v in (rear_pct, front_pct)):
            raise ValueError("ESC percentages must be 0–100")
        self.rear_pct, self.front_pct = rear_pct, front_pct
        self.heartbeat()

    def expired(self, now=None):
        now = time.monotonic() if now is None else now
        return now - self.last_client_s > .5 or now - self.last_imu_s > .25

    def command_for_pitch(self, raw_pitch_deg):
        theta_deg = self.imu_zero_raw_deg - raw_pitch_deg
        if not math.isfinite(theta_deg) or not ANGLE_MIN_DEG <= theta_deg <= ANGLE_MAX_DEG:
            raise ValueError("IMU angle outside -10° to 100° wall-tracking range")
        control_theta = min(90.0, max(0.0, theta_deg))
        rear_ccw = 90 - control_theta
        rear_pulse = pulse_from_marks(self.rear_zero_us, self.rear_wall_us, rear_ccw)
        front_pulse = front_pulse_from_up_down(self.front_zero_us, self.front_down_us,
                                               control_theta, self.front_mode)
        rear_fw = ((rear_pulse - 1500) * .150 - self.rear_fw_zero)
        front_fw = -((front_pulse - 1500) * .150 - self.front_fw_zero)
        if abs(rear_fw) > 270 or abs(front_fw) > 270:
            raise ValueError("Wall-facing servo command exceeds Teensy range")
        if self.pflip is not None:
            self.rear_pct, self.front_pct = self.pflip_pct(control_theta)
        self.last_imu_s = time.monotonic()
        return f"s {rear_fw:.4f} {front_fw:.4f} {self.rear_pct:.4f} {self.front_pct:.4f}\n".encode("ascii")

    def command_for_telemetry(self, line):
        parts = line.decode("ascii", "replace").strip().split(",")
        if len(parts) < 16 or parts[0] != "T":
            raise ValueError("Invalid Teensy telemetry")
        return self.command_for_pitch(float(parts[10]))
