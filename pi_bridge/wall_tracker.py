"""Pi-local IMU pitch to wall-normal servo commands; no motor arming here."""
import math
import time

ANGLE_MIN_DEG = -10.0
ANGLE_MAX_DEG = 100.0
FRONT_STAGE_END_DEG = {"staged": 30.0, "staged_35": 35.0, "staged_45": 45.0}
BACKOUT_START_OFFSET_DEG = 180.0   # rear at chassis 90°: up mark + 180°
BACKOUT_GROUND_US = 2400.0         # rear at chassis 0° (on the ground)
BACKOUT_FRONT_CCW_DEG = 70.0       # front: wall-facing + 70° CCW at every angle (≈ prop pointing straight up)
GIMBAL_DEG_PER_US = 0.150
TRACK_MODES = ("staged", "staged_35", "staged_45", "both_wall", "backout", "softfall", "climb")
CLIMB_MAX_DEG = 90.0               # wall climb: 0° = both props push into the wall, 90° = both push straight up
CLIMB_MIN_CHASSIS_DEG = 60.0       # below this it cannot be on the wall: HOLD is refused (stray key press)
CLIMB_CHASSIS_DEG = 90.0           # wall climb: aim as if the chassis is always flat on the wall (the IMU reads low after a flip)
FLIPDOWN_READS_DEG = (82.0, 98.0)  # climb -> soft fall only while the IMU reads about vertical; that reading becomes 90°
FLIPDOWN_REAR_OFF_S = 0.8          # rear prop spins down this long before its servo swings round
FLIPDOWN_REAR_DPS = 120.0
FLIPDOWN_SETTLE_S = 0.4
CLIMB_STEER_MAX_DEG = 20.0         # wall climb: biggest front-wheel steering angle, + = left
CLIMB_RATE_DPS = 60.0              # wall climb: both gimbals glide to a new angle together at this rate
SOFTFALL_TRIGGER_DEG = 80.0       # soft fall: below this chassis angle both gimbals switch
SOFTFALL_REAR_CUT_DEG = 80.0      # soft fall: once the rear is pulling, below this angle it turns off for good
SOFTFALL_TIP_DPS = 8.0             # soft fall: once the rear is pulling, falling faster than this...
SOFTFALL_TIP_HOLD_S = 0.02         # ...for this long starts the front's fall tracking early (Teensy only; else at the trigger)
SOFTFALL_OFF_DEG = 10.0           # soft fall: at or below this chassis angle both motors stop
SOFTFALL_START_FRONT_CCW_DEG = 72.0  # soft fall on the wall: front = wall-facing + 72° CCW
SOFTFALL_FRONT_CCW_DEG = 85.0     # soft fall once tipping: front = wall-facing + 85° CCW, followed all the way down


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


def backout_rear_target_pulse(up_us, wall_us, chassis_deg):
    """Rear up mark + 180° at chassis 90°, straight line to BACKOUT_GROUND_US at 0°."""
    if not math.isfinite(chassis_deg) or not 0 <= chassis_deg <= 90:
        raise ValueError("Invalid wall-backout chassis angle")
    start_us = up_us + BACKOUT_START_OFFSET_DEG / GIMBAL_DEG_PER_US
    return start_us + (BACKOUT_GROUND_US - start_us) * (90.0 - chassis_deg) / 90.0


def backout_rear_pulse(up_us, wall_us, chassis_deg):
    """Same as the target; refuse if the starting pose is outside the servo range."""
    start_us = backout_rear_target_pulse(up_us, wall_us, 90)
    if not 500 <= start_us <= 2500:
        raise ValueError(f"Rear wall-backout start {start_us:.0f} µs (up + 180°) is outside "
                         "500–2500 µs; check the rear up mark")
    return backout_rear_target_pulse(up_us, wall_us, chassis_deg)


def away_rear_pulse(up_us, wall_us, chassis_deg):
    """Rear thrust pulling away from the wall: wall-facing + 180° (world-fixed)."""
    pulse = (pulse_from_marks(up_us, wall_us, 90.0 - chassis_deg)
             + BACKOUT_START_OFFSET_DEG / GIMBAL_DEG_PER_US)
    if not 500 <= pulse <= 2500:
        raise ValueError(f"Rear pull-away target {pulse:.0f} µs is outside 500–2500 µs")
    return pulse


def rear_pulse_for_mode(up_us, wall_us, chassis_deg, mode, climb_deg=0.0):
    if mode == "climb":               # thrust turned climb_deg from into-the-wall toward up
        return pulse_from_marks(up_us, wall_us, 90.0 - CLIMB_CHASSIS_DEG + climb_deg)
    if mode == "softfall":            # before the switch: pulling away from the wall
        return away_rear_pulse(up_us, wall_us, max(chassis_deg, SOFTFALL_TRIGGER_DEG))
    if mode == "softfall_down":       # after the switch: rear is off and its servo stays put
        return away_rear_pulse(up_us, wall_us, SOFTFALL_TRIGGER_DEG)
    if mode == "backout":
        return backout_rear_pulse(up_us, wall_us, chassis_deg)
    return pulse_from_marks(up_us, wall_us, 90.0 - chassis_deg)


def front_ccw_from_up(raw_pitch_deg, mode="staged", climb_deg=0.0):
    """Keep the motor face at world 180° (thrust toward wall) after Flip-up."""
    if not math.isfinite(raw_pitch_deg) or not 0 <= raw_pitch_deg <= 90:
        raise ValueError("Raw IMU pitch outside 0–90° wall-tracking range")
    if mode not in (*TRACK_MODES, "softfall_down"):
        raise ValueError("Unknown front-servo mode")
    if mode == "climb":               # same thrust direction as the rear
        return 90.0 - CLIMB_CHASSIS_DEG + climb_deg
    if mode == "softfall_down":
        return 90.0 - raw_pitch_deg + SOFTFALL_FRONT_CCW_DEG     # follows the angle: fixed direction in the room
    if mode == "softfall":            # soft fall on the wall, before the switch
        return 90.0 - raw_pitch_deg + SOFTFALL_START_FRONT_CCW_DEG
    if mode == "backout":
        # Wall-facing (90° - chassis) plus a constant CCW offset, so the prop
        # keeps one world direction (straight up) while the chassis comes down.
        return 90.0 - raw_pitch_deg + BACKOUT_FRONT_CCW_DEG
    if mode in FRONT_STAGE_END_DEG:
        transition_end = FRONT_STAGE_END_DEG[mode]
        if raw_pitch_deg <= transition_end:
            # Start down-facing at chassis 0°, meet the wall-facing target
            # (90° - chassis pitch) continuously at the selected angle.
            return 180.0 - (90.0 + transition_end) * raw_pitch_deg / transition_end
    return 90.0 - raw_pitch_deg


def front_pulse_from_up_down(up_us, down_us, chassis_deg, mode="staged", climb_deg=0.0):
    """Start at the 90° midpoint and compensate for chassis pitch."""
    if not all(math.isfinite(v) and 500 <= v <= 2500 for v in (up_us, down_us)):
        raise ValueError("Save valid front up/down servo marks")
    pulse = up_us + (down_us - up_us) * front_ccw_from_up(chassis_deg, mode, climb_deg) / 180.0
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
        if front_mode not in TRACK_MODES:
            raise ValueError("Unknown front-servo mode")
        if not 500 <= front_down_us <= 2500:
            raise ValueError("Save the front down-facing pose before tracking")
        for test_angle in (0, 30, 45, 90):
            rear_pulse_for_mode(rear_zero_us, rear_wall_us, test_angle, front_mode)
            front_pulse_from_up_down(front_zero_us, front_down_us, test_angle, front_mode)
            if front_mode == "softfall":
                front_pulse_from_up_down(front_zero_us, front_down_us, test_angle, "softfall_down")
                rear_pulse_for_mode(rear_zero_us, rear_wall_us, test_angle, "softfall_down")
            if front_mode == "climb":
                front_pulse_from_up_down(front_zero_us, front_down_us, test_angle, front_mode, CLIMB_MAX_DEG)
                rear_pulse_for_mode(rear_zero_us, rear_wall_us, test_angle, front_mode, CLIMB_MAX_DEG)
        if not math.isfinite(imu_zero_raw_deg):
            raise ValueError("Invalid IMU zero")
        self.front_mode = front_mode
        self.imu_zero_raw_deg = imu_zero_raw_deg
        self.rear_pct = self.front_pct = 0.0
        self.climb_target_deg = self.climb_deg = 0.0   # wall climb always starts pushing into the wall
        self.climb_step_s = time.monotonic()
        self.track_sent_mode = None    # front_mode of the last "k" line sent to the Teensy
        self.steer_deg = 0.0           # front wheels, + = left; only wall climb may change it
        self.flipdown_requested = False
        self.flipdown = False          # climb -> soft fall poses, until front_mode becomes "softfall"
        self.climb_rear_deg = 0.0      # rear's own angle during that (else it equals climb_deg)
        self.flipdown_rear_off_s = None
        self.flipdown_posed_s = None
        self.climb_requested = False   # set by the bridge, done on the next IMU sample
        self.climb_note = None         # "active" or "refused: ..." for the laptop
        self.pflip = None          # (rear_pct, ramp_s, front_pct_by_degree[0..90]) when active
        self.pflip_start_s = 0.0
        self.softfall = None       # (front, rear, front_ramp, rear_ramp, final_front, final_ramp, final_delay, rear_hold)
        self.softfall_start_s = 0.0
        self.softfall_switch_s = None
        self.softfall_rear_cut = False
        self.softfall_on_teensy = False   # set once the "f" line is built: the Teensy runs it
        self.last_client_s = time.monotonic()
        self.last_imu_s = time.monotonic()

    def heartbeat(self):
        self.last_client_s = time.monotonic()

    def set_steer(self, steer_deg):
        """Front-wheel steering while on the wall; straight ahead in every other mode."""
        if self.front_mode != "climb" or self.flipdown:
            raise ValueError("steering works only during wall climb")
        if not math.isfinite(steer_deg) or abs(steer_deg) > CLIMB_STEER_MAX_DEG:
            raise ValueError(f"steering must be within ±{CLIMB_STEER_MAX_DEG:g}°")
        self.steer_deg = steer_deg

    def set_climb_angle(self, climb_deg):
        """Wall climb: turn both thrusts this far from into-the-wall toward straight up."""
        if self.front_mode != "climb":
            raise ValueError("Start wall climb first")
        if self.flipdown:
            raise ValueError("flip down is running")
        if not math.isfinite(climb_deg) or not 0 <= climb_deg <= CLIMB_MAX_DEG:
            raise ValueError(f"climb angle must be 0–{CLIMB_MAX_DEG:g}°")
        self.climb_target_deg = climb_deg

    def _flip_to_climb(self, theta_deg):
        """P flip-up -> wall climb without disarming: same gimbal pose (both into the wall), same thrust."""
        self.climb_requested = False
        if self.front_mode not in FRONT_STAGE_END_DEG or self.pflip is None:
            self.climb_note = "refused: P flip-up is not running"
            return
        if theta_deg < CLIMB_MIN_CHASSIS_DEG:
            self.climb_note = f"refused: chassis is at {theta_deg:.0f}°, needs {CLIMB_MIN_CHASSIS_DEG:g}°"
            return
        try:
            for angle in (0, 45, 90):
                for climb in (0.0, CLIMB_MAX_DEG):
                    rear_pulse_for_mode(self.rear_zero_us, self.rear_wall_us, angle, "climb", climb)
                    front_pulse_from_up_down(self.front_zero_us, self.front_down_us, angle, "climb", climb)
        except ValueError as error:
            self.climb_note = f"refused: {error}"
            return
        self.climb_deg = self.climb_target_deg = 0.0
        self.climb_step_s = time.monotonic()
        self.pflip = None                # rear_pct and front_pct keep their last values
        self.front_mode = "climb"
        self.climb_note = "active"

    def _start_flipdown(self, reading_deg):
        """Wall climb -> soft fall start pose, motors still running. The laptop ramps the thrusts."""
        self.flipdown_requested = False
        lo, hi = FLIPDOWN_READS_DEG
        if self.front_mode != "climb" or self.flipdown:
            self.climb_note = "flipdown refused: wall climb is not running"
        elif not lo <= reading_deg <= hi:
            self.climb_note = f"flipdown refused: IMU reads {reading_deg:.0f}°, needs {lo:g}–{hi:g}° (robot upright on the wall)"
        else:
            try:
                for angle in (0, 45, 90):
                    for mode in ("softfall", "softfall_down"):
                        rear_pulse_for_mode(self.rear_zero_us, self.rear_wall_us, angle, mode)
                        front_pulse_from_up_down(self.front_zero_us, self.front_down_us, angle, mode)
            except ValueError as error:
                self.climb_note = f"flipdown refused: {error}"
                return
            self.flipdown = True
            self.steer_deg = 0.0
            self.climb_target_deg = SOFTFALL_START_FRONT_CCW_DEG
            self.climb_note = "flipdown started"

    def _step_flipdown(self, reading_deg, dt, now):
        """Swing the rear round only once its motor has been off a while; then hand over to soft fall."""
        if self.rear_pct > 0:
            self.flipdown_rear_off_s = None
        elif self.flipdown_rear_off_s is None:
            self.flipdown_rear_off_s = now
        # the rear's soft fall pose, in this mode's degrees
        target = ((away_rear_pulse(self.rear_zero_us, self.rear_wall_us, 90.0) - self.rear_zero_us)
                  / (self.rear_wall_us - self.rear_zero_us) * 90.0)
        if self.flipdown_rear_off_s is not None and now - self.flipdown_rear_off_s >= FLIPDOWN_REAR_OFF_S:
            step = FLIPDOWN_REAR_DPS * dt
            self.climb_rear_deg += min(step, max(-step, target - self.climb_rear_deg))
        if self.climb_rear_deg != target or self.climb_deg != self.climb_target_deg:
            self.flipdown_posed_s = None
            return
        if self.flipdown_posed_s is None:
            self.flipdown_posed_s = now
        lo, hi = FLIPDOWN_READS_DEG
        if now - self.flipdown_posed_s >= FLIPDOWN_SETTLE_S and lo <= reading_deg <= hi:
            self.imu_zero_raw_deg += 90.0 - reading_deg   # upright on the wall now = 90° for the fall
            self.flipdown = False
            self.front_mode = "softfall"
            self.climb_note = "flipdown ready"

    def step_climb(self, now=None):
        now = time.monotonic() if now is None else now
        dt = min(.1, max(0.0, now - self.climb_step_s))
        step = CLIMB_RATE_DPS * dt
        self.climb_step_s = now
        self.climb_deg += min(step, max(-step, self.climb_target_deg - self.climb_deg))
        if not self.flipdown:
            self.climb_rear_deg = self.climb_deg
        return dt

    def set_pflip(self, rear_pct, ramp_s, front_table_pct):
        """Angle-based front thrust computed here on every IMU sample (no laptop in the loop).

        front_table_pct[i] is the front ESC % at chassis angle i degrees, i = 0..90.
        Both ESCs ease in from 0 over ramp_s seconds from this call.
        """
        if self.front_mode in ("backout", "softfall", "climb"):
            raise ValueError("P flip-up is not available in this mode")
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

    def set_softfall(self, front_pct, rear_pct, front_ramp_s, rear_ramp_s, final_front_pct, final_ramp_s,
                     final_delay_s, rear_hold_s):
        """Check and store the soft fall (reverse flip-up) settings.

        The Teensy runs it on every IMU sample, from the line that
        teensy_softfall_command builds. softfall_pct and command_for_pitch below
        are the reference the firmware's softFallStep must match; the tests
        compare the two.

        On the wall the front faces the wall and the rear pulls away from it:
        front eases 0 -> front_pct over front_ramp_s, then rear 0 -> rear_pct
        over rear_ramp_s. The first sample with the chassis below
        SOFTFALL_TRIGGER_DEG latches the gimbal switch: the rear servo holds
        still and the front turns to its second pose. Thrust does not wait for
        it: final_delay_s after the rear starts ramping, the front ramps to
        final_front_pct over final_ramp_s. The rear holds rear_pct for rear_hold_s
        after its ramp, then goes to 0; it goes to 0 earlier, for good, as soon as the
        chassis tips below SOFTFALL_REAR_CUT_DEG. Ends at SOFTFALL_OFF_DEG or STOP.
        """
        if self.front_mode != "softfall":
            raise ValueError("Start soft-fall tracking first")
        if self.pflip is not None or self.softfall is not None:
            raise ValueError("An automatic sequence is already running")
        values = [float(v) for v in (front_pct, rear_pct, front_ramp_s, rear_ramp_s,
                                     final_front_pct, final_ramp_s, final_delay_s, rear_hold_s)]
        if not all(math.isfinite(v) for v in values):
            raise ValueError("Non-finite soft-fall setting")
        if not all(0 <= values[i] <= 100 for i in (0, 1, 4)):
            raise ValueError("Soft-fall ESC percentages must be 0–100")
        if not all(0 < values[i] <= 10 for i in (2, 3, 5)):
            raise ValueError("Soft-fall ramps must be 0–10 s")
        if not (0 <= values[6] <= 10 and 0 <= values[7] <= 10):
            raise ValueError("Soft-fall delay and rear hold must be 0–10 s")
        self.softfall = tuple(values)
        self.softfall_start_s = time.monotonic()
        self.softfall_switch_s = None
        self.softfall_rear_cut = False
        self.heartbeat()

    def gimbal_fw(self, control_theta, mode):
        """(rear, front) gimbal targets in firmware degrees, the units of the Teensy "s" command."""
        rear_pulse = rear_pulse_for_mode(self.rear_zero_us, self.rear_wall_us, control_theta, mode,
                                         self.climb_rear_deg)
        front_pulse = front_pulse_from_up_down(self.front_zero_us, self.front_down_us, control_theta, mode,
                                               self.climb_deg)
        rear_fw = (rear_pulse - 1500) * GIMBAL_DEG_PER_US - self.rear_fw_zero
        front_fw = -((front_pulse - 1500) * GIMBAL_DEG_PER_US - self.front_fw_zero)
        return rear_fw, front_fw

    def _straight_gimbal_line(self, servo, mode, lo_deg, hi_deg=90.0):
        """(a, b) with target = a + b * angle for angle in [lo_deg, hi_deg]; refuses a path that is not straight."""
        def at(angle):
            return self.gimbal_fw(angle, mode)[servo]
        v_lo, v_hi = at(lo_deg), at(hi_deg)
        b = (v_hi - v_lo) / (hi_deg - lo_deg)
        a = v_hi - hi_deg * b
        for angle in (lo_deg + (hi_deg - lo_deg) * f for f in (.25, .5, .75)):
            if abs(at(angle) - (a + b * angle)) > 1e-6:
                raise ValueError("gimbal path is not a straight line; the Teensy cannot run it")
        if max(abs(v_lo), abs(v_hi)) > 270:
            raise ValueError("Wall-facing servo command exceeds Teensy range")
        return a, b

    def teensy_track_command(self):
        """The Teensy "k" line for the current mode: in flip-up it aims both gimbals on every IMU sample.

        Same targets as command_for_pitch, as straight lines. Empty "k" hands the gimbals back to "s".
        """
        if self.front_mode not in FRONT_STAGE_END_DEG:
            return b"k\n"
        end = FRONT_STAGE_END_DEG[self.front_mode]
        numbers = (self.imu_zero_raw_deg, end,
                   *self._straight_gimbal_line(0, self.front_mode, 0.0),
                   *self._straight_gimbal_line(1, self.front_mode, 0.0, end),
                   *self._straight_gimbal_line(1, self.front_mode, end))
        return ("k " + " ".join(f"{v:.6f}" for v in numbers) + "\n").encode("ascii")

    def teensy_softfall_command(self, dry=False):
        """The Teensy "f" line that runs the soft fall stored by set_softfall.

        The Teensy steps it on every IMU sample (400 Hz) instead of this tracker
        stepping it on every 50 Hz telemetry line. Each gimbal target is sent as
        a straight line in firmware degrees, worked out here from the saved marks
        with the functions command_for_pitch uses. Before the switch the rear
        holds the angle at or above SOFTFALL_TRIGGER_DEG; the other lines hold
        it inside 0-90°. From here on command_for_telemetry answers each
        telemetry line with the heartbeat "h" only.
        """
        if self.softfall is None:
            raise ValueError("Set the soft fall first")
        numbers = [1.0 if dry else 0.0, self.imu_zero_raw_deg,
                   SOFTFALL_TRIGGER_DEG, SOFTFALL_REAR_CUT_DEG, SOFTFALL_OFF_DEG,
                   *self._straight_gimbal_line(0, "softfall", SOFTFALL_TRIGGER_DEG),
                   *self._straight_gimbal_line(0, "softfall_down", 0.0),
                   *self._straight_gimbal_line(1, "softfall", 0.0),
                   *self._straight_gimbal_line(1, "softfall_down", 0.0),
                   *self.softfall, SOFTFALL_TIP_DPS, SOFTFALL_TIP_HOLD_S]
        self.softfall_on_teensy = True
        return ("f " + " ".join(f"{v:.6f}" for v in numbers) + "\n").encode("ascii")

    def softfall_pct(self, theta_deg, now=None):
        """(rear %, front %) at time now; latches the gimbal switch below SOFTFALL_TRIGGER_DEG.

        Thrust is time-based: front 0 -> front_pct, then rear 0 -> rear_pct, then
        front front_pct -> final_front_pct starting final_delay_s after the rear ramp
        starts. The angle switch only moves the gimbals.
        """
        (front_pct, rear_pct, front_ramp_s, rear_ramp_s,
         final_front_pct, final_ramp_s, final_delay_s, rear_hold_s) = self.softfall
        now = time.monotonic() if now is None else now
        t = max(0.0, now - self.softfall_start_s)
        front = front_pct * min(1.0, t / front_ramp_s)
        rear = rear_pct * min(1.0, max(0.0, (t - front_ramp_s) / rear_ramp_s))
        if t >= front_ramp_s + rear_ramp_s + rear_hold_s:
            rear = 0.0                 # rear off after holding rear_pct for rear_hold_s
        if t > front_ramp_s and theta_deg < SOFTFALL_REAR_CUT_DEG:
            self.softfall_rear_cut = True      # it is tipping: stop pushing it outward
        if self.softfall_rear_cut:
            rear = 0.0
        k = min(1.0, max(0.0, (t - front_ramp_s - final_delay_s) / final_ramp_s))
        front += (final_front_pct - front_pct) * k
        if self.softfall_switch_s is None and theta_deg < SOFTFALL_TRIGGER_DEG:
            self.softfall_switch_s = now
        return rear, front

    def set_thrust(self, rear_pct, front_pct):
        if self.pflip is not None:
            raise ValueError("manual thrust refused while P flip-up is running")
        if self.softfall is not None:
            raise ValueError("manual thrust refused while soft fall is running")
        if not all(math.isfinite(v) and 0 <= v <= 100 for v in (rear_pct, front_pct)):
            raise ValueError("ESC percentages must be 0–100")
        if self.flipdown:
            rear_pct = min(rear_pct, self.rear_pct)      # the rear may only go down while it is being turned round
        self.rear_pct, self.front_pct = rear_pct, front_pct
        self.heartbeat()

    def expired(self, now=None):
        now = time.monotonic() if now is None else now
        return now - self.last_client_s > .5 or now - self.last_imu_s > .25

    def command_for_pitch(self, raw_pitch_deg):
        theta_deg = self.imu_zero_raw_deg - raw_pitch_deg
        if self.front_mode == "climb" and math.isfinite(theta_deg):
            reading_deg = theta_deg
            if self.flipdown_requested:
                self._start_flipdown(reading_deg)
            theta_deg = CLIMB_CHASSIS_DEG      # the operator said it is on the wall: no IMU drift in aim or cutoffs
        if not math.isfinite(theta_deg) or not ANGLE_MIN_DEG <= theta_deg <= ANGLE_MAX_DEG:
            raise ValueError("IMU angle outside -10° to 100° wall-tracking range")
        control_theta = min(90.0, max(0.0, theta_deg))
        if self.climb_requested:
            self._flip_to_climb(theta_deg)
        front_mode = self.front_mode
        if self.softfall is not None:
            if theta_deg <= SOFTFALL_OFF_DEG:     # the bridge turns this into an immediate STOP
                raise ValueError(f"soft fall finished: {theta_deg:.1f}° is at or below "
                                 f"{SOFTFALL_OFF_DEG:g}°, both motors off")
            self.rear_pct, self.front_pct = self.softfall_pct(theta_deg)
            if self.softfall_switch_s is not None:
                front_mode = "softfall_down"
        if front_mode == "climb":
            dt = self.step_climb()
            if self.flipdown:
                self._step_flipdown(reading_deg, dt, time.monotonic())
        rear_fw, front_fw = self.gimbal_fw(control_theta, front_mode)
        if abs(rear_fw) > 270 or abs(front_fw) > 270:
            raise ValueError("Wall-facing servo command exceeds Teensy range")
        if self.pflip is not None:
            self.rear_pct, self.front_pct = self.pflip_pct(control_theta)
        self.last_imu_s = time.monotonic()
        # The fifth Teensy `s` field is front-wheel steering: straight ahead
        # except while the operator steers during wall climb.
        # Teensy applies its separately saved left/right steering trims.
        return (f"s {rear_fw:.4f} {front_fw:.4f} {self.rear_pct:.4f} "
                f"{self.front_pct:.4f} {self.steer_deg if self.front_mode == 'climb' else 0.0:.4f}\n").encode("ascii")

    def command_for_telemetry(self, line):
        parts = line.decode("ascii", "replace").strip().split(",")
        if len(parts) < 16 or parts[0] != "T":
            raise ValueError("Invalid Teensy telemetry")
        if self.softfall_on_teensy:
            # The Teensy steps soft fall itself and checks the angle; keep its
            # watchdog fed while the laptop heartbeat and the IMU are live.
            if not math.isfinite(float(parts[10])):
                raise ValueError("IMU pitch unavailable")
            self.last_imu_s = time.monotonic()
            return b"h\n"
        command = self.command_for_pitch(float(parts[10]))
        if self.track_sent_mode != self.front_mode:
            # entering flip-up, or leaving it: tell the Teensy who aims the gimbals
            if self.front_mode in FRONT_STAGE_END_DEG or self.track_sent_mode in FRONT_STAGE_END_DEG:
                command = self.teensy_track_command() + command
            self.track_sent_mode = self.front_mode
        return command
