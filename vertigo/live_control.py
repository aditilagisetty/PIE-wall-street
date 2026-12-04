"""Live IMU-driven control and separate manual thrust bench mode.

The Pi/Teensy watchdog remains independent of this laptop worker. Neither
class arms in its constructor or during connection.
"""
import csv
import math
from pathlib import Path
import threading
import time

import numpy as np

from .analytical_model import model
from .controller import Controller, desired_acceleration, desired_torque
from .hardware import HardwareError, physical_to_firmware

ESC_ARM_HOLD_S = 3.0

def imu_state(sample, previous, reference, filtered_rate=None):
    """Return measured pitch and a filtered pitch-difference rate in radians.

    The current 20 Hz firmware reports pitch but no gyro rate. A newer firmware
    may supply pitch_rate_dps; that value takes precedence when present.
    """
    angle = reference.chassis_angle(sample["pitch_deg"])
    if not math.isfinite(angle):
        raise HardwareError("IMU pitch is invalid")
    if "accel_g" in sample and not all(math.isfinite(x) for x in sample["accel_g"]):
        raise HardwareError("IMU acceleration is stale or invalid")
    gyro = sample.get("pitch_rate_dps", float("nan"))
    if math.isfinite(gyro):
        rate = reference.sign * gyro
    else:
        if previous is None:
            raise HardwareError("Waiting for a second IMU sample to estimate angular rate")
        dt = (sample["received_monotonic_ns"] - previous["received_monotonic_ns"]) * 1e-9
        if not .025 <= dt <= .15:
            raise HardwareError(f"IMU sample interval {dt:.3f}s is unsuitable for 20 Hz control")
        instant = (angle - reference.chassis_angle(previous["pitch_deg"])) / dt
        rate = instant if filtered_rate is None else .3 * instant + .7 * filtered_rate
    if not math.isfinite(rate) or abs(rate) > 400:
        raise HardwareError("IMU angular rate invalid or excessive")
    return np.radians([angle, rate]), rate


class LiveController:
    def __init__(self, link, calibration, config, curves, reference, log_path=None):
        if reference is None:
            raise HardwareError("Set and verify the IMU reference before live control")
        self.link, self.cal, self.c, self.curves = link, calibration, config.validate(), curves
        self.reference = reference
        self.cal.validate(config, link.zeros)
        if link.servo_only:
            raise HardwareError("Reconnect in powered mode; Teensy servo-only lock needs reboot")
        self.controller = Controller(config)
        self.state = "DISARMED"
        self.error = ""
        self.rows = []
        self.log_path = Path(log_path) if log_path else None
        self._stop = threading.Event()
        self._thread = None
        self._initial = None
        self._last_command = None
        self.epoch_s = None
        self.arming_until_s = None

    def _map(self, command):
        rear, front = np.degrees(command[[1, 3]])
        return (physical_to_firmware(rear, self.cal.rear, self.c, 1),
                physical_to_firmware(front, self.cal.front, self.c, -1),
                self.curves.rear.pulse_for_thrust(float(command[0] * self.c.F_max)),
                self.curves.front.pulse_for_thrust(float(command[2] * self.c.F_max)))

    def initialize(self):
        """Compute a feasible pose and move servos with ESCs disarmed."""
        self.link.assert_telemetry()
        sample = self.link.latest
        angle = self.reference.chassis_angle(sample["pitch_deg"])
        if not math.isfinite(angle) or abs(angle - self.c.start_angle_deg) > 5:
            raise HardwareError(f"Measured start angle {angle:.1f}° is more than 5° from requested {self.c.start_angle_deg:.1f}°")
        initial = self.controller.allocate(np.radians([angle, 0]), enforce_servo_rate=False).command
        rear, front, _, _ = self._map(initial)
        self.link.send_stop()
        current = self.link.latest["gimbal_deg"]
        self.link.send_servos(rear, front)
        timeout = max(abs(current[0] - rear), abs(current[1] - front)) / self.cal.firmware_speed_deg_s + 1.5
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.link.assert_telemetry()
            if max(abs(a-b) for a, b in zip(self.link.latest["gimbal_deg"], (rear, front))) < 1:
                time.sleep(.25)
                self._initial = initial
                self._last_command = initial.copy()
                self.state = "READY"
                return
            time.sleep(.05)
        raise HardwareError("Servo command estimate did not reach the starting pose")

    def start(self, authorized=False):
        if not authorized or self.state != "READY":
            raise HardwareError("Initialize and explicitly authorize live control")
        self.link.assert_telemetry()
        if time.monotonic() - self.link.last_rx > .15:
            raise HardwareError("Fresh IMU telemetry required before arming")
        if not all(math.isfinite(x) for x in self.link.latest["accel_g"]):
            raise HardwareError("Fresh IMU acceleration required before arming")
        self.link.arm_escs()
        self._stop.clear()
        self.arming_until_s = time.monotonic() + ESC_ARM_HOLD_S
        self.state = "ARMING"
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def stop(self):
        self._stop.set()
        try: self.link.send_stop()
        except HardwareError as exc: self.error = str(exc)
        if self._thread and self._thread is not threading.current_thread():
            self._thread.join(timeout=.6)
        if self.state != "ABORT": self.state = "DISARMED"
        self._save()

    def _save(self):
        if self.log_path and self.rows:
            self.log_path.parent.mkdir(parents=True, exist_ok=True)
            with self.log_path.open("w", newline="") as file:
                writer = csv.DictWriter(file, self.rows[0].keys())
                writer.writeheader()
                writer.writerows(self.rows)

    def _abort(self, error):
        self.error = str(error)
        self.state = "ABORT"
        self._stop.set()
        try: self.link.send_stop()
        except HardwareError: pass
        self._save()

    def _run(self):
        try:
            rear, front, _, _ = self._map(self._initial)
            while not self._stop.is_set() and time.monotonic() < self.arming_until_s:
                self.link.assert_telemetry()
                if not self.link.latest["armed"]:
                    raise HardwareError("Teensy disarmed during ESC minimum-pulse hold")
                self.link.send_actuators(rear, front, 1000, 1000)
                self._stop.wait(.1)
            if self._stop.is_set():
                return
            self.epoch_s = time.monotonic()
            self.state = "RUNNING"
        except Exception as error:
            self._abort(error)
            return
        previous = None
        filtered_rate = None
        last_sample_ns = None
        last_iteration_s = None
        while not self._stop.is_set():
            now = time.monotonic()
            try:
                if now - self.epoch_s >= self.c.duration:
                    self.link.send_stop()
                    self.state = "COMPLETE"
                    self._save()
                    return
                self.link.assert_telemetry()
                sample = self.link.latest
                if not sample["armed"]:
                    raise HardwareError("Teensy ESC arm was lost")
                if last_sample_ns == sample["received_monotonic_ns"]:
                    # The Pi bridge and laptop timer are not phase locked.
                    # Process each fresh telemetry frame once, without building
                    # a backlog of stale 50 ms commands.
                    if now - self.link.last_rx > .15:
                        raise HardwareError("No fresh IMU sample for 150 ms")
                    self._stop.wait(.002)
                    continue
                if now - sample["received_monotonic_ns"] * 1e-9 > .15:
                    raise HardwareError("IMU measurement is stale")
                if last_iteration_s is not None and now - last_iteration_s > max(.15, 2 * self.c.control_dt):
                    raise HardwareError("Control stream missed more than two IMU samples")
                if last_iteration_s is not None and now - last_iteration_s < .9 * self.c.control_dt:
                    self._stop.wait(.002)
                    continue
                if not all(math.isfinite(x) for x in sample["accel_g"]):
                    raise HardwareError("IMU acceleration is stale or invalid")
                if previous is None:
                    # First interval keeps the ESC at its arming minimum.
                    state = np.radians([self.reference.chassis_angle(sample["pitch_deg"]), 0])
                    rate = 0.0
                    rear, front, _, _ = self._map(self._initial)
                    self.link.send_actuators(rear, front, 1000, 1000)
                else:
                    state, rate = imu_state(sample, previous, self.reference, filtered_rate)
                    filtered_rate = rate
                    angle = math.degrees(state[0])
                    if not 5 < angle < 85 or abs(angle - self.c.end_angle_deg) > 25:
                        raise HardwareError(f"Chassis angle {angle:.1f}° outside live experiment limits")
                    allocation = self.controller.allocate(state, self._last_command)
                    if allocation.execution_ms > 0.5 * self.c.control_dt * 1000:
                        raise HardwareError(f"Optimizer took {allocation.execution_ms:.1f} ms")
                    command = allocation.command
                    rear, front, rear_us, front_us = self._map(command)
                    out = model(state, command, self.c)
                    if not np.all(np.isfinite(out.forces)) or np.min(out.forces - [self.c.Fw_min, self.c.Nf_min]) < -1e-5:
                        raise HardwareError("Predicted contact constraint violated")
                    self.link.send_actuators(rear, front, rear_us, front_us)
                    self._last_command = command.copy()
                    self.rows.append(dict(monotonic_ns=time.monotonic_ns(), elapsed_s=now-self.epoch_s,
                        sample_interval_s=(now-last_iteration_s if last_iteration_s is not None else float("nan")),
                        teensy_time_ms=sample["time_ms"], raw_pitch_deg=sample["pitch_deg"],
                        measured_angle_deg=angle, chassis_rate_deg_s=rate,
                        raw_pitch_rate_dps=sample.get("pitch_rate_dps", float("nan")),
                        rate_source=("gyro-derived pitch rate" if math.isfinite(sample.get("pitch_rate_dps", float("nan")))
                                     else "filtered pitch difference"),
                        target_deg=self.c.end_angle_deg,
                        rear_servo_command_deg=math.degrees(command[1]),
                        front_servo_command_deg=math.degrees(command[3]),
                        rear_thrust_command_N=command[0]*self.c.F_max,
                        front_thrust_command_N=command[2]*self.c.F_max,
                        rear_esc_us=rear_us, front_esc_us=front_us,
                        teensy_armed=sample["armed"],
                        teensy_esc_pct_rear=sample["esc_pct"][0],
                        teensy_esc_pct_front=sample["esc_pct"][1],
                        predicted_wall_N=out.forces[0], predicted_floor_N=out.forces[1],
                        desired_accel_rad_s2=desired_acceleration(state,self.c,self.controller.Kp,self.controller.Kd),
                        predicted_accel_rad_s2=out.acceleration,
                        desired_torque_Nm=desired_torque(state,self.c,self.controller.Kp,self.controller.Kd),
                        predicted_torque_Nm=out.Q, solver_ms=allocation.execution_ms,
                        objective=allocation.objective))
                previous = sample
                last_sample_ns = sample["received_monotonic_ns"]
                if time.monotonic() - now > self.c.control_dt:
                    raise HardwareError(f"Control calculation exceeded {1000*self.c.control_dt:.0f} ms")
                last_iteration_s = now
            except Exception as error:
                self._abort(error)
                return


class ManualThrust:
    """Two independent thrust sliders; holds current servo pose, never optimizes."""
    def __init__(self, link, curves, max_thrust_N=14.715):
        self.link, self.curves = link, curves
        self.max_thrust_N = min(max_thrust_N, 14.715)
        self.targets = (0.0, 0.0)
        self.state = "DISARMED"
        self.error = ""
        self._stop = threading.Event()
        self._thread = None
        self._lock = threading.Lock()
        self.arming_until_s = None

    def set_targets(self, rear_N, front_N):
        if not all(math.isfinite(x) and 0 <= x <= self.max_thrust_N for x in (rear_N, front_N)):
            raise HardwareError("Manual thrust outside calibrated hard limit")
        # Interpolation fails if the bench curve ends before the hard limit.
        self.curves.rear.pulse_for_thrust(rear_N)
        self.curves.front.pulse_for_thrust(front_N)
        with self._lock: self.targets = (rear_N, front_N)

    def start(self, authorized=False):
        if not authorized or self.state != "DISARMED":
            raise HardwareError("Explicitly authorize a stopped manual thrust session")
        if any(self.targets):
            raise HardwareError("Set both thrust sliders to zero before arming")
        self.link.assert_telemetry()
        self.link.arm_escs()
        self._stop.clear()
        self.arming_until_s = time.monotonic() + ESC_ARM_HOLD_S
        self.state = "ARMING"
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def stop(self):
        self._stop.set()
        with self._lock: self.targets = (0.0, 0.0)
        try: self.link.send_stop()
        except HardwareError as exc: self.error = str(exc)
        if self._thread and self._thread is not threading.current_thread():
            self._thread.join(timeout=.6)
        if self.state != "ABORT": self.state = "DISARMED"

    def _run(self):
        try:
            while not self._stop.is_set() and time.monotonic() < self.arming_until_s:
                self.link.assert_telemetry()
                if not self.link.latest["armed"]:
                    raise HardwareError("Teensy disarmed during ESC minimum-pulse hold")
                self.link.send_actuators(*self.link.latest["gimbal_deg"], 1000, 1000)
                self._stop.wait(.1)
            if self._stop.is_set(): return
            self.state = "RUNNING"
        except Exception as error:
            self.error = str(error)
            self.state = "ABORT"
            try: self.link.send_stop()
            except HardwareError: pass
            return
        while not self._stop.is_set():
            try:
                self.link.assert_telemetry()
                if not self.link.latest["armed"]:
                    raise HardwareError("Teensy ESC arm was lost")
                with self._lock: rear, front = self.targets
                rear_us = self.curves.rear.pulse_for_thrust(rear)
                front_us = self.curves.front.pulse_for_thrust(front)
                gimbal = self.link.latest["gimbal_deg"]
                self.link.send_actuators(*gimbal, rear_us, front_us)
                self._stop.wait(.05)
            except Exception as error:
                self.error = str(error)
                self.state = "ABORT"
                self._stop.set()
                try: self.link.send_stop()
                except HardwareError: pass
                return
