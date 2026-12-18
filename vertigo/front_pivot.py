"""Front-prop-only bench control through the existing Pi and Teensy protocol.

The Teensy firmware has a shared ESC arm state. Every command made here holds
the rear ESC at its minimum 1000 µs pulse; disconnect rear motor power for a
true one-propeller experiment.
"""
import math
import threading
import time

from .config import Config
from .hardware import HardwareError, physical_to_firmware
from .thrust import HARD_MAX_THRUST_N


class FrontPivotControl:
    ARM_HOLD_S = 3.0

    def __init__(self, link, calibration, front_curve, config=None):
        self.link = link
        self.config = config or Config()
        self.calibration = calibration.validate(self.config, link.zeros)
        self.front_curve = front_curve
        link.assert_telemetry()
        if link.servo_only or link.servo_only_confirmed:
            raise HardwareError("Teensy is in servo-only mode; reboot it before a powered test")
        if link.latest["armed"]:
            raise HardwareError("Stop and reconnect with ESCs disarmed")
        self.rear_hold_firmware_deg = float(link.latest["gimbal_deg"][0])
        self.front_angle_deg = self._angle_from_firmware(float(link.latest["gimbal_deg"][1]))
        self.front_thrust_N = 0.0
        self.state = "DISARMED"
        self.error = ""
        self.arming_until_s = None
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = None

    def _angle_from_firmware(self, command_deg):
        cal = self.calibration.front
        # Front firmware direction is -1. This is the inverse of
        # physical_to_firmware; there is no extra 180-degree thrust offset.
        pulse = 1500 + (cal.firmware_zero_deg - command_deg) / self.config.deg_per_us
        relative = (pulse - cal.reference_pulse_us) * cal.direction * cal.measured_deg_per_us
        if cal.clockwise_branch and relative < -1e-6:
            return relative + 450.0
        return relative + 90.0

    def _front_command(self, angle_deg):
        if not math.isfinite(angle_deg) or not 90 <= angle_deg <= 270:
            raise HardwareError("Front motor-facing angle must be 90–270° on the marked up/down path")
        return physical_to_firmware(angle_deg, self.calibration.front, self.config, -1)

    def set_front_angle(self, angle_deg):
        angle_deg = float(angle_deg)
        command = self._front_command(angle_deg)
        with self._lock:
            self.front_angle_deg = angle_deg
        if self.state == "DISARMED":
            self.link.assert_telemetry()
            self.link.send_servos(self.rear_hold_firmware_deg, command)

    def set_front_thrust(self, thrust_N):
        thrust_N = float(thrust_N)
        if not math.isfinite(thrust_N) or not 0 <= thrust_N <= HARD_MAX_THRUST_N:
            raise HardwareError("Front thrust must be between zero and 14.715 N")
        self.front_curve.pulse_for_thrust(thrust_N)
        if thrust_N > 0 and self.state != "ACTIVE":
            raise HardwareError("Arm and wait for the minimum-pulse hold before increasing thrust")
        with self._lock:
            self.front_thrust_N = thrust_N

    def arm(self, authorized=False):
        if not authorized or self.state != "DISARMED":
            raise HardwareError("Explicit front-prop test authorization is required")
        with self._lock:
            if self.front_thrust_N != 0:
                raise HardwareError("Set front thrust to zero before arming")
            front = self._front_command(self.front_angle_deg)
        self.link.assert_telemetry()
        if self.link.latest["armed"]:
            raise HardwareError("ESC already armed; stop and reconnect")
        self.link.send_servos(self.rear_hold_firmware_deg, front)
        self.link.arm_escs()
        self.arming_until_s = time.monotonic() + self.ARM_HOLD_S
        self._stop.clear()
        self.state = "ARMING"
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self):
        while not self._stop.is_set():
            try:
                self.link.assert_telemetry()
                if not self.link.latest["armed"]:
                    raise HardwareError("Teensy ESC arm was lost")
                with self._lock:
                    angle, thrust = self.front_angle_deg, self.front_thrust_N
                front = self._front_command(angle)
                if self.state == "ARMING":
                    if time.monotonic() < self.arming_until_s:
                        thrust = 0.0
                    else:
                        # The firmware reports commanded servo position, not
                        # physical feedback. Wait for its glide estimate.
                        if abs(self.link.latest["gimbal_deg"][1] - front) > 1:
                            if time.monotonic() > self.arming_until_s + 3:
                                raise HardwareError("Front servo command estimate did not reach the selected angle")
                            thrust = 0.0
                        else:
                            self.state = "ACTIVE"
                pulse = self.front_curve.pulse_for_thrust(thrust)
                self.link.send_actuators(self.rear_hold_firmware_deg, front, 1000, pulse)
                self._stop.wait(.1)
            except Exception as error:
                self.error = str(error)
                self.state = "ABORT"
                self._stop.set()
                try: self.link.send_stop()
                except HardwareError: pass
                return

    def stop(self):
        self._stop.set()
        with self._lock:
            self.front_thrust_N = 0.0
        try: self.link.send_stop()
        except HardwareError as error: self.error = str(error)
        if self._thread and self._thread is not threading.current_thread():
            self._thread.join(timeout=.6)
        if self.state != "ABORT":
            self.state = "DISARMED"
