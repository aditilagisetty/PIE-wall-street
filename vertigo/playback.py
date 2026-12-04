"""Monotonic, servo-only scheduler. Its clock also drives the dashboard timeline."""
import threading
import time
import numpy as np
from .hardware import HardwareError, physical_to_firmware, relative_to_firmware, validate_trajectory


class ServoPlayback:
    def __init__(self, link, calibration, trajectory, allow_servo_lag=False):
        self.link, self.cal, self.traj = link, calibration, trajectory
        self.commands = validate_trajectory(trajectory, calibration, allow_servo_lag=allow_servo_lag)
        self.state = "DISARMED"
        self.logs = []
        self.error = ""
        self._epoch = None
        self._paused_elapsed = 0.0
        self._next = 0
        self._stop = threading.Event()
        self._thread = None
        self._lock = threading.Lock()
        self.abort_on_missed_deadline = False

    def _safe_pose(self):
        c = self.traj.config
        return (relative_to_firmware(self.cal.rear.safe_deg, self.cal.rear, c, 1),
                relative_to_firmware(self.cal.front.safe_deg, self.cal.front, c, -1))

    def _wait_for_command_estimate(self, target, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.link.assert_safe()
            # Teensy telemetry reports its internal commanded/gliding angle, not physical position.
            if max(abs(a - b) for a, b in zip(self.link.latest["gimbal_deg"], target)) < 1.0:
                time.sleep(.25)  # settle allowance; no position feedback exists
                return
            time.sleep(.05)
        raise HardwareError("Teensy command estimate did not reach the requested servo pose")

    def initialize(self):
        if self.state not in ("DISARMED", "READY"):
            raise HardwareError("Stop playback before initializing servos")
        self.link.assert_safe()
        self.cal.validate(self.traj.config, self.link.zeros)
        self.link.send_stop()
        current = self.link.latest["gimbal_deg"]
        c = self.traj.config
        u = self.traj.controls
        target = (physical_to_firmware(float(np.degrees(u["actual_al"][0])), self.cal.rear, c, 1),
                  physical_to_firmware(float(np.degrees(u["actual_ar"][0])), self.cal.front, c, -1))
        self.link.send_servos(*target)
        timeout = max(abs(a - b) for a, b in zip(current, target)) / self.cal.firmware_speed_deg_s + 1.5
        self._wait_for_command_estimate(target, timeout)
        self.state = "READY"
        self._paused_elapsed = 0.0
        self._next = 0

    def enable(self):
        if self.state != "READY":
            raise HardwareError("Initialize the physical servos before enabling playback")
        self.link.assert_safe()
        self.state = "ENABLED"

    def elapsed(self):
        if self.state == "RUNNING" and self._epoch is not None:
            return min(self.traj.duration, time.monotonic() - self._epoch)
        return self._paused_elapsed

    @property
    def epoch_s(self):
        """Monotonic epoch shared by actuator scheduling and IMU comparison."""
        return self._epoch

    def start(self, authorized=False):
        if not authorized or self.state not in ("ENABLED", "PAUSED"):
            raise HardwareError("Explicit operator authorization and initialized servo-only mode required")
        self.link.assert_safe()
        if self._thread and self._thread.is_alive():
            raise HardwareError("Playback worker is still stopping")
        self._stop.clear()
        self._epoch = time.monotonic() - self._paused_elapsed
        self.state = "RUNNING"
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def pause(self):
        if self.state == "RUNNING":
            self._paused_elapsed = self.elapsed()
            self.state = "PAUSED"
            self._stop.set()
            if self._thread and threading.current_thread() is not self._thread:
                self._thread.join(timeout=.5)

    def stop(self):
        self._stop.set()
        if self._thread and threading.current_thread() is not self._thread:
            self._thread.join(timeout=.5)
        self.state = "DISARMED"
        self._paused_elapsed = 0.0
        self._next = 0
        try:
            self.link.send_stop()
            if not self.link.closed:
                self.link.send_servos(*self._safe_pose())
        except HardwareError as error:
            self.error = str(error)

    def seek(self, t):
        if self.state == "RUNNING":
            self.pause()
        if self.state not in ("PAUSED", "ENABLED"):
            raise HardwareError("Initialize and enable servo-only mode before hardware seek")
        self.link.assert_safe()
        t = float(np.clip(t, 0, self.traj.duration))
        idx = self.traj.control_index(t)
        current = self.link.latest["gimbal_deg"]
        target = self.commands[idx]
        self.link.send_servos(*target)
        timeout = max(abs(a - b) for a, b in zip(current, target)) / self.cal.firmware_speed_deg_s + 1.5
        self._wait_for_command_estimate(target, timeout)
        self._paused_elapsed = t
        self._next = idx + 1
        self.state = "PAUSED"  # explicit resume required

    def _abort(self, error):
        self.error = str(error)
        self.state = "ABORT"
        self._stop.set()
        try:
            self.link.send_stop()
            self.link.send_servos(*self._safe_pose())
        except HardwareError:
            pass

    def _transmit(self, idx, rear_fw, front_fw):
        self.link.send_servos(rear_fw, front_fw)  # servo-only: throttle fields stay zero

    def _command_log_extras(self, idx):
        return {}

    def _on_complete(self):
        pass

    def _run(self):
        times = self.traj.controls["time"]
        deadline_limit = self.traj.config.control_dt / 2
        while not self._stop.is_set() and self._next < len(times):
            idx = self._next
            due = self._epoch + times[idx]
            wait = due - time.monotonic()
            if wait > 0:
                self._stop.wait(min(wait, .01))
                continue
            late = time.monotonic() - due
            rear_deg = float(np.degrees(self.traj.controls["al"][idx]))
            front_deg = float(np.degrees(self.traj.controls["ar"][idx]))
            rear_fw, front_fw = self.commands[idx]
            if late > deadline_limit:
                self.logs.append(dict(scheduled_s=float(times[idx]), transmitted_s=float("nan"),
                                      error_s=late, scheduled_monotonic_ns=int(due * 1e9),
                                      transmitted_monotonic_ns="", rear_servo_deg=rear_deg, front_servo_deg=front_deg,
                                      rear_firmware_deg=rear_fw, front_firmware_deg=front_fw, status="missed",
                                      **self._command_log_extras(idx)))
                if self.abort_on_missed_deadline:
                    self._abort(f"Powered command deadline missed by {late:.3f}s")
                    return
                self._next += 1
                continue
            try:
                self.link.assert_safe()
                self._transmit(idx, rear_fw, front_fw)
            except HardwareError as error:
                self._abort(error)
                return
            sent_ns = time.monotonic_ns()
            sent = sent_ns / 1e9 - self._epoch
            self.logs.append(dict(scheduled_s=float(times[idx]), transmitted_s=sent,
                                  error_s=sent - times[idx], scheduled_monotonic_ns=int(due * 1e9),
                                  transmitted_monotonic_ns=sent_ns, rear_servo_deg=rear_deg,
                                  front_servo_deg=front_deg, rear_firmware_deg=rear_fw,
                                  front_firmware_deg=front_fw, status="sent",
                                  **self._command_log_extras(idx)))
            self._next += 1
        if not self._stop.is_set() and self.state == "RUNNING":
            try: self._on_complete()
            except HardwareError as error:
                self._abort(error)
                return
            self._paused_elapsed = self.traj.duration
            self.state = "COMPLETE"


class PoweredPlayback(ServoPlayback):
    """Explicit powered experiment: stored servo/thrust commands and live IMU abort checks."""
    def __init__(self, link, calibration, trajectory, motor_curves, imu_reference,
                 max_angle_error_deg=15.0):
        if imu_reference is None:
            raise HardwareError("Set a known-angle IMU reference before powered playback")
        if trajectory.status != "Completed":
            raise HardwareError("Powered playback requires a completed simulation")
        if np.min(trajectory.samples["Fw"]) < 0 or np.min(trajectory.samples["Nf"]) < 0:
            raise HardwareError("Predicted contact loss in simulation; powered playback refused")
        super().__init__(link, calibration, trajectory, allow_servo_lag=True)
        self.esc_pulses = motor_curves.commands_for_trajectory(trajectory)
        self.imu_reference = imu_reference
        self.max_angle_error_deg = max_angle_error_deg
        self.abort_on_missed_deadline = True

    def start(self, authorized=False):
        if not authorized or self.state not in ("ENABLED", "PAUSED"):
            raise HardwareError("Explicit powered-run authorization and initialized servos required")
        self.link.assert_telemetry()
        actual = self.imu_reference.chassis_angle(self.link.latest["pitch_deg"])
        if not np.isfinite(actual) or abs(actual - self.traj.config.start_angle_deg) > 5:
            raise HardwareError(f"Measured start angle {actual:.1f}° differs from requested "
                                f"{self.traj.config.start_angle_deg:.1f}° by more than 5°")
        try:
            self.link.arm_escs()  # zero-throttle arm; only after the operator's final approval
            super().start(authorized=True)
        except Exception:
            self.link.send_stop()
            raise

    def _transmit(self, idx, rear_fw, front_fw):
        self.link.assert_telemetry()
        if not self.link.latest["armed"]:
            raise HardwareError("Teensy ESCs disarmed during powered playback")
        measured = self.imu_reference.chassis_angle(self.link.latest["pitch_deg"])
        simulated = float(np.degrees(self.traj.samples["theta"][self.traj.sample_index(
            float(self.traj.controls["time"][idx]))]))
        if not np.isfinite(measured) or not 0 < measured < 90:
            raise HardwareError("IMU angle invalid or outside the two-contact experiment range")
        if abs(measured - simulated) > self.max_angle_error_deg:
            raise HardwareError(f"Measured angle differs from simulation by {abs(measured-simulated):.1f}°")
        rear_us, front_us = self.esc_pulses[idx]
        self.link.send_actuators(rear_fw, front_fw, rear_us, front_us)

    def _command_log_extras(self, idx):
        rear_us, front_us = self.esc_pulses[idx]
        return {"rear_esc_pulse_us": rear_us, "front_esc_pulse_us": front_us}

    def _on_complete(self):
        self.link.send_stop()  # disarm after final command; never hold powered thrust

    def pause(self):
        self.stop()  # powered playback cannot pause while thrust remains on
