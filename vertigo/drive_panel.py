"""Floor drive test panel: saved drive poses for both motors and typed fixed thrusts.

Set each motor's drive direction with its servo slider and save it as the drive
pose (one motor pushes forward, the other backward). After arming, both servos
hold their saved drive poses and each ESC glides to the thrust you typed. Use it
to find the minimum thrust that starts the robot moving at a given pose; press
"Mark: moving" the moment it starts so the log records the thrust at that time.

Thrust values are bench-curve estimates (N -> ESC pulse), not measured force.
The laptop sends the commands here (manual testing, no feedback loop).
"""
from collections import deque
import csv
from datetime import datetime
import json
import math
from pathlib import Path
import queue
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk

from .hardware import HardwareError, PoweredPiLink
from .thrust import MotorCurves
from .wall_tracking import firmware_command_for_pulse


HERE = Path(__file__).resolve().parent
POSE_PATH = HERE / "drive_poses.json"
CURVE_PATH = HERE / "thrust_vs_pwm_dec01_ramp_up.csv"
LOG_DIR = HERE / "logs"

MAX_THRUST_N = 20.0          # per motor, typed values above this are refused
THRUST_RATE_N_PER_S = 4.0    # ESCs glide to new typed values at this rate (no jolts)
ARM_HOLD_S = 3.0
SEND_PERIOD_S = 0.05         # Teensy watchdog is 0.5 s
SERVO_DIRECTION = (1, -1)    # rear, front (same as the wall panel)
SIDES = ("rear", "front")
G = 9.81
THRUST_STEP_N = 0.1         # spinbox arrow / arrow-key step
TYPE_DELAY_MS = 300          # typed values apply this long after the last keystroke
SMOOTH_S = 0.5               # displayed acceleration = average of the last 0.5 s of samples


def load_poses():
    try:
        data = json.loads(POSE_PATH.read_text())
        poses = [data.get("rear_us"), data.get("front_us")]
        return [p if isinstance(p, (int, float)) and 500 <= p <= 2500 else None for p in poses]
    except (OSError, ValueError):
        return [None, None]


def save_poses(poses):
    temp = POSE_PATH.with_suffix(".json.tmp")
    temp.write_text(json.dumps({"rear_us": poses[0], "front_us": poses[1]}, indent=2) + "\n")
    temp.replace(POSE_PATH)


class DrivePanel:
    def __init__(self, root):
        self.root = root
        root.title("Floor drive test")
        root.geometry("900x520")
        self.link = None
        self.events = queue.Queue()
        self.stop_event = threading.Event()
        self.command_lock = threading.Lock()
        self.state = "DISCONNECTED"
        self.closed = False
        self.curves = MotorCurves.shared_ramp(CURVE_PATH)
        self.poses = load_poses()
        self.targets_N = [0.0, 0.0]      # what the ESCs glide toward (set by Apply / Arm)
        self.commanded_N = [0.0, 0.0]    # what is being sent right now
        self.mark_pending = False
        self._jog_job = None
        self._setting = False
        self.log_path = None
        self.accel_window = deque()      # (time_s, ax_g, ay_g) samples for smoothing
        self.last_sample_ms = None
        self.rest_sum = [0.0, 0.0, 0]    # x, y, count averaged during the arm hold (robot still)
        self.rest_offset_g = None        # (x, y) subtracted from the display once known

        body = ttk.Frame(root, padding=14)
        body.pack(fill="both", expand=True)
        top = ttk.Frame(body); top.pack(fill="x")
        self.connect_button = ttk.Button(top, text="Connect", command=self.connect)
        self.connect_button.pack(side="left", padx=4)
        self.goto_button = ttk.Button(top, text="Go to drive poses", command=self.goto_poses, state="disabled")
        self.goto_button.pack(side="left", padx=4)
        self.arm_button = ttk.Button(top, text="Arm and run", command=self.arm, state="disabled")
        self.arm_button.pack(side="left", padx=4)
        tk.Button(top, text="STOP (Esc)", command=self.stop, bg="#c62828", fg="white",
                  activebackground="#8e0000", activeforeground="white",
                  font=("TkDefaultFont", 11, "bold"), padx=14).pack(side="left", padx=12)
        root.bind_all("<Escape>", lambda event: self.stop())

        self.status = tk.StringVar(value="Disconnected. Motors off.")
        ttk.Label(body, textvariable=self.status, wraplength=860,
                  font=("TkDefaultFont", 10, "bold")).pack(fill="x", pady=12)

        ttk.Label(body, text="1. Drive poses: move each servo with its slider (motors disarmed), "
                  "then Save. One motor should push forward, the other backward.",
                  wraplength=860).pack(anchor="w")
        self.pulse_vars, self.pulse_sliders, self.pulse_texts, self.pose_texts = [], [], [], []
        for i, side in enumerate(SIDES):
            row = ttk.Frame(body); row.pack(fill="x", pady=4)
            pin = 1 if side == "rear" else 0
            ttk.Label(row, text=f"{side.capitalize()} servo (pin {pin})", width=19).pack(side="left")
            var = tk.DoubleVar(value=self.poses[i] or 1500)
            slider = ttk.Scale(row, from_=500, to=2500, variable=var, state="disabled",
                               command=lambda value, index=i: self._pulse_changed(index))
            slider.pack(side="left", fill="x", expand=True)
            text = tk.StringVar(value=f"{var.get():.0f} µs")
            ttk.Label(row, textvariable=text, width=8).pack(side="left", padx=4)
            ttk.Button(row, text="Save drive pose", command=lambda index=i: self.save_pose(index)).pack(side="left", padx=4)
            pose_text = tk.StringVar()
            ttk.Label(row, textvariable=pose_text, width=16).pack(side="left", padx=4)
            self.pulse_vars.append(var); self.pulse_sliders.append(slider)
            self.pulse_texts.append(text); self.pose_texts.append(pose_text)
        self._show_poses()

        ttk.Label(body, text=f"2. Thrust: type a value for each motor (0–{MAX_THRUST_N:g} N) or use the arrows "
                  f"({THRUST_STEP_N:g} N steps). Arm and run starts at these; while running, each box takes "
                  f"effect as you type (ESCs glide at {THRUST_RATE_N_PER_S:g} N/s).",
                  wraplength=860).pack(anchor="w", pady=(12, 0))
        trow = ttk.Frame(body); trow.pack(fill="x", pady=6)
        self.thrust_vars = []
        self._thrust_jobs = [None, None]
        for i, side in enumerate(SIDES):
            ttk.Label(trow, text=f"{side.capitalize()} N").pack(side="left", padx=(0, 4))
            var = tk.StringVar(value="0.0")
            box = ttk.Spinbox(trow, textvariable=var, width=7, from_=0, to=MAX_THRUST_N,
                              increment=THRUST_STEP_N, format="%.1f",
                              command=lambda index=i: self._apply_one(index))
            box.pack(side="left", padx=(0, 16))
            box.bind("<Return>", lambda event, index=i: self._apply_one(index))
            var.trace_add("write", lambda *args, index=i: self._thrust_typed(index))
            self.thrust_vars.append(var)
        self.mark_button = ttk.Button(trow, text="Mark: moving", command=self.mark, state="disabled")
        self.mark_button.pack(side="left", padx=12)

        self.live = tk.StringVar(value="Commanded: —")
        ttk.Label(body, textvariable=self.live, font=("TkDefaultFont", 12)).pack(anchor="w", pady=(10, 2))
        self.telemetry = tk.StringVar(value="Teensy: waiting")
        ttk.Label(body, textvariable=self.telemetry).pack(anchor="w")
        self.accel_text = tk.StringVar(value="Acceleration (0.5 s average): —")
        ttk.Label(body, textvariable=self.accel_text, font=("TkDefaultFont", 13, "bold")).pack(anchor="w", pady=(6, 0))
        self.mark_text = tk.StringVar(value="")
        ttk.Label(body, textvariable=self.mark_text, wraplength=860).pack(anchor="w", pady=(6, 0))
        ttk.Label(body, text="Thrust values are bench-curve estimates, not measured force. Each armed run "
                  "is logged to vertigo/logs/drive_*.csv (thrusts, Teensy ESC %, IMU acceleration, marks).",
                  wraplength=860).pack(anchor="w", pady=(10, 0))
        root.protocol("WM_DELETE_WINDOW", self.close)
        root.after(50, self._tick)

    # ---------- poses ----------
    def _show_poses(self):
        for i in range(2):
            self.pose_texts[i].set("saved: —" if self.poses[i] is None else f"saved: {self.poses[i]:.0f} µs")

    def _servo_degs(self, pulses):
        if self.link is None or self.link.zeros is None:
            raise HardwareError("Connect and read Teensy zeros first")
        return tuple(firmware_command_for_pulse(p, z, d)
                     for p, z, d in zip(pulses, self.link.zeros, SERVO_DIRECTION))

    def _pulse_changed(self, index):
        self.pulse_texts[index].set(f"{self.pulse_vars[index].get():.0f} µs")
        if self._setting or self.state != "DISARMED":
            return
        if self._jog_job is not None:
            self.root.after_cancel(self._jog_job)
        self._jog_job = self.root.after(80, self._send_jog)

    def _send_jog(self):
        self._jog_job = None
        try:
            if self.state != "DISARMED":
                return
            self.link.send_servos(*self._servo_degs([v.get() for v in self.pulse_vars]))
        except (HardwareError, ValueError) as error:
            self.status.set(str(error))

    def save_pose(self, index):
        if self.state not in ("DISARMED", "DISCONNECTED"):
            self.status.set("STOP before saving a drive pose")
            return
        self.poses[index] = float(self.pulse_vars[index].get())
        try:
            save_poses(self.poses)
        except OSError as error:
            self.status.set(f"Could not save poses: {error}")
            return
        self._show_poses()
        self.status.set(f"Saved {SIDES[index]} drive pose at {self.poses[index]:.0f} µs.")

    def goto_poses(self):
        if self.state != "DISARMED":
            self.status.set("STOP before moving servos")
            return
        if None in self.poses:
            self.status.set("Save both drive poses first")
            return
        self._setting = True
        for i, pulse in enumerate(self.poses):
            self.pulse_vars[i].set(pulse)
            self.pulse_texts[i].set(f"{pulse:.0f} µs")
        self._setting = False
        self._send_jog()
        self.status.set("Servos moving to the saved drive poses.")

    # ---------- thrust ----------
    def _read_thrusts(self):
        values = []
        for side, var in zip(SIDES, self.thrust_vars):
            try:
                value = float(var.get())
            except ValueError:
                raise ValueError(f"{side} thrust must be a number")
            if not math.isfinite(value) or not 0 <= value <= MAX_THRUST_N:
                raise ValueError(f"{side} thrust must be 0–{MAX_THRUST_N:g} N")
            values.append(value)
        return values

    def _thrust_typed(self, index):
        """Apply a typed value shortly after the last keystroke (half-typed numbers are skipped)."""
        if self._thrust_jobs[index] is not None:
            self.root.after_cancel(self._thrust_jobs[index])
        self._thrust_jobs[index] = self.root.after(TYPE_DELAY_MS, lambda: self._apply_one(index))

    def _apply_one(self, index):
        self._thrust_jobs[index] = None
        if self.state != "ACTIVE":
            return  # before arming, the boxes just set the starting values
        side = SIDES[index]
        try:
            value = float(self.thrust_vars[index].get())
        except ValueError:
            self.status.set(f"{side} thrust: type a number; still gliding to {self.targets_N[index]:g} N")
            return
        if not math.isfinite(value) or not 0 <= value <= MAX_THRUST_N:
            self.status.set(f"{side} thrust must be 0–{MAX_THRUST_N:g} N; still gliding to "
                            f"{self.targets_N[index]:g} N")
            return
        targets = list(self.targets_N)
        targets[index] = value
        self.targets_N = targets
        self.status.set(f"Gliding to rear {self.targets_N[0]:g} N, front {self.targets_N[1]:g} N. "
                        "STOP or Esc to disarm.")

    def mark(self):
        if self.state == "ACTIVE":
            self.mark_pending = True
            rear, front = self.commanded_N
            self.mark_text.set(f"Marked moving at rear {rear:.2f} N, front {front:.2f} N "
                               f"(net {rear - front:+.2f} N rear-minus-front).")

    # ---------- connect / arm / run ----------
    def connect(self):
        if self.state != "DISCONNECTED":
            return
        self.state = "CONNECTING"
        self.connect_button.configure(state="disabled")
        self.status.set("Connecting; motors remain disarmed…")

        def worker():
            link = PoweredPiLink()
            try:
                link.connect()  # sends STOP first
                deadline = time.monotonic() + 4
                while time.monotonic() < deadline:
                    try:
                        link.assert_telemetry()
                        break
                    except HardwareError:
                        time.sleep(.05)
                link.assert_telemetry()
                if link.latest["armed"]:
                    raise HardwareError("Teensy already armed; stop the other panel first")
                self.events.put(("connected", link))
            except Exception as error:
                link.disconnect()
                self.events.put(("error", str(error)))

        threading.Thread(target=worker, daemon=True).start()

    def arm(self):
        if self.state != "DISARMED":
            return
        if None in self.poses:
            self.status.set("Save both drive poses before arming")
            return
        try:
            self.targets_N = self._read_thrusts()
        except ValueError as error:
            self.status.set(str(error))
            return
        if not messagebox.askyesno("Arm and run", "Both ESCs will arm, then glide to "
                f"rear {self.targets_N[0]:g} N and front {self.targets_N[1]:g} N with the servos at "
                "their drive poses. Is the robot clear to roll, props guarded, and a power cutoff ready?"):
            return
        self.state = "ARMING"
        self.rest_sum = [0.0, 0.0, 0]
        self.rest_offset_g = None
        self.commanded_N = [0.0, 0.0]
        self.mark_pending = False
        self.mark_text.set("")
        for slider in self.pulse_sliders:
            slider.configure(state="disabled")
        self.arm_button.configure(state="disabled")
        self.goto_button.configure(state="disabled")
        self.stop_event.clear()
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        log_file = None
        try:
            servo_degs = self._servo_degs(self.poses)
            LOG_DIR.mkdir(exist_ok=True)
            self.log_path = LOG_DIR / f"drive_{datetime.now():%Y%m%d_%H%M%S}.csv"
            log_file = open(self.log_path, "w", newline="")
            log = csv.writer(log_file)
            log.writerow([f"# rear_pose_us={self.poses[0]:.0f} front_pose_us={self.poses[1]:.0f}"])
            log.writerow(["t_s", "phase", "rear_target_N", "front_target_N", "rear_cmd_N", "front_cmd_N",
                          "rear_teensy_pct", "front_teensy_pct", "accel_x_g", "accel_y_g", "accel_z_g",
                          "pitch_deg", "mark"])
            self.link.assert_telemetry()
            if self.link.servo_only_confirmed:
                raise HardwareError("Teensy is locked in servo-only mode; reboot it first")
            self.link.arm_escs()
            self.events.put(("arming", None))
            start = last = time.monotonic()
            ready_at = start + ARM_HOLD_S
            while not self.stop_event.is_set():
                now = time.monotonic()
                dt, last = now - last, now
                self.link.assert_telemetry()
                if not self.link.latest["armed"]:
                    raise HardwareError("Teensy ESC arm was lost")
                ready = now >= ready_at
                if ready:
                    step = THRUST_RATE_N_PER_S * dt
                    self.commanded_N = [c + max(-step, min(step, t - c))
                                        for c, t in zip(self.commanded_N, self.targets_N)]
                pulses = [curve.pulse_for_manual_bench_thrust(n) for curve, n in
                          zip((self.curves.rear, self.curves.front), self.commanded_N)]
                with self.command_lock:
                    if self.stop_event.is_set():
                        break
                    self.link.send_actuators(*servo_degs, *pulses)
                if ready and self.state == "ARMING":
                    self.events.put(("ready", None))
                s = self.link.latest
                mark, self.mark_pending = self.mark_pending, False
                log.writerow([f"{now - start:.3f}", "run" if ready else "arm_hold",
                              f"{self.targets_N[0]:.3f}", f"{self.targets_N[1]:.3f}",
                              f"{self.commanded_N[0]:.3f}", f"{self.commanded_N[1]:.3f}",
                              f"{s['esc_pct'][0]:.2f}", f"{s['esc_pct'][1]:.2f}",
                              *(f"{a:.4f}" for a in s["accel_g"]), f"{s['pitch_deg']:.2f}",
                              "MOVING" if mark else ""])
                self.stop_event.wait(SEND_PERIOD_S)
        except Exception as error:
            if not self.stop_event.is_set():
                self.events.put(("abort", str(error)))
        finally:
            with self.command_lock:
                try:
                    self.link.send_stop()
                except (HardwareError, AttributeError):
                    pass
            if log_file:
                log_file.close()

    def stop(self):
        self.stop_event.set()
        if self.link and not self.link.closed:
            with self.command_lock:
                try:
                    self.link.send_stop()
                except HardwareError as error:
                    self.status.set(f"STOP send failed: {error}")
        self.commanded_N = [0.0, 0.0]
        if self.state in ("ARMING", "ACTIVE", "DISARMED"):
            self.state = "DISARMED"
            self._set_disarmed_controls()
            note = f" Log: {self.log_path.name}" if self.log_path else ""
            self.status.set(f"Stopped. Both ESCs disarmed; servos hold position.{note}")

    def _set_disarmed_controls(self):
        connected = self.link is not None and not self.link.closed
        state = "normal" if connected else "disabled"
        for slider in self.pulse_sliders:
            slider.configure(state=state)
        self.arm_button.configure(state=state)
        self.goto_button.configure(state=state)
        self.mark_button.configure(state="disabled")

    def _tick(self):
        if self.closed:
            return
        while True:
            try:
                event, payload = self.events.get_nowait()
            except queue.Empty:
                break
            if event == "connected":
                self.link = payload
                self.state = "DISARMED"
                self._setting = True
                for i, (zero, direction) in enumerate(zip(payload.zeros, SERVO_DIRECTION)):
                    pulse = 1500 + (zero + direction * payload.latest["gimbal_deg"][i]) / .150
                    self.pulse_vars[i].set(max(500, min(2500, pulse)))
                    self.pulse_texts[i].set(f"{self.pulse_vars[i].get():.0f} µs")
                self._setting = False
                self._set_disarmed_controls()
                self.status.set("Connected. Motors off. Set and save drive poses, type thrusts, then Arm and run.")
            elif event == "error":
                self.state = "DISCONNECTED"
                self.connect_button.configure(state="normal")
                self.status.set(f"Connection failed: {payload}")
            elif event == "arming":
                self.status.set(f"Arming: ESCs at 1000 µs for {ARM_HOLD_S:g} s, servos at drive poses…")
            elif event == "ready" and self.state == "ARMING":
                if self.rest_sum[2]:
                    self.rest_offset_g = (self.rest_sum[0] / self.rest_sum[2], self.rest_sum[1] / self.rest_sum[2])
                self.state = "ACTIVE"
                self.mark_button.configure(state="normal")
                self.status.set(f"Running: gliding to rear {self.targets_N[0]:g} N, front {self.targets_N[1]:g} N. "
                                "STOP or Esc to disarm.")
            elif event == "abort":
                self.stop_event.set()
                self.state = "DISARMED"
                self.commanded_N = [0.0, 0.0]
                self._set_disarmed_controls()
                self.status.set(f"ABORT: {payload}. ESCs disarmed.")
        if self.link and self.link.closed and self.state != "DISCONNECTED":
            self.stop_event.set()
            self.state = "DISCONNECTED"
            self.link = None
            self._set_disarmed_controls()
            self.connect_button.configure(state="normal")
            self.status.set("Connection dropped. Click Connect; ESCs remain disarmed.")
        if self.state in ("ARMING", "ACTIVE"):
            rear, front = self.commanded_N
            self.live.set(f"Commanded: rear {rear:.2f} N, front {front:.2f} N   (net rear − front {rear - front:+.2f} N)")
        else:
            self.live.set("Commanded: — (disarmed)")
        if self.link and self.link.latest:
            s = self.link.latest
            ax, ay, az = s["accel_g"]
            self._update_accel(s)
            self.telemetry.set(f"Teensy: {'ARMED' if s['armed'] else 'disarmed'}   ESC rear {s['esc_pct'][0]:.1f}%  "
                               f"front {s['esc_pct'][1]:.1f}%   accel x {ax:+.3f} g  y {ay:+.3f} g")
        self.root.after(50, self._tick)

    def _update_accel(self, s):
        """0.5 s average of x/y acceleration, zeroed against the still robot during the arm hold."""
        if s["time_ms"] == self.last_sample_ms:
            return
        self.last_sample_ms = s["time_ms"]
        ax, ay, _ = s["accel_g"]
        if not (math.isfinite(ax) and math.isfinite(ay)):
            return
        t = s["time_ms"] / 1000
        self.accel_window.append((t, ax, ay))
        while self.accel_window and t - self.accel_window[0][0] > SMOOTH_S:
            self.accel_window.popleft()
        if self.state == "ARMING":
            self.rest_sum[0] += ax; self.rest_sum[1] += ay; self.rest_sum[2] += 1
        n = len(self.accel_window)
        mx = sum(v[1] for v in self.accel_window) / n
        my = sum(v[2] for v in self.accel_window) / n
        if self.rest_offset_g:
            mx -= self.rest_offset_g[0]; my -= self.rest_offset_g[1]
            label = "zeroed at rest"
        else:
            label = "not zeroed yet: zeroes during the arm hold"
        self.accel_text.set(f"Acceleration (0.5 s average, {label}):   x {mx * G:+.2f} m/s²   y {my * G:+.2f} m/s²")

    def close(self):
        self.stop()
        self.closed = True
        if self.link:
            self.link.disconnect()
        self.root.destroy()


def main():
    root = tk.Tk()
    DrivePanel(root)
    root.mainloop()
