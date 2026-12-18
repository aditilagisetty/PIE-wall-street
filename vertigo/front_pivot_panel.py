"""Small local panel for a front-prop, fixed-rear-axle test."""
import csv
from datetime import datetime
import math
from pathlib import Path
import queue
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk

from .config import Config
from .front_pivot import FrontPivotControl
from .front_pivot_analysis import save_analysis_csv, save_plots
from .hardware import HardwareError, PoweredPiLink
from .simple_calibration import PulseCalibration
from .thrust import MotorCurves, HARD_MAX_THRUST_N


ROOT = Path(__file__).resolve().parent


class FrontPivotPanel:
    def __init__(self, root):
        self.root = root
        root.title("Front prop + servo + IMU")
        root.geometry("780x365")
        self.link = None
        self.control = None
        self.events = queue.Queue()
        self.closed = False
        self.samples = []
        self.log_path = None
        self.plot_path = None
        self.last_state = None
        self._setting_angle = False
        self._angle_job = None

        box = ttk.Frame(root, padding=16)
        box.pack(fill="both", expand=True)
        buttons = ttk.Frame(box)
        buttons.pack(fill="x")
        self.connect_button = ttk.Button(buttons, text="Connect", command=self.connect)
        self.connect_button.pack(side="left", padx=(0, 8))
        self.arm_button = ttk.Button(buttons, text="Arm front motor", command=self.arm, state="disabled")
        self.arm_button.pack(side="left", padx=(0, 8))
        ttk.Button(buttons, text="Stop", command=self.stop).pack(side="left")

        self.status = tk.StringVar(value="Disconnected. ESCs off.")
        ttk.Label(box, textvariable=self.status, font=("TkDefaultFont", 10, "bold"),
                  wraplength=740).pack(fill="x", pady=(12, 8))

        self.angle = tk.DoubleVar(value=90)
        self.angle_text = tk.StringVar(value="Front motor facing: 90° (thrust −90° from chassis)")
        ttk.Label(box, textvariable=self.angle_text).pack(anchor="w")
        self.angle_slider = ttk.Scale(box, from_=90, to=270, variable=self.angle,
                                      command=self._angle_changed, state="disabled")
        self.angle_slider.pack(fill="x", pady=(3, 14))

        self.thrust = tk.DoubleVar(value=0)
        self.thrust_text = tk.StringVar(value="Front thrust request: 0.0 N (bench estimate)")
        ttk.Label(box, textvariable=self.thrust_text).pack(anchor="w")
        self.thrust_slider = ttk.Scale(box, from_=0, to=HARD_MAX_THRUST_N,
                                       variable=self.thrust, command=self._thrust_changed,
                                       state="disabled")
        self.thrust_slider.pack(fill="x", pady=(3, 14))

        self.imu_text = tk.StringVar(value="IMU: waiting for connection")
        ttk.Label(box, textvariable=self.imu_text, font=("TkDefaultFont", 12),
                  wraplength=740).pack(fill="x", pady=(6, 4))
        ttk.Label(box, text="Angle is motor-facing relative to chassis: 270° gives +90° lifting thrust. "
                  "Servo position and thrust are commanded/estimated, not measured.",
                  wraplength=740).pack(fill="x")

        root.protocol("WM_DELETE_WINDOW", self.close)
        root.after(50, self._tick)

    def connect(self):
        if self.link and not self.link.closed:
            self.status.set("Already connected")
            return
        self.connect_button.configure(state="disabled")
        self.status.set("Connecting to Pi and Teensy; ESCs remain off…")

        def worker():
            link = PoweredPiLink()
            try:
                link.connect()
                deadline = time.monotonic() + 4
                while time.monotonic() < deadline:
                    try:
                        link.assert_telemetry()
                        break
                    except HardwareError:
                        time.sleep(.05)
                link.assert_telemetry()
                saved = PulseCalibration.load(ROOT / "servo_pulses.json")
                calibration = saved.hardware_mapping(link.zeros)
                curve = MotorCurves.shared(ROOT / "esc_bench_shared.csv").front
                control = FrontPivotControl(link, calibration, curve, Config())
                if self.closed:
                    link.disconnect()
                    return
                self.events.put(("connected", link, control))
            except Exception as error:
                link.disconnect()
                self.events.put(("error", str(error)))

        threading.Thread(target=worker, daemon=True).start()

    def _angle_changed(self, value):
        angle = float(value)
        self.angle_text.set(f"Front motor facing: {angle:.1f}° (thrust {angle-180:+.1f}° from chassis)")
        if self._setting_angle or not self.control:
            return
        if self._angle_job:
            self.root.after_cancel(self._angle_job)
        self._angle_job = self.root.after(60, self._send_angle)

    def _send_angle(self):
        self._angle_job = None
        if not self.control or self.control.state == "ABORT":
            return
        try:
            self.control.set_front_angle(self.angle.get())
        except (HardwareError, ValueError) as error:
            self.status.set(str(error))

    def _thrust_changed(self, value):
        thrust = float(value)
        self.thrust_text.set(f"Front thrust request: {thrust:.2f} N (bench estimate)")
        if not self.control or self.control.state != "ACTIVE":
            return
        try:
            self.control.set_front_thrust(thrust)
        except (HardwareError, ValueError) as error:
            self.status.set(str(error))

    def arm(self):
        if not self.control:
            return
        try:
            if self.control.state != "DISARMED":
                raise HardwareError("Click Stop before arming again")
            if self.thrust.get() > .01:
                raise HardwareError("Set the front thrust slider to zero before arming")
            # Apply any pending servo change before the 3-second minimum hold.
            if self._angle_job:
                self.root.after_cancel(self._angle_job)
                self._angle_job = None
            self.control.set_front_angle(self.angle.get())
            if not messagebox.askyesno("Arm front motor",
                    "Rear motor power disconnected? Rear axle secured, front wheel clear, "
                    "prop guarded, operator clear, and an independent power cutoff ready? "
                    "The Teensy has one shared ESC arm; this panel sends 1000 µs to the rear ESC. "
                    "Arm and hold minimum pulse for three seconds?"):
                return
            self.control.arm(authorized=True)
            self.log_path = Path("experiments") / ("front_pivot_" + datetime.now().strftime("%Y_%m_%d_%H_%M_%S") + ".csv")
            self.samples.clear()
            self.plot_path = None
            self.last_state = None
            self.arm_button.configure(state="disabled")
            self.status.set("Arming: front and rear ESC commands at minimum for 3 seconds…")
        except (HardwareError, ValueError) as error:
            messagebox.showerror("Front motor", str(error))

    def stop(self):
        if self.control:
            self.control.stop()
        elif self.link and not self.link.closed:
            try: self.link.send_stop()
            except HardwareError: pass
        self.thrust_slider.configure(state="disabled")
        self.thrust.set(0)
        self.thrust_text.set("Front thrust request: 0.0 N (bench estimate)")
        self._save()
        if not self.closed:
            self.arm_button.configure(state="normal" if self.control and self.control.state != "ABORT" else "disabled")
            self.status.set(f"Stopped; ESCs disarmed. Plot: {self.plot_path}" if self.plot_path
                            else "Stopped; ESCs disarmed. No plot yet (need IMU samples).")

    def _save(self):
        if self.log_path and self.samples:
            self.log_path.parent.mkdir(parents=True, exist_ok=True)
            with self.log_path.open("w", newline="") as file:
                writer = csv.DictWriter(file, self.samples[0].keys())
                writer.writeheader()
                writer.writerows(self.samples)
            if self.control and self.plot_path is None:
                try:
                    save_analysis_csv(self.samples, self.control.front_curve,
                                      self.log_path.with_name(self.log_path.stem + "_analysis.csv"),
                                      self.control.config)
                    self.plot_path = save_plots(self.samples, self.control.front_curve,
                                                self.log_path.with_name(self.log_path.stem + "_plots.png"),
                                                self.control.config)
                except Exception as error:
                    self.status.set(f"CSV saved; plot failed: {error}")

    def _tick(self):
        if self.closed:
            return
        while True:
            try: event = self.events.get_nowait()
            except queue.Empty: break
            if event[0] == "error":
                self.status.set(f"Connection failed: {event[1]}")
                self.connect_button.configure(state="normal")
            else:
                _, self.link, self.control = event
                self._setting_angle = True
                start_angle = min(270, max(90, self.control.front_angle_deg))
                self.angle.set(start_angle)
                self._setting_angle = False
                self.angle_text.set(f"Front motor facing: {start_angle:.1f}° "
                                    f"(thrust {start_angle-180:+.1f}° from chassis)")
                self.angle_slider.configure(state="normal")
                self.arm_button.configure(state="normal")
                self.status.set("Connected, ESCs disarmed. Set front angle, then arm." if 90 <= self.control.front_angle_deg <= 270
                                else "Current front pose is outside the marked 90–270° path; move the angle slider before arming.")
        if self.link and not self.link.closed:
            newest = None
            while True:
                try: newest = self.link.telemetry_queue.get_nowait()
                except queue.Empty: break
                if self.control and self.control.state in ("ARMING", "ACTIVE"):
                    with self.control._lock:
                        angle, thrust = self.control.front_angle_deg, self.control.front_thrust_N
                    ax, ay, az = newest["accel_g"]
                    self.samples.append(dict(monotonic_ns=newest["received_monotonic_ns"],
                        teensy_time_ms=newest["time_ms"], imu_pitch_deg=newest["pitch_deg"],
                        imu_pitch_rate_deg_s=newest["pitch_rate_dps"], accel_x_g=ax, accel_y_g=ay,
                        accel_z_g=az, front_motor_facing_command_deg=angle,
                        front_thrust_request_N=thrust, front_esc_reported_pct=newest["esc_pct"][1],
                        rear_esc_reported_pct=newest["esc_pct"][0], armed=newest["armed"],
                        mode=self.control.state))
            sample = newest or self.link.latest
            if sample:
                rate = sample["pitch_rate_dps"]
                rate_text = f"{rate:+.1f}°/s" if math.isfinite(rate) else "unavailable"
                self.imu_text.set(f"IMU pitch {sample['pitch_deg']:.1f}°    rate {rate_text}    "
                                  f"front ESC reported {sample['esc_pct'][1]:.1f}%    "
                                  f"{'ARMED' if sample['armed'] else 'disarmed'}")
            if time.monotonic() - self.link.last_rx > .5:
                self.status.set("IMU telemetry stale; stop and check Pi/Teensy link")
        if self.control:
            state = self.control.state
            if state == "ACTIVE" and self.last_state != "ACTIVE":
                self.thrust_slider.configure(state="normal")
                self.status.set("Front motor ready. Move front thrust slider; rear ESC stays at 1000 µs.")
            elif state == "ABORT" and self.last_state != "ABORT":
                self.thrust_slider.configure(state="disabled")
                self.thrust.set(0)
                self.status.set(f"ABORT: {self.control.error}; ESCs disarmed")
                self._save()
            self.last_state = state
        self.root.after(50, self._tick)

    def close(self):
        self.closed = True
        self.stop()
        if self.link:
            self.link.disconnect()
        self.root.destroy()


def main():
    root = tk.Tk()
    FrontPivotPanel(root)
    root.mainloop()
