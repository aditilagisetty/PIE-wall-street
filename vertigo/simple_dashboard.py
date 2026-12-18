"""Small laptop UI for pulse calibration and synchronized servo-only simulation playback."""
import queue
import json
import threading
import time
from collections import deque
from datetime import datetime
import tkinter as tk
from tkinter import messagebox, ttk
from pathlib import Path

import numpy as np
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure

from .analysis import summarize, summarize_angle_comparison
from .config import Config
from .hardware import HardwareError, PiLink, PoweredPiLink
from .imu import ImuReference, compare_to_simulation
from .playback import PoweredPlayback, ServoPlayback
from .simple_calibration import PulseCalibration
from .simulator import simulate
from .storage import save_imu_log, save_playback_log, save_trajectory
from .thrust import MotorCurves, preview_shared_bench_curve
from .live_control import LiveController, ManualThrust
from .visualization import draw_imu_chassis_overlay, draw_views


CAL_PATH = Path(__file__).with_name("servo_pulses.json")
IMU_REF_PATH = Path(__file__).with_name("imu_reference.json")
SHARED_BENCH_PATH = Path(__file__).with_name("esc_bench_shared.csv")
FIRMWARE_DEG_PER_US = .150
FIRMWARE_DIRECTION = (1, -1)


def command_for_pulse(pulse_us, firmware_zero_deg, firmware_direction):
    """Raw pulse target -> existing Teensy command; ESC fields are set by PiLink."""
    if not np.isfinite(pulse_us) or not 500 <= pulse_us <= 2500:
        raise HardwareError("Servo pulse must be within 500–2500 µs")
    command = ((pulse_us - 1500) * FIRMWARE_DEG_PER_US - firmware_zero_deg) / firmware_direction
    if abs(command) > 270:
        raise HardwareError("Pulse exceeds Teensy servo command range")
    return command


def pulse_for_command(command_deg, firmware_zero_deg, firmware_direction):
    return 1500 + (firmware_zero_deg + firmware_direction * command_deg) / FIRMWARE_DEG_PER_US


class SimpleDashboard:
    def __init__(self, root):
        self.root = root
        root.title("VertiGo — servos + simulation")
        root.geometry("1400x900")
        self.events = queue.Queue()
        self.link = None
        self.traj = None
        self.folder = None
        self.playback = None
        self.live = None
        self.manual = None
        self.cal = PulseCalibration.load(CAL_PATH) if CAL_PATH.exists() else PulseCalibration()
        self.shared_motor_curves = MotorCurves.shared(SHARED_BENCH_PATH)
        self.imu_reference = ImuReference.load(IMU_REF_PATH) if IMU_REF_PATH.exists() else None
        self.imu_log = deque(maxlen=100000)
        self.comparison_points = deque(maxlen=10000)
        self.last_imu_sample = None
        self.estimated_pitch_rate = float("nan")
        self.targets = [1500.0, 1500.0]
        self._setting_sliders = False
        self._setting_time = False
        self._display_time = 0.0
        self._pulse_job = None
        self._sim_epoch = None
        self._last_draw = 0.0
        self._last_live_plot_at = 0.0
        self._plotted_live_rows = 0
        self._last_playback_state = None
        self._last_live_state = None
        self._hardware_run_token = 0
        self._build()
        root.after(50, self._tick)
        root.protocol("WM_DELETE_WINDOW", self.close)

    def _build(self):
        top = ttk.Frame(self.root, padding=10); top.pack(fill="x")
        self.start = tk.StringVar(value="40")
        self.target = tk.StringVar(value="45")
        self.settling = tk.StringVar(value="1.0")
        self.control_hz = tk.StringVar(value="10")
        for label, var in (("Start angle (°)", self.start), ("Target angle (°)", self.target),
                           ("Settling time (s)", self.settling)):
            ttk.Label(top, text=label).pack(side="left", padx=(0, 4))
            ttk.Entry(top, textvariable=var, width=7).pack(side="left", padx=(0, 16))
        ttk.Label(top, text="Control Hz").pack(side="left", padx=(0, 4))
        ttk.Combobox(top, textvariable=self.control_hz, values=("5", "10", "20"),
                     state="readonly", width=3).pack(side="left", padx=(0, 12))
        self.front_to_wall = tk.BooleanVar(value=True)
        ttk.Checkbutton(top, text="Front thrust → wall", variable=self.front_to_wall).pack(side="left", padx=(0, 8))
        ttk.Button(top, text="Simulate", command=self.run_simulation).pack(side="left", padx=4)
        ttk.Button(top, text="Simulate IMU +5°", command=self.simulate_current_plus_five).pack(side="left", padx=4)
        ttk.Button(top, text="Replay simulation", command=self.replay_simulation).pack(side="left", padx=4)
        ttk.Button(top, text="Run servos + simulation", command=self.run_hardware).pack(side="left", padx=4)
        ttk.Button(top, text="Run LIVE controller", command=self.run_live).pack(side="left", padx=4)
        ttk.Button(top, text="Stop", command=self.stop).pack(side="left", padx=4)
        ttk.Label(top, text="Hardware mode").pack(side="left", padx=(12, 3))
        self.hardware_mode = tk.StringVar(value="Servo only")
        ttk.Combobox(top, textvariable=self.hardware_mode,
                     values=("Servo only", "Powered (restrained)", "Live controller", "Manual thrust"),
                     state="readonly", width=20).pack(side="left")
        self.status = tk.StringVar(value="Simulation only. ESC commands remain disabled in hardware mode.")
        ttk.Label(self.root, textvariable=self.status, padding=(12, 2), font=("TkDefaultFont", 10, "bold"),
                  wraplength=1300).pack(fill="x")
        self.connection_status = tk.StringVar(value="Robot disconnected")
        ttk.Label(self.root, textvariable=self.connection_status, padding=(12, 0)).pack(fill="x")
        self.thrust_status = tk.StringVar(value="ESCs disarmed; thrust shown in the simulation is predicted")
        ttk.Label(self.root, textvariable=self.thrust_status, padding=(12, 0)).pack(fill="x")
        imu = ttk.Frame(self.root, padding=(10, 3)); imu.pack(fill="x")
        self.imu_status = tk.StringVar(value="IMU: connect robot to see live pitch, roll and acceleration")
        ttk.Label(imu, textvariable=self.imu_status, font=("TkDefaultFont", 10, "bold"),
                  wraplength=850).pack(side="left", fill="x", expand=True)
        ttk.Label(imu, text="Known chassis angle now (°)").pack(side="left", padx=(8, 3))
        self.known_chassis_angle = tk.StringVar(value="0")
        ttk.Entry(imu, textvariable=self.known_chassis_angle, width=7).pack(side="left")
        self.imu_sign = tk.StringVar(value=str(self.imu_reference.sign) if self.imu_reference else "1")
        ttk.Combobox(imu, textvariable=self.imu_sign, values=("1", "-1"),
                     state="readonly", width=3).pack(side="left", padx=4)
        ttk.Button(imu, text="Set IMU reference", command=self.set_imu_reference).pack(side="left", padx=3)

        self.fig = Figure(figsize=(13, 6), constrained_layout=True)
        grid = self.fig.add_gridspec(3, 2, height_ratios=(3, 1, 1))
        self.axes = (self.fig.add_subplot(grid[0, 0]), self.fig.add_subplot(grid[0, 1]))
        self.angle_ax = self.fig.add_subplot(grid[1, :])
        self.servo_ax = self.fig.add_subplot(grid[2, 0])
        self.thrust_ax = self.fig.add_subplot(grid[2, 1])
        self.angle_ax.set(title="Chassis angle: simulation and live IMU", xlabel="Playback time (s)", ylabel="Angle (°)")
        self.angle_ax.grid(alpha=.25)
        self.servo_ax.set(title="Live servo commands (not position feedback)", xlabel="Time (s)", ylabel="Angle (°)")
        self.thrust_ax.set(title="Live thrust commands (bench estimate)", xlabel="Time (s)", ylabel="N")
        self.servo_lines = [self.servo_ax.plot([], [], label=side)[0] for side in ("rear", "front")]
        self.thrust_lines = [self.thrust_ax.plot([], [], label=side)[0] for side in ("rear", "front")]
        self.servo_ax.legend(fontsize=7); self.thrust_ax.legend(fontsize=7)
        self.measured_angle_line = None
        self.angle_cursor = None
        self.canvas = FigureCanvasTkAgg(self.fig, master=self.root)
        self.canvas.get_tk_widget().pack(fill="both", expand=True, padx=8)
        self.readout = tk.StringVar(value="Simulate to see the moving model and stationary servo reference.")
        ttk.Label(self.root, textvariable=self.readout, padding=(12, 2), wraplength=1300).pack(fill="x")
        self.time_var = tk.DoubleVar(value=0)
        self.timeline = ttk.Scale(self.root, from_=0, to=1, variable=self.time_var, command=self._timeline)
        self.timeline.pack(fill="x", padx=14, pady=5)

        bench = ttk.LabelFrame(self.root, text="Physical servos: pulse sliders and saved positions", padding=8)
        bench.pack(fill="x", padx=10, pady=5)
        row = ttk.Frame(bench); row.pack(fill="x")
        ttk.Button(row, text="Connect robot", command=self.connect).pack(side="left", padx=4)
        ttk.Button(row, text="Save both up-facing zeros", command=self.save_zeros).pack(side="left", padx=4)
        ttk.Label(row, text="Point both motors up, then save zero. Move each to face down and mark 180°.").pack(side="left", padx=12)
        self.pulse_vars = []
        self.pulse_info = []
        for index, side in enumerate(("rear", "front")):
            line = ttk.Frame(bench); line.pack(fill="x", pady=4)
            ttk.Label(line, text=f"{index+1} {side}", width=9).pack(side="left")
            var = tk.DoubleVar(value=1500)
            scale = ttk.Scale(line, from_=500, to=2500, variable=var,
                              command=lambda value, i=index: self._pulse_changed(i, value))
            scale.pack(side="left", fill="x", expand=True, padx=6)
            self.pulse_vars.append(var)
            info = tk.StringVar()
            self.pulse_info.append(info)
            ttk.Label(line, textvariable=info, width=70).pack(side="left", padx=5)
            ttk.Button(line, text="Set low", command=lambda s=side: self.set_bound(s, "lower")).pack(side="left", padx=2)
            ttk.Button(line, text="Set high", command=lambda s=side: self.set_bound(s, "upper")).pack(side="left", padx=2)
            ttk.Button(line, text="Mark face down", command=lambda s=side: self.mark_down(s)).pack(side="left", padx=2)
        ttk.Label(bench, text="Sliders are commanded PWM pulses, not measured positions. Low/high marks are optional; "
                  "use them to extend the checked range beyond the up/down poses. "
                  "The up/down pulse marks determine each servo's actual path. Brushless motor power stays disconnected in servo-only mode.",
                  wraplength=1320).pack(anchor="w", pady=(5, 0))
        self._update_pulse_info()
        motors = ttk.Frame(bench); motors.pack(fill="x", pady=4)
        ttk.Label(motors, text="Manual thrust (N):").pack(side="left")
        self.motor_vars = [tk.DoubleVar(value=0), tk.DoubleVar(value=0)]
        for side, var in zip(("rear", "front"), self.motor_vars):
            ttk.Label(motors, text=side).pack(side="left", padx=(8, 2))
            ttk.Scale(motors, from_=0, to=min(14.715, self.shared_motor_curves.rear.thrust_N[-1]),
                      variable=var, command=self._manual_slider).pack(side="left", fill="x", expand=True)
        ttk.Button(motors, text="Start manual thrust", command=self.start_manual).pack(side="left", padx=6)
        ttk.Label(bench, text="Manual thrust uses the shared bench curve. Zero both sliders before arming. "
                  "Run LIVE controller uses real IMU pitch and transmitted pitch rate; Stop disarms both modes.",
                  wraplength=1320).pack(anchor="w")

    def _background(self, fn):
        def work():
            try: self.events.put(("ok", fn()))
            except Exception as exc: self.events.put(("error", str(exc)))
        threading.Thread(target=work, daemon=True).start()

    def connect(self):
        if ((self.live and self.live.state in ("READY", "ARMING", "RUNNING")) or
                (self.manual and self.manual.state in ("ARMING", "RUNNING")) or
                (self.playback and self.playback.state in ("READY", "ENABLED", "RUNNING", "PAUSED"))):
            messagebox.showerror("Robot connection", "Stop the active hardware mode before reconnecting")
            return
        powered = self.hardware_mode.get() != "Servo only"
        if self.link and not self.link.closed:
            try:
                self.link.assert_safe()
                if self.link.servo_only == powered:
                    self.link.disconnect()
                    self.link = None
                else:
                    self.status.set("Robot already connected")
                    return
            except HardwareError:
                self.link.disconnect()
                self.link = None
        self.status.set("Connecting to Pi and Teensy…")
        def work():
            link = PoweredPiLink() if powered else PiLink()
            try:
                link.connect()
                deadline = time.monotonic() + 3
                while time.monotonic() < deadline:
                    try: link.assert_safe(); break
                    except HardwareError: time.sleep(.05)
                link.assert_safe()
            except Exception:
                link.disconnect()
                raise
            self.link = link
            current = [pulse_for_command(cmd, zero, direction) for cmd, zero, direction in
                       zip(link.latest["gimbal_deg"], link.zeros, FIRMWARE_DIRECTION)]
            return ("connected", current)
        self._background(work)

    def set_imu_reference(self):
        try:
            if not self.link: raise HardwareError("Connect robot first")
            self.link.assert_safe()
            raw = self.link.latest["pitch_deg"]
            angle = float(self.known_chassis_angle.get())
            sign = int(self.imu_sign.get())
            if not np.isfinite(raw): raise HardwareError("IMU pitch is unavailable; wait for it to become live")
            if not np.isfinite(angle) or sign not in (-1, 1):
                raise HardwareError("Enter a finite known chassis angle and select pitch sign ±1")
            self.imu_reference = ImuReference(raw, angle, sign)
            self.imu_reference.save(IMU_REF_PATH)
            self.last_imu_sample = None  # reset pitch-difference rate after changing reference
            self.estimated_pitch_rate = float("nan")
            self.status.set(f"IMU reference saved: raw pitch {raw:.1f}° = chassis {angle:.1f}°, sign {sign:+d}. "
                            "Move the nose up to verify the displayed chassis angle increases.")
        except (ValueError, HardwareError, OSError) as exc:
            messagebox.showerror("IMU reference", str(exc))

    def _consume_imu(self):
        if not self.link: return False
        updated = False
        while True:
            try: sample = self.link.telemetry_queue.get_nowait()
            except queue.Empty: break
            updated = True
            angle = (self.imu_reference.chassis_angle(sample["pitch_deg"])
                     if self.imu_reference else float("nan"))
            rate = float("nan")
            rate_source = "pitch difference estimate"
            gyro_rate = sample.get("pitch_rate_dps", float("nan"))
            if self.imu_reference and np.isfinite(gyro_rate):
                rate = self.imu_reference.sign * gyro_rate
                rate_source = "gyro-derived pitch rate"
            previous = self.last_imu_sample
            if not np.isfinite(rate) and previous and np.isfinite(angle) and np.isfinite(previous["chassis_angle_deg"]):
                dt = (sample["received_monotonic_ns"] - previous["received_monotonic_ns"]) * 1e-9
                if .005 < dt < .5:
                    instant = (angle - previous["chassis_angle_deg"]) / dt
                    self.estimated_pitch_rate = (instant if not np.isfinite(self.estimated_pitch_rate)
                                                 else .35 * instant + .65 * self.estimated_pitch_rate)
                    rate = self.estimated_pitch_rate
                else:
                    self.estimated_pitch_rate = float("nan")
            enriched = {**sample, "chassis_angle_deg": angle, "estimated_pitch_rate_deg_s": rate,
                        "rate_source": rate_source}
            comparison = None
            epoch = (self.live.epoch_s if self.live and self.live.state in ("RUNNING", "COMPLETE", "ABORT")
                     else self.playback.epoch_s if self.playback else None)
            if (self.traj and self.imu_reference and epoch is not None):
                comparison = compare_to_simulation(
                    self.traj, self.imu_reference, sample["pitch_deg"],
                    sample["received_monotonic_ns"], epoch)
            enriched["comparison"] = comparison
            if comparison:
                self.comparison_points.append((comparison["simulation_time_s"],
                                               comparison["measured_chassis_angle_deg"]))
                if self.measured_angle_line is not None:
                    points = np.asarray(self.comparison_points)
                    self.measured_angle_line.set_data(points[:, 0], points[:, 1])
                    if not (self.live and self.live.state == "RUNNING"):
                        self.canvas.draw_idle()
            self.last_imu_sample = enriched
            ax, ay, az = sample["accel_g"]
            rear_pct, front_pct = sample["esc_pct"]
            rear_esc_us, front_esc_us = 1000 + rear_pct * 10, 1000 + front_pct * 10
            rear_thrust_est = self.shared_motor_curves.rear.estimated_thrust_for_pulse(rear_esc_us)
            front_thrust_est = self.shared_motor_curves.front.estimated_thrust_for_pulse(front_esc_us)
            self.imu_log.append({
                "received_monotonic_ns": sample["received_monotonic_ns"],
                "teensy_time_ms": sample["time_ms"],
                "raw_pitch_deg": sample["pitch_deg"],
                "raw_roll_deg": sample["roll_deg"],
                "raw_yaw_deg": sample["yaw_deg"],
                "accel_x_g": ax, "accel_y_g": ay, "accel_z_g": az,
                "chassis_angle_deg": angle, "estimated_pitch_rate_deg_s": rate,
                "raw_pitch_rate_dps": gyro_rate, "rate_source": rate_source,
                "simulation_time_s": comparison["simulation_time_s"] if comparison else float("nan"),
                "simulated_angle_deg": comparison["simulated_angle_deg"] if comparison else float("nan"),
                "angle_error_deg": comparison["angle_error_deg"] if comparison else float("nan"),
                "rear_esc_pct": rear_pct, "front_esc_pct": front_pct,
                "rear_thrust_est_N": rear_thrust_est,
                "front_thrust_est_N": front_thrust_est,
            })
            self.thrust_status.set(
                f"ESC {'ARMED' if sample['armed'] else 'disarmed'} | Teensy throttle rear/front "
                f"{rear_pct:.1f}/{front_pct:.1f}% | thrust from shared bench curve "
                f"{rear_thrust_est:.1f}/{front_thrust_est:.1f} N estimated, not measured")
        if updated:
            s = self.last_imu_sample
            if np.isfinite(s["pitch_deg"]):
                mapped = (f"chassis {s['chassis_angle_deg']:.1f}°  |  "
                          if np.isfinite(s["chassis_angle_deg"]) else "chassis reference unset  |  ")
                rate = (f"{s['rate_source']} {s['estimated_pitch_rate_deg_s']:.1f}°/s  |  "
                        if np.isfinite(s["estimated_pitch_rate_deg_s"]) else "")
                ax, ay, az = s["accel_g"]
                self.imu_status.set(f"LIVE IMU: raw pitch {s['pitch_deg']:.1f}°  |  {mapped}{rate}"
                                    f"roll {s['roll_deg']:.1f}°  |  accel {ax:.2f}, {ay:.2f}, {az:.2f} g")
                if s["comparison"]:
                    compare = s["comparison"]
                    self.imu_status.set(self.imu_status.get() +
                                        f"  |  sim {compare['simulated_angle_deg']:.1f}°"
                                        f"  |  real−sim {compare['angle_error_deg']:+.1f}°")
            else:
                self.imu_status.set("IMU telemetry live, but orientation is unavailable or calibrating")
        return updated

    def _save_imu(self):
        if not self.imu_log: return
        if self.folder:
            folder = self.folder
        else:
            folder = Path("experiments") / ("imu_session_" + datetime.now().strftime("%Y_%m_%d_%H_%M_%S"))
            self.folder = folder
        save_imu_log(folder, list(self.imu_log))
        (folder / "hardware_angle_summary.json").write_text(
            json.dumps(summarize_angle_comparison(self.imu_log), indent=2) + "\n")
        if self.imu_reference:
            self.imu_reference.save(folder / "imu_reference.json")

    def _pulse_changed(self, index, value):
        if self._setting_sliders: return
        if self.playback and self.playback.state == "RUNNING":
            self._setting_sliders = True
            try: self.pulse_vars[index].set(self.targets[index])
            finally: self._setting_sliders = False
            self.status.set("Stop servo playback before moving a pulse slider")
            return
        if self.playback and self.playback.state in ("READY", "ENABLED", "PAUSED"):
            self.playback.stop()
            self.status.set("Prepared playback stopped; pulse slider is active")
        self.targets[index] = float(value)
        self._update_pulse_info()
        if self._pulse_job is not None: self.root.after_cancel(self._pulse_job)
        self._pulse_job = self.root.after(70, self._send_pulses)

    def _send_pulses(self):
        self._pulse_job = None
        if not self.link or self.link.closed: return
        try:
            self.link.assert_safe()
            commands = [command_for_pulse(p, z, d) for p, z, d in
                        zip(self.targets, self.link.zeros, FIRMWARE_DIRECTION)]
            self.link.send_servos(*commands)
            self.status.set(f"Servo pulse targets: rear {self.targets[0]:.0f} µs, front {self.targets[1]:.0f} µs. Physical positions are visual only.")
        except HardwareError as exc:
            self.status.set(str(exc))

    def _update_pulse_info(self):
        for i, side in enumerate(("rear", "front")):
            p = getattr(self.cal, side)
            zero = "?" if p.zero_us is None else f"{p.zero_us:.0f}"
            down = "?" if p.down_us is None else f"{p.down_us:.0f}"
            low = f"{p.lower_us:.0f}" if p.lower_saved else "unset"
            high = f"{p.upper_us:.0f}" if p.upper_saved else "unset"
            reported = "—"
            if self.link and not self.link.closed and self.link.latest and self.link.zeros:
                reported = f"{pulse_for_command(self.link.latest['gimbal_deg'][i], self.link.zeros[i], FIRMWARE_DIRECTION[i]):.0f}"
            self.pulse_info[i].set(f"target {self.targets[i]:.0f} | Teensy cmd {reported} µs | zero {zero} | down {down} | safe {low}–{high}")

    def _load_saved_calibration(self):
        if CAL_PATH.exists():
            self.cal = PulseCalibration.load(CAL_PATH)
            self._update_pulse_info()

    def _current_settled(self, index):
        if not self.link or self.link.closed: raise HardwareError("Connect robot first")
        self.link.assert_safe()
        cmd = command_for_pulse(self.targets[index], self.link.zeros[index], FIRMWARE_DIRECTION[index])
        if abs(self.link.latest["gimbal_deg"][index] - cmd) > 1:
            raise HardwareError("Wait for the servo's command estimate to reach the slider target")

    def save_zeros(self):
        try:
            if self.playback and self.playback.state in ("READY", "ENABLED", "RUNNING", "PAUSED"):
                raise HardwareError("Stop playback before saving zeros")
            for i in (0, 1): self._current_settled(i)
            if not messagebox.askyesno("Save up-facing zeros",
                    "Are BOTH motor faces pointing straight up with the chassis horizontal and supported? "
                    "Brushless motor power must be disconnected."):
                return
            targets = tuple(self.targets)
            def work():
                time.sleep(.3)
                zeros = self.link.capture_servo_zeros()
                return ("zeros", zeros, targets)
            self._background(work)
        except HardwareError as exc: messagebox.showerror("Servo zero", str(exc))

    def set_bound(self, side, which):
        try:
            index = 0 if side == "rear" else 1
            self._current_settled(index)
            p = getattr(self.cal, side)
            pulse = self.targets[index]
            previous = (p.lower_us, p.upper_us, p.lower_saved, p.upper_saved)
            if which == "lower": p.lower_us, p.lower_saved = pulse, True
            else: p.upper_us, p.upper_saved = pulse, True
            try: p.bounds()
            except HardwareError:
                p.lower_us, p.upper_us, p.lower_saved, p.upper_saved = previous
                raise
            self.cal.save(CAL_PATH)
            self._update_pulse_info()
            self.status.set(f"{side} safe {which} pulse saved at {pulse:.0f} µs")
        except HardwareError as exc: messagebox.showerror("Safe pulse bound", str(exc))

    def mark_down(self, side):
        try:
            index = 0 if side == "rear" else 1
            if not self.link or self.link.closed: raise HardwareError("Connect robot first")
            self.link.assert_safe()
            self._load_saved_calibration()
            p = getattr(self.cal, side)
            if p.zero_us is None: raise HardwareError("Save both up-facing zeros first")
            pulse = float(self.targets[index])
            if self._pulse_job is not None:
                self.root.after_cancel(self._pulse_job)
                self._pulse_job = None
            self._send_pulses()
            if not messagebox.askyesno("Mark face-down position",
                    f"Is the {side} motor physically facing straight DOWN, 180° from its saved up-facing zero?"):
                return
            if abs(pulse - p.zero_us) < 50:
                raise HardwareError(f"{side}: the down-facing mark must be at least 50 µs from its up-facing zero")
            p.down_us = pulse
            self.cal.save(CAL_PATH)
            self._update_pulse_info()
            self.status.set(f"SAVED {side} face-down mark: {pulse:.0f} µs. "
                            "The down value is now shown beside the slider.")
        except (HardwareError, OSError) as exc: messagebox.showerror("Face-down mark", str(exc))

    def run_simulation(self):
        if (self.live and self.live.state in ("READY", "ARMING", "RUNNING")) or (self.manual and self.manual.state in ("ARMING", "RUNNING")):
            messagebox.showerror("Simulation", "Stop active hardware control before recomputing the preview")
            return
        if self.playback and self.playback.state in ("READY", "ENABLED", "RUNNING", "PAUSED"):
            messagebox.showerror("Simulation", "Stop servo playback before computing another trajectory")
            return
        try:
            config = Config(start_angle_deg=float(self.start.get()), end_angle_deg=float(self.target.get()),
                            settling_time=float(self.settling.get()), control_freq=int(self.control_hz.get()),
                            front_thrust_to_wall=bool(self.front_to_wall.get()),
                            mode="realistic").validate()
        except ValueError as exc:
            messagebox.showerror("Simulation inputs", str(exc)); return
        self.status.set("Computing simulation…")
        def work():
            traj = simulate(config)
            return ("simulation", traj, save_trajectory(traj))
        self._background(work)

    def simulate_current_plus_five(self):
        try:
            if not self.link or self.link.closed or self.imu_reference is None:
                raise HardwareError("Connect robot and set the IMU reference first")
            self.link.assert_telemetry()
            sample = self.link.latest
            angle = self.imu_reference.chassis_angle(sample["pitch_deg"])
            rate = self.imu_reference.sign * sample.get("pitch_rate_dps", float("nan"))
            if not np.isfinite(angle) or not np.isfinite(rate) or abs(rate) > 3:
                raise HardwareError("Hold the robot still before capturing its starting angle")
            if not 5 < angle < 80:
                raise HardwareError("A +5° live target must remain inside the 5–85° experiment range")
            self.start.set(f"{angle:.1f}")
            self.target.set(f"{angle + 5:.1f}")
            self.run_simulation()
        except HardwareError as exc:
            messagebox.showerror("Simulate IMU +5°", str(exc))

    def replay_simulation(self):
        if not self.traj:
            self.status.set("Click Simulate first")
            return
        if self.playback and self.playback.state == "RUNNING":
            self.status.set("Servo playback is using the timeline; stop it before replaying simulation alone")
            return
        self._sim_epoch = time.monotonic()
        self._draw(0)
        self.status.set("Replaying stored simulation at 1×; no hardware commands")

    def run_hardware(self):
        try:
            if (self.live and self.live.state in ("READY", "ARMING", "RUNNING")) or (self.manual and self.manual.state in ("ARMING", "RUNNING")):
                raise HardwareError("Stop live or manual thrust mode before stored playback")
            if self.traj is None: raise HardwareError("Click Simulate first")
            if self.traj.status != "Completed": raise HardwareError(f"Simulation stopped: {self.traj.status}")
            if not self.link or self.link.closed: raise HardwareError("Connect robot first")
            self.link.assert_safe()
            self._load_saved_calibration()
            if self.hardware_mode.get() not in ("Servo only", "Powered (restrained)"):
                raise HardwareError("Choose Servo only or Powered (restrained) for stored playback")
            powered = self.hardware_mode.get() == "Powered (restrained)"
            if self.link.servo_only == powered:
                raise HardwareError("Hardware mode changed after connection; click Connect robot again "
                                    "and reboot Teensy if leaving servo-only mode")
            required = self.cal.required_pulses(self.traj, self.link.zeros)
            extensions = []
            for side in ("rear", "front"):
                p = getattr(self.cal, side)
                low = p.lower_us if p.lower_saved else min(p.zero_us, p.down_us)
                high = p.upper_us if p.upper_saved else max(p.zero_us, p.down_us)
                needed_low, needed_high = required[side]
                if needed_low < low - .1 or needed_high > high + .1:
                    extensions.append(f"{side}: checked up/down {low:.0f}–{high:.0f} µs; "
                                      f"simulation needs {needed_low:.0f}–{needed_high:.0f} µs")
            if extensions:
                detail = "\n".join(extensions)
                if not messagebox.askyesno("Servo path beyond marked poses",
                        detail + "\n\nHave you already moved each slider through the required pulse range and "
                        "visually checked that the servo and linkage clear it? "
                        "Choose No to check those positions before running."):
                    self.status.set("Check the listed pulse positions with the sliders, then click Run again")
                    return
                for side in ("rear", "front"):
                    p = getattr(self.cal, side)
                    low, high = required[side]
                    if low < (p.lower_us if p.lower_saved else min(p.zero_us, p.down_us)):
                        p.lower_us, p.lower_saved = max(500.0, float(np.floor(low))), True
                    if high > (p.upper_us if p.upper_saved else max(p.zero_us, p.down_us)):
                        p.upper_us, p.upper_saved = min(2500.0, float(np.ceil(high))), True
                self.cal.save(CAL_PATH)
                self._update_pulse_info()
            mapping = self.cal.hardware_mapping(self.link.zeros)
            if self.playback and self.playback.state in ("READY", "ENABLED", "RUNNING", "PAUSED"):
                raise HardwareError("Playback already prepared or running; click Stop before a new run")
            if powered:
                curves = MotorCurves.shared(SHARED_BENCH_PATH)
                playback = PoweredPlayback(self.link, mapping, self.traj, curves, self.imu_reference)
            else:
                playback = ServoPlayback(self.link, mapping, self.traj, allow_servo_lag=True)
            self.playback = playback
            self._hardware_run_token += 1
            token = self._hardware_run_token
            self.status.set("Moving servos to the simulation's starting orientations…")
            self._background(lambda: (playback.initialize(), ("ready", token))[1])
        except (HardwareError, ValueError) as exc: messagebox.showerror("Servo playback", str(exc))

    def stop(self):
        self._hardware_run_token += 1
        self._sim_epoch = None
        if self.live:
            self.live.stop()
            self.live = None
        if self.manual:
            self.manual.stop()
            self.manual = None
        if self.playback:
            self.playback.stop()
            if self.folder and self.playback.logs: save_playback_log(self.folder, self.playback.logs)
        elif self.link and not self.link.closed:
            try: self.link.send_stop()
            except HardwareError: pass
        self._save_imu()
        self.status.set("Stopped; ESCs disarmed. Servos requested to saved up-facing zeros when calibrated.")

    def _manual_slider(self, _value):
        if self.manual and self.manual.state in ("ARMING", "RUNNING"):
            try: self.manual.set_targets(*(v.get() for v in self.motor_vars))
            except HardwareError as exc: self.status.set(str(exc))

    def start_manual(self):
        try:
            if self.hardware_mode.get() != "Manual thrust" or not isinstance(self.link, PoweredPiLink):
                raise HardwareError("Choose Manual thrust mode, then Connect robot")
            if self.live and self.live.state in ("READY", "ARMING", "RUNNING"):
                raise HardwareError("Stop the live controller first")
            if self.manual and self.manual.state in ("ARMING", "RUNNING"):
                raise HardwareError("Manual thrust is already active")
            if self.playback and self.playback.state in ("READY", "ENABLED", "RUNNING", "PAUSED"):
                raise HardwareError("Stop stored playback first")
            if any(v.get() > .01 for v in self.motor_vars):
                raise HardwareError("Set both manual thrust sliders to zero before arming")
            bench = ManualThrust(self.link, self.shared_motor_curves)
            if not messagebox.askyesno("Arm manual thrust", "This arms both ESCs. Is the robot restrained, guarded, "
                    "with an independent power cutoff ready? The sliders will command real motor thrust."):
                return
            bench.start(authorized=True)
            self.manual = bench
            self.status.set("ESC arming: holding minimum pulse for 3 seconds. Stop disarms.")
        except (HardwareError, ValueError) as exc: messagebox.showerror("Manual thrust", str(exc))

    def run_live(self):
        try:
            if self.hardware_mode.get() != "Live controller" or not isinstance(self.link, PoweredPiLink):
                raise HardwareError("Choose Live controller mode, then Connect robot")
            if not self.traj or self.traj.status != "Completed":
                raise HardwareError("Run a completed simulation preview first")
            if self.manual and self.manual.state in ("ARMING", "RUNNING"):
                raise HardwareError("Stop manual thrust first")
            if self.playback and self.playback.state in ("READY", "ENABLED", "RUNNING", "PAUSED"):
                raise HardwareError("Stop stored playback first")
            if self.live and self.live.state in ("READY", "ARMING", "RUNNING"):
                raise HardwareError("Live controller already prepared or running")
            self._load_saved_calibration()
            mapping = self.cal.hardware_mapping(self.link.zeros)
            c = self.traj.config
            if c.control_freq not in (5, 10, 20):
                raise HardwareError("Choose 5, 10 or 20 Hz control; Teensy telemetry remains at 20 Hz")
            runner = LiveController(self.link, mapping, c, self.shared_motor_curves,
                                    self.imu_reference, self.folder / "live_control.csv")
            self.live = runner
            self._last_live_state = None
            self._plotted_live_rows = 0
            self._last_live_plot_at = 0.0
            self.status.set("Positioning physical servos for LIVE control with ESCs disarmed…")
            self._background(lambda: (runner.initialize(), ("live_ready", runner))[1])
        except (HardwareError, ValueError) as exc: messagebox.showerror("Live controller", str(exc))

    def _timeline(self, value):
        if self._setting_time: return
        if abs(float(value) - self._display_time) < 1e-4: return
        if self.playback and self.playback.state == "RUNNING": return
        self._sim_epoch = None
        self._draw(float(value))

    def _draw(self, t):
        draw_period = .15 if self.live and self.live.state == "RUNNING" else .045
        if not self.traj or time.monotonic() - self._last_draw < draw_period: return
        self._last_draw = time.monotonic()
        t = float(np.clip(t, 0, self.traj.duration))
        out = draw_views(self.axes, self.traj, t)
        if self.angle_cursor is not None:
            self.angle_cursor.set_xdata([t, t])
        imu_angle = float("nan")
        if (self.last_imu_sample and self.link and not self.link.closed
                and time.monotonic() - self.link.last_rx < .5):
            imu_angle = self.last_imu_sample["chassis_angle_deg"]
            draw_imu_chassis_overlay(self.axes[0], self.traj.config, imu_angle)
        self.canvas.draw_idle()
        j = self.traj.sample_index(t)
        s, c = self.traj.samples, self.traj.config
        self.readout.set(
            f"t {t:.2f}s | simulated chassis {np.degrees(s['theta'][j]):.1f}° | "
            f"rear servo command/expected {np.degrees(s['command_al'][j]):.1f}/{np.degrees(s['actual_al'][j]):.1f}° | "
            f"front {np.degrees(s['command_ar'][j]):.1f}/{np.degrees(s['actual_ar'][j]):.1f}° | "
            f"simulated thrust rear/front {c.F_max*s['actual_fl'][j]:.1f}/{c.F_max*s['actual_fr'][j]:.1f} N | "
            f"predicted wall/floor {out.forces[0]:.1f}/{out.forces[1]:.1f} N"
            + (f" | LIVE IMU chassis {imu_angle:.1f}°" if np.isfinite(imu_angle) else ""))
        self._display_time = t
        self._setting_time = True
        try: self.time_var.set(t)
        finally: self._setting_time = False

    def _tick(self):
        while True:
            try: kind, payload = self.events.get_nowait()
            except queue.Empty: break
            if kind == "error":
                self.status.set(payload); messagebox.showerror("VertiGo", payload)
            elif payload[0] == "connected":
                self._load_saved_calibration()
                self._setting_sliders = True
                self.targets = [float(v) for v in payload[1]]
                for var, value in zip(self.pulse_vars, self.targets): var.set(value)
                self._setting_sliders = False
                self._update_pulse_info()
                self.status.set("Connected in servo-only mode; ESC arm locked out." if self.link.servo_only else
                                "Connected for powered setup; ESCs disarmed. No motor commands until an approved run.")
            elif payload[0] == "zeros":
                self._load_saved_calibration()
                zeros, targets = payload[1], payload[2]
                for side, zero, pulse in zip(("rear", "front"), zeros, targets):
                    p = getattr(self.cal, side)
                    p.zero_us, p.firmware_zero_deg = pulse, zero
                self.cal.save(CAL_PATH)
                self._update_pulse_info()
                self.status.set("Up-facing zeros saved. Existing down and safe pulse marks were preserved; "
                                "re-mark them only if the physical setup changed.")
            elif payload[0] == "simulation":
                self.traj, self.folder = payload[1], payload[2]
                self.comparison_points.clear()
                self.angle_ax.clear()
                self.angle_ax.plot(self.traj.samples["time"],
                                   np.degrees(self.traj.samples["theta"]), color="tab:blue", label="simulation")
                self.measured_angle_line, = self.angle_ax.plot([], [], color="crimson", label="real IMU")
                self.angle_ax.axhline(self.traj.config.end_angle_deg, color="gray", ls="--", label="target")
                self.angle_cursor = self.angle_ax.axvline(0, color="black", lw=1)
                self.angle_ax.set(xlim=(0, max(self.traj.duration, .001)),
                                  xlabel="Playback time (s)", ylabel="Chassis angle (°)")
                self.angle_ax.grid(alpha=.25)
                self.angle_ax.legend(loc="best", fontsize=8)
                self.timeline.configure(to=max(self.traj.duration, .001))
                summary = summarize(self.traj)
                self.status.set(f"Simulation {self.traj.status}: final {summary['final_deg']:.2f}°, "
                                f"settling {summary['observed_settling_s']}s, "
                                f"contact-margin violations {summary['contact_margin_violations']}. "
                                "Simulated thrust only; motors remain off.")
                try:
                    preview = preview_shared_bench_curve(self.traj, SHARED_BENCH_PATH)
                    self.status.set(self.status.get() +
                                    f" Shared-bench ESC preview: rear {np.min(preview[:,0]):.0f}–{np.max(preview[:,0]):.0f} µs, "
                                    f"front {np.min(preview[:,1]):.0f}–{np.max(preview[:,1]):.0f} µs.")
                except (OSError, ValueError) as exc:
                    self.status.set(self.status.get() + f" ESC preview unavailable: {exc}")
                self._sim_epoch = time.monotonic()
                self._draw(0)
            elif payload[0] == "ready":
                if (payload[1] != self._hardware_run_token or self.playback is None
                        or self.playback.state != "READY"):
                    continue
                powered = isinstance(self.playback, PoweredPlayback)
                if powered:
                    c, s = self.traj.config, self.traj.samples
                    rear_path = ("clockwise" if self.playback.cal.rear.clockwise_branch
                                 else "counterclockwise")
                    prompt = ("This will ARM both ESCs and send the stored thrust commands. "
                              "The robot must be restrained, with propeller guards, operator separation, "
                              "and an independent power cutoff ready. The real motors start from zero thrust "
                              "while the analytical simulation starts at its feasible thrust, so early angle "
                              "differences are expected. "
                              f"Saved rear up-to-down path is {rear_path}; visually verify this path. "
                              f"Predicted minimum wall/floor reactions are {np.min(s['Fw']):.1f}/"
                              f"{np.min(s['Nf']):.1f} N (requested {c.Fw_min:.1f}/{c.Nf_min:.1f} N). "
                              "Start this restrained powered run now?")
                else:
                    prompt = ("Servos are at the starting pose. Is the robot supported with servo paths clear "
                              "and brushless motor power disconnected? Start 1x servo-only playback now?")
                if messagebox.askyesno("Start powered run" if powered else "Start servo-only run", prompt):
                    try:
                        self.playback.enable()
                        self.playback.start(authorized=True)
                        self._sim_epoch = None
                        self.status.set("POWERED run: ESC pulses and servos following stored simulation; Stop disarms." if powered else
                                        "Servo-only playback running with simulated thrust display. No ESC commands sent.")
                    except HardwareError as exc: messagebox.showerror("Playback", str(exc))
                else:
                    self.playback.stop()
            elif payload[0] == "live_ready":
                runner = payload[1]
                if runner is not self.live or runner.state != "READY": continue
                c = runner.c
                if messagebox.askyesno("Start LIVE controller",
                        f"Measured IMU start angle {runner.reference.chassis_angle(runner.link.latest['pitch_deg']):.1f}°, "
                        f"target {c.end_angle_deg:.1f}°, duration {c.duration:.1f}s. "
                        f"Simulation predicted minimum wall/floor reactions "
                        f"{np.min(self.traj.samples['Fw']):.1f}/{np.min(self.traj.samples['Nf']):.1f} N "
                        f"versus requested {c.Fw_min:.1f}/{c.Nf_min:.1f} N; "
                        f"{sum('thrust points away' in warning for warning in self.traj.warnings)} "
                        "simulated away-from-wall thrust warnings. "
                        f"This will ARM both ESCs, hold minimum pulse for 3 seconds, then run SLSQP "
                        f"from the LIVE IMU at {c.control_freq} Hz. "
                        "Robot restrained, propeller guards on, operator clear, independent power cutoff ready?"):
                    try:
                        runner.start(authorized=True)
                        self.comparison_points.clear()
                        self._sim_epoch = None
                        self.status.set("ESC arming: holding minimum pulse for 3 seconds, then live control begins. Stop disarms.")
                    except HardwareError as exc: messagebox.showerror("Live controller", str(exc))
                else:
                    runner.stop()
        imu_updated = self._consume_imu()
        if self.link and not self.link.closed:
            age = time.monotonic() - self.link.last_rx
            esc_state = ("servo-only lock active" if self.link.servo_only_confirmed else
                         "ESC ARMED" if self.link.latest and self.link.latest["armed"] else "ESC disarmed")
            self.connection_status.set(f"Pi connected | Teensy telemetry {'live' if age < .5 else 'STALE'} ({age:.1f}s old) | {esc_state}")
            if age >= .5:
                self.imu_status.set("IMU telemetry STALE — check Teensy/Pi connection")
            self._update_pulse_info()
            while not self.link.errors.empty():
                try: line = self.link.errors.get_nowait()
                except queue.Empty: break
                if "rejected" in line.lower(): self.status.set(f"Teensy: {line}")
        else:
            self.connection_status.set("Robot disconnected")
            self.imu_status.set("IMU disconnected")
        if self.traj:
            if self.live and self.live.state == "RUNNING" and self.live.epoch_s is not None:
                self._draw(min(self.traj.duration, time.monotonic() - self.live.epoch_s))
            elif self.playback and self.playback.state == "RUNNING":
                self._draw(self.playback.elapsed())
            elif self._sim_epoch is not None:
                t = time.monotonic() - self._sim_epoch
                self._draw(t)
                if t >= self.traj.duration: self._sim_epoch = None
            elif imu_updated:
                self._draw(float(self.time_var.get()))
        if self.playback and self.playback.state in ("COMPLETE", "ABORT") and self._last_playback_state != self.playback.state:
            if self.folder: save_playback_log(self.folder, self.playback.logs)
            self._save_imu()
            mode = "Powered" if isinstance(self.playback, PoweredPlayback) else "Servo-only"
            self.status.set(f"{mode} playback {self.playback.state}: {self.playback.error or 'finished'}; "
                            f"{sum(row['status'] == 'missed' for row in self.playback.logs)} late commands")
            self._last_playback_state = self.playback.state
        if (self.live and self.live.state in ("COMPLETE", "ABORT")
                and self.live.state != self._last_live_state):
            self._save_imu()
            self.status.set(f"LIVE controller {self.live.state}: {self.live.error or 'duration complete'}; "
                            f"{len(self.live.rows)} control iterations logged to live_control.csv")
            self._last_live_state = self.live.state
        if self.live and self.live.state == "RUNNING" and self._last_live_state != "RUNNING":
            self.status.set("LIVE controller active: measured IMU drives optimization; Stop disarms.")
            self._last_live_state = "RUNNING"
        if self.manual and self.manual.state == "RUNNING" and self.status.get().startswith("ESC arming"):
            self.status.set("MANUAL THRUST active. Sliders command real ESCs; Stop disarms.")
        if self.manual and self.manual.state == "ABORT":
            self.status.set(f"Manual thrust ABORT: {self.manual.error}; ESCs disarmed")
        if (self.live and self.live.rows and len(self.live.rows) != self._plotted_live_rows
                and time.monotonic() - self._last_live_plot_at >= .15):
            rows = self.live.rows
            self._plotted_live_rows = len(rows)
            self._last_live_plot_at = time.monotonic()
            times = [r["elapsed_s"] for r in rows]
            for ax, lines, fields in (
                (self.servo_ax, self.servo_lines, ("rear_servo_command_deg", "front_servo_command_deg")),
                (self.thrust_ax, self.thrust_lines, ("rear_thrust_command_N", "front_thrust_command_N"))):
                for line, field in zip(lines, fields): line.set_data(times, [r[field] for r in rows])
                ax.relim(); ax.autoscale_view()
            last = rows[-1]
            self.readout.set(f"LIVE t={last['elapsed_s']:.2f}s | measured angle {last['measured_angle_deg']:.1f}° "
                            f"{last['rate_source']} {last['chassis_rate_deg_s']:.1f}°/s | "
                            f"servo commands rear/front {last['rear_servo_command_deg']:.1f}/{last['front_servo_command_deg']:.1f}° | "
                            f"thrust commands {last['rear_thrust_command_N']:.1f}/{last['front_thrust_command_N']:.1f} N | "
                            f"predicted wall/floor {last['predicted_wall_N']:.1f}/{last['predicted_floor_N']:.1f} N | "
                            f"solver {last['solver_ms']:.1f} ms")
            self.canvas.draw_idle()
        self.root.after(50, self._tick)

    def close(self):
        self.stop()
        if self.link: self.link.disconnect()
        self.root.destroy()


def main():
    root = tk.Tk()
    SimpleDashboard(root)
    root.mainloop()
