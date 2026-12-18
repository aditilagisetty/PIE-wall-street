"""Local Tk/Matplotlib simulator and synchronized servo-only playback dashboard."""
import json
import queue
import threading
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk
from pathlib import Path
import numpy as np
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk
from matplotlib.figure import Figure
from .analysis import summarize
from .config import Config
from .controller import gains
from .hardware import (HardwareCalibration, HardwareError, PiLink, ServoCalibration,
                       measured_slope_from_down_pose, reachable_travel_deg, reference_pulse_from_firmware_zero,
                       small_direction_test_to_firmware,
                       validate_trajectory)
from .playback import ServoPlayback
from .plots import performance_figure, save_performance_plots
from .simulator import simulate
from .storage import load_trajectory, save_playback_log, save_trajectory
from .visualization import draw_views


FIELDS = (
    ("start_angle_deg", "Start angle (deg)"), ("end_angle_deg", "Target angle (deg)"),
    ("settling_time", "Settling time (s)"), ("error_tolerance", "Error tolerance (fraction)"),
    ("initial_velocity_deg_s", "Initial velocity (deg/s)"), ("duration", "Duration (s)"),
    ("control_freq", "Control Hz"), ("physics_freq", "Physics Hz"),
    ("servo_speed_deg_s", "Servo speed (deg/s)"), ("motor_tau_up", "Motor rise τ (s)"),
    ("motor_tau_down", "Motor fall τ (s)"), ("Fw_min", "Minimum wall reaction (N)"),
    ("Nf_min", "Minimum floor reaction (N)"), ("floor_penalty", "Floor penalty"),
    ("F_max", "Max thrust per prop (N)"), ("servo_min_deg", "Servo min (deg)"),
    ("servo_max_deg", "Servo max (deg)"),
)


class Dashboard:
    def __init__(self, root, loaded=None):
        self.root = root
        root.title("VertiGo — simulation and servo-only playback")
        root.geometry("1550x1000")
        self.events = queue.Queue()
        self.cancel = threading.Event()
        self.worker = None
        self.traj = None
        self.folder = None
        self.link = None
        self.playback = None
        self.calibration = None
        self.zeroing_active = False
        self.jog_origin = None
        self.jog_target = None
        self.time_s = 0.0
        self.sim_playing = False
        self.sim_epoch = 0.0
        self.last_draw = 0.0
        self._updating_slider = False
        self._last_playback_save_state = None
        self._build()
        if loaded is not None:
            self._install(load_trajectory(loaded), Path(loaded))
        saved_calibration = Path(__file__).with_name("calibration.json")
        if saved_calibration.exists():
            try: self._apply_calibration(HardwareCalibration.load(saved_calibration), saved_calibration)
            except (ValueError, KeyError, OSError, HardwareError): pass
        self.root.after(33, self._tick)
        self.root.protocol("WM_DELETE_WINDOW", self._close)

    def _build(self):
        top = ttk.Frame(self.root, padding=6)
        top.pack(fill="x")
        self.status = tk.StringVar(value="Simulation only — no hardware connected")
        ttk.Label(top, textvariable=self.status, font=("TkDefaultFont", 11, "bold")).pack(side="left")
        ttk.Button(top, text="Emergency stop / safe pose", command=self.stop_hardware).pack(side="right")

        tabs = ttk.Notebook(self.root)
        tabs.pack(fill="both", expand=True)
        setup = ttk.Frame(tabs); viewer = ttk.Frame(tabs); plots = ttk.Frame(tabs); hardware = ttk.Frame(tabs)
        tabs.add(setup, text="Configure and run")
        tabs.add(viewer, text="Simulation viewer")
        tabs.add(plots, text="Performance plots")
        tabs.add(hardware, text="Servo-only hardware")

        cfg = Config()
        grid = ttk.Frame(setup, padding=12); grid.pack(anchor="nw")
        self.vars = {}
        for n, (name, label) in enumerate(FIELDS):
            col = n // 9
            row = n % 9
            ttk.Label(grid, text=label).grid(row=row, column=col*2, sticky="w", padx=(0, 5), pady=3)
            var = tk.StringVar(value=str(getattr(cfg, name)))
            self.vars[name] = var
            ttk.Entry(grid, textvariable=var, width=14).grid(row=row, column=col*2+1, padx=(0, 20), pady=3)
        option = ttk.Frame(setup, padding=12); option.pack(anchor="w")
        ttk.Label(option, text="Mode").pack(side="left")
        self.mode = tk.StringVar(value="realistic")
        ttk.Combobox(option, textvariable=self.mode, values=("ideal", "realistic", "replay"),
                     state="readonly", width=13).pack(side="left", padx=6)
        self.manual = tk.BooleanVar(value=False)
        ttk.Checkbutton(option, text="Manual gains", variable=self.manual, command=self._update_gains).pack(side="left", padx=10)
        self.kp = tk.StringVar(value="0"); self.kd = tk.StringVar(value="0")
        ttk.Label(option, text="Kp").pack(side="left")
        ttk.Entry(option, textvariable=self.kp, width=10).pack(side="left", padx=4)
        ttk.Label(option, text="Kd").pack(side="left")
        ttk.Entry(option, textvariable=self.kd, width=10).pack(side="left", padx=4)
        self.gain_label = tk.StringVar()
        ttk.Label(setup, textvariable=self.gain_label, padding=12).pack(anchor="w")
        for var in (self.vars["settling_time"], self.vars["error_tolerance"], self.kp, self.kd):
            var.trace_add("write", lambda *_: self._update_gains())
        actions = ttk.Frame(setup, padding=12); actions.pack(anchor="w")
        ttk.Button(actions, text="Run simulation", command=self.run_simulation).pack(side="left", padx=3)
        ttk.Button(actions, text="Cancel simulation", command=self.cancel.set).pack(side="left", padx=3)
        ttk.Button(actions, text="Load / replay saved trajectory", command=self.load_saved).pack(side="left", padx=3)
        ttk.Button(actions, text="Save current trajectory", command=self.save_current).pack(side="left", padx=3)
        self.summary_text = tk.Text(setup, height=18, width=125, wrap="word")
        self.summary_text.pack(fill="both", expand=True, padx=12, pady=8)

        self.viewer_fig = Figure(figsize=(12, 5), constrained_layout=True)
        self.viewer_axes = self.viewer_fig.subplots(1, 2)
        self.viewer_canvas = FigureCanvasTkAgg(self.viewer_fig, master=viewer)
        self.viewer_canvas.get_tk_widget().pack(fill="both", expand=True)
        self.readout = tk.StringVar(value="Run or load a simulation to inspect a timestamp")
        ttk.Label(viewer, textvariable=self.readout, font=("TkDefaultFont", 11)).pack(fill="x", padx=8)
        self.zero_readout = tk.StringVar(value="Hardware zero-relative angles appear after calibration")
        ttk.Label(viewer, textvariable=self.zero_readout).pack(fill="x", padx=8)
        timeline = ttk.Frame(viewer, padding=6); timeline.pack(fill="x")
        for label, command in (("Play", self.play_sim), ("Pause", self.pause_sim),
                               ("Stop", self.stop_sim), ("Restart", self.restart_sim),
                               ("◀ control step", lambda: self.step(-1)),
                               ("control step ▶", lambda: self.step(1))):
            ttk.Button(timeline, text=label, command=command).pack(side="left", padx=2)
        self.slider = tk.DoubleVar(value=0)
        self.scale = ttk.Scale(viewer, from_=0, to=1, variable=self.slider, command=self._slider)
        self.scale.pack(fill="x", padx=12)
        exact = ttk.Frame(viewer, padding=6); exact.pack(fill="x")
        ttk.Label(exact, text="Time (s)").pack(side="left")
        self.time_entry = tk.StringVar(value="0")
        ent = ttk.Entry(exact, textvariable=self.time_entry, width=10); ent.pack(side="left", padx=5)
        ent.bind("<Return>", lambda _: self.seek_time())
        ttk.Button(exact, text="Go", command=self.seek_time).pack(side="left")
        ttk.Label(exact, text="Playback speed").pack(side="left", padx=(16, 2))
        self.speed = tk.StringVar(value="1.0")
        ttk.Combobox(exact, textvariable=self.speed, values=("0.25", "0.5", "1.0", "2.0"),
                     width=6).pack(side="left")
        ttk.Label(exact, text="Slider moves simulation only; hardware seek requires its own button.").pack(side="left", padx=20)

        self.plot_frame = plots
        ttk.Label(plots, text="Run a simulation to generate synchronized performance plots.").pack()

        self._build_hardware(hardware)
        self._update_gains()

    def _build_hardware(self, parent):
        intro = ("Servo-only mode: ESCs remain disarmed; physically disconnect motor power for initial tests. "
                 "No physical servo feedback is available. Teensy telemetry is a command estimate.")
        ttk.Label(parent, text=intro, padding=10, wraplength=1400).pack(anchor="w")
        box = ttk.LabelFrame(parent, text="Independent physical servo calibration (required)", padding=8)
        box.pack(fill="x", padx=10)
        self.cal_vars = {}
        labels = (("reference_pulse_us", "Pulse at clicked zero (µs)"),
                  ("reference_model_deg", "Model angle at zero (=90°)"),
                  ("direction", "PWM direction ±1"),
                  ("measured_deg_per_us", "Measured physical °/µs"),
                  ("minimum_deg", "Safe min from zero (deg)"), ("maximum_deg", "Safe max from zero (deg)"),
                  ("safe_deg", "Abort pose from zero (deg)"),
                  ("firmware_zero_deg", "Teensy EEPROM zero (deg)"))
        for col, side in enumerate(("rear", "front")):
            ttk.Label(box, text=f"Servo {col+1}: {side} gimbal", font=("TkDefaultFont", 10, "bold")).grid(
                row=0, column=col*2, columnspan=2, sticky="w")
            defaults = (ServoCalibration(minimum_deg=-270, maximum_deg=0, clockwise_branch=True,
                                         direction=1)
                        if side == "rear" else ServoCalibration(direction=-1))
            for row, (field, label) in enumerate(labels, 1):
                ttk.Label(box, text=label).grid(row=row, column=col*2, sticky="w", pady=3)
                var = tk.StringVar(value=str(getattr(defaults, field)))
                self.cal_vars[(side, field)] = var
                ttk.Entry(box, textvariable=var, width=13,
                          state="readonly" if field == "reference_model_deg" else "normal").grid(
                    row=row, column=col*2+1, padx=(4, 30))
        self.calibrated = tk.BooleanVar(value=False)
        ttk.Checkbutton(box, text="I calibrated both servo zero positions, directions, safe limits and abort pose",
                        variable=self.calibrated).grid(row=10, column=0, columnspan=4, sticky="w")
        ttk.Label(box, text="Both clicked zeros face up. Servo 1 (rear): −180° CW faces down. "
                  "Servo 2 (front): +180° CCW faces down. Model 270° points down for both.",
                  padding=(0, 5)).grid(row=11, column=0, columnspan=4, sticky="w")
        self.reachability = tk.StringVar(value="Physical travel unknown until measured")
        ttk.Label(box, textvariable=self.reachability, padding=(0, 5)).grid(
            row=12, column=0, columnspan=4, sticky="w")
        for side in ("rear", "front"):
            for field in ("reference_pulse_us", "direction", "measured_deg_per_us"):
                self.cal_vars[(side, field)].trace_add("write", lambda *_: self._update_reachability())
        self._update_reachability()
        jog = ttk.LabelFrame(parent, text="Set hardware flat zero with ESCs disabled", padding=8)
        jog.pack(fill="x", padx=10, pady=6)
        ttk.Button(jog, text="Enter zeroing mode", command=self.begin_zeroing).grid(row=0, column=0, padx=4)
        ttk.Label(jog, text="Jog step (firmware deg)").grid(row=0, column=1, padx=3)
        self.jog_step = tk.StringVar(value="2")
        ttk.Entry(jog, textvariable=self.jog_step, width=6).grid(row=0, column=2)
        ttk.Label(jog, text="Max command movement from start (firmware deg)").grid(row=0, column=3, padx=3)
        self.jog_limit = tk.StringVar(value="270")
        ttk.Entry(jog, textvariable=self.jog_limit, width=6).grid(row=0, column=4)
        for col, (label, idx, sign) in enumerate((("Rear −", 0, -1), ("Rear +", 0, 1),
                                                  ("Front −", 1, -1), ("Front +", 1, 1))):
            ttk.Button(jog, text=label, command=lambda i=idx, s=sign: self.jog_servo(i, s)).grid(
                row=1, column=col, padx=4, pady=5)
        ttk.Button(jog, text="Both motor faces up → Save zero", command=self.capture_zero).grid(
            row=1, column=4, columnspan=2, padx=8)
        ttk.Button(jog, text="Test rear −1 cmd CW", command=lambda: self.test_direction("rear")).grid(
            row=2, column=0, columnspan=2, padx=4)
        ttk.Button(jog, text="Test front +1 cmd CCW", command=lambda: self.test_direction("front")).grid(
            row=2, column=2, columnspan=2, padx=4)
        ttk.Button(jog, text="Return both to zero", command=self.return_to_zeros).grid(
            row=2, column=4, columnspan=2, padx=4)
        ttk.Button(jog, text="Mark rear face down = −180°", command=lambda: self.mark_down_pose("rear")).grid(
            row=3, column=0, columnspan=3, padx=4, pady=3)
        ttk.Button(jog, text="Mark front face down = +180°", command=lambda: self.mark_down_pose("front")).grid(
            row=3, column=3, columnspan=3, padx=4, pady=3)
        ttk.Label(jog, text="Jog each motor until its face points up relative to the supported chassis, then click Save zero. "
                  "Then jog each toward face-down and click Mark only when visually at 180°. Command degrees are not physical degrees until mapped.",
                  wraplength=1250).grid(row=4, column=0, columnspan=6, sticky="w")
        cal_actions = ttk.Frame(parent, padding=8); cal_actions.pack(anchor="w")
        ttk.Button(cal_actions, text="Load calibration", command=self.load_calibration).pack(side="left", padx=3)
        ttk.Button(cal_actions, text="Validate and save calibration", command=self.save_calibration).pack(side="left", padx=3)
        ttk.Button(cal_actions, text="Dry run: validate trajectory without motion", command=self.dry_run).pack(side="left", padx=3)
        controls = ttk.Frame(parent, padding=8); controls.pack(anchor="w")
        hardware_buttons = (("Connect Robot", self.connect_robot), ("Disconnect Robot", self.disconnect_robot),
                          ("Initialize Physical Servos", self.initialize_servos),
                          ("Enable Servo-Only Playback", self.enable_hardware),
                          ("Start / Resume Synchronized Playback", self.start_hardware),
                          ("Pause", self.pause_hardware), ("Stop / safe pose", self.stop_hardware),
                          ("Restart physical (reinitialize)", self.restart_hardware),
                          ("Seek hardware to selected time", self.seek_hardware))
        for i, (label, fn) in enumerate(hardware_buttons):
            ttk.Button(controls, text=label, command=fn).grid(row=i//3, column=i%3, sticky="ew", padx=3, pady=3)
        self.hardware_info = tk.StringVar(value="DISARMED — not connected")
        ttk.Label(parent, textvariable=self.hardware_info, padding=10).pack(anchor="w")
        ttk.Label(parent, text="Hardware playback uses the original 1x control timestamps; simulation-only speed may vary.",
                  padding=10).pack(anchor="w")

    def _config(self):
        c = Config()
        for name, var in self.vars.items():
            default = getattr(c, name)
            setattr(c, name, int(var.get()) if isinstance(default, int) else float(var.get()))
        c.mode = self.mode.get()
        c.manual_gains = self.manual.get()
        c.Kp_manual = float(self.kp.get()); c.Kd_manual = float(self.kd.get())
        return c.validate()

    def _update_gains(self):
        try:
            c = self._config()
            wn, kp, kd = gains(c)
            self.gain_label.set(f"Natural frequency {wn:.3f} rad/s    Kp {kp:.3f} s⁻²    Kd {kd:.3f} s⁻¹")
        except (ValueError, ZeroDivisionError):
            self.gain_label.set("Enter valid settings to calculate gains")

    def run_simulation(self):
        if self.playback and self.playback.state in ("READY", "ENABLED", "PAUSED", "RUNNING"):
            messagebox.showerror("Simulation", "Stop servo-only hardware playback before changing trajectories")
            return
        if self.worker and self.worker.is_alive():
            return
        try:
            c = self._config()
            source = self.traj if c.mode == "replay" else None
            if c.mode == "replay" and source is None:
                raise ValueError("Load or run a trajectory before selecting replay mode")
        except ValueError as error:
            messagebox.showerror("Configuration", str(error)); return
        self.cancel.clear()
        self.status.set("Computing simulation locally…")
        def work():
            try:
                traj = simulate(c, source=source, cancel=self.cancel)
                folder = save_trajectory(traj)
                save_performance_plots(traj, folder)
                self.events.put(("simulation", traj, folder))
            except Exception as error:
                self.events.put(("error", str(error)))
        self.worker = threading.Thread(target=work, daemon=True)
        self.worker.start()

    def _install(self, traj, folder):
        if self.playback:
            self.playback.stop()
        self.pause_sim()
        self.traj, self.folder = traj, folder
        for name, var in self.vars.items():
            var.set(str(getattr(traj.config, name)))
        self.mode.set(traj.config.mode)
        self.manual.set(traj.config.manual_gains)
        self.kp.set(str(traj.config.Kp_manual)); self.kd.set(str(traj.config.Kd_manual))
        self.playback = None
        self.time_s = 0.0
        self.scale.configure(to=max(traj.duration, .001))
        summary = summarize(traj)
        self.summary_text.delete("1.0", "end")
        self.summary_text.insert("end", f"Folder: {folder}\nStatus: {traj.status}\n\n")
        self.summary_text.insert("end", json.dumps(summary, indent=2))
        if traj.warnings:
            self.summary_text.insert("end", "\n\nFirst warnings:\n" + "\n".join(traj.warnings[:15]))
        self.status.set(f"Simulation: {traj.status} — physical motors disabled")
        self._refresh_plots()
        self._draw(force=True)

    def _refresh_plots(self):
        for child in self.plot_frame.winfo_children(): child.destroy()
        rows = self.playback.logs if self.playback else None
        fig, axes = performance_figure(self.traj, rows)
        self.plot_cursors = [a.axvline(0, color="red", lw=1) for a in axes.flat]
        self.plot_canvas = FigureCanvasTkAgg(fig, master=self.plot_frame)
        self.plot_canvas.get_tk_widget().pack(fill="both", expand=True)
        toolbar = NavigationToolbar2Tk(self.plot_canvas, self.plot_frame)
        toolbar.update()
        self.plot_canvas.draw_idle()

    def load_saved(self):
        if self.playback and self.playback.state in ("READY", "ENABLED", "PAUSED", "RUNNING"):
            messagebox.showerror("Replay", "Stop servo-only hardware playback before loading a trajectory")
            return
        folder = filedialog.askdirectory(title="Select experiment folder")
        if not folder: return
        try: self._install(load_trajectory(folder), Path(folder))
        except Exception as error: messagebox.showerror("Replay", str(error))

    def save_current(self):
        if not self.traj: return
        try:
            self.folder = save_trajectory(self.traj)
            save_performance_plots(self.traj, self.folder, self.playback.logs if self.playback else None)
            if self.playback: save_playback_log(self.folder, self.playback.logs)
            self.status.set(f"Saved to {self.folder}")
        except Exception as error: messagebox.showerror("Save", str(error))

    def play_sim(self):
        if self.traj and not (self.playback and self.playback.state == "RUNNING"):
            self.sim_epoch = time.monotonic() - self.time_s / self._speed()
            self.sim_playing = True

    def pause_sim(self): self.sim_playing = False
    def stop_sim(self): self.pause_sim(); self._set_time(0)
    def restart_sim(self): self._set_time(0); self.play_sim()

    def _speed(self):
        try: return float(np.clip(float(self.speed.get()), .05, 10))
        except ValueError: return 1.0

    def step(self, direction):
        if not self.traj: return
        self.pause_sim()
        j = self.traj.control_index(self.time_s)
        j = int(np.clip(j + direction, 0, len(self.traj.controls["time"]) - 1))
        self._set_time(float(self.traj.controls["time"][j]))

    def _slider(self, value):
        if self._updating_slider: return
        if not self.traj: return
        if self.playback and self.playback.state == "RUNNING": self.playback.pause()
        self.pause_sim()
        self._set_time(float(value), update_slider=False)

    def seek_time(self):
        try: self._set_time(float(self.time_entry.get()))
        except ValueError: messagebox.showerror("Time", "Enter a numeric timestamp")

    def _set_time(self, t, update_slider=True):
        if not self.traj: return
        self.time_s = float(np.clip(t, 0, self.traj.duration))
        if update_slider:
            self._updating_slider = True
            try: self.slider.set(self.time_s)
            finally: self._updating_slider = False
        self.time_entry.set(f"{self.time_s:.3f}")
        self._draw()

    def _draw(self, force=False):
        if not self.traj or (not force and time.monotonic() - self.last_draw < .04): return
        self.last_draw = time.monotonic()
        out = draw_views(self.viewer_axes, self.traj, self.time_s)
        self.viewer_canvas.draw_idle()
        j = self.traj.sample_index(self.time_s)
        s, c = self.traj.samples, self.traj.config
        readout = (
            f"t={s['time'][j]:.3f}s  θ={np.degrees(s['theta'][j]):.2f}°  ω={np.degrees(s['omega'][j]):.2f}°/s   "
            f"rear servo cmd/expected={np.degrees(s['command_al'][j]):.1f}/{np.degrees(s['actual_al'][j]):.1f}°   "
            f"front={np.degrees(s['command_ar'][j]):.1f}/{np.degrees(s['actual_ar'][j]):.1f}°   "
            f"thrust cmd={c.F_max*s['command_fl'][j]:.1f}/{c.F_max*s['command_fr'][j]:.1f} N  "
            f"simulated={c.F_max*s['actual_fl'][j]:.1f}/{c.F_max*s['actual_fr'][j]:.1f} N  "
            f"predicted Fw/Nf={out.forces[0]:.1f}/{out.forces[1]:.1f} N")
        if self.calibration:
            rear_rel = self.calibration.rear.relative_from_model(np.degrees(s["command_al"][j]))
            front_rel = self.calibration.front.relative_from_model(np.degrees(s["command_ar"][j]))
            self.zero_readout.set(f"From motor-facing-up zero: servo 1 rear {rear_rel:+.1f}° "
                                  f"({'CW' if rear_rel < 0 else 'CCW'}); servo 2 front {front_rel:+.1f}° "
                                  f"({'CCW' if front_rel > 0 else 'CW'}). These are commanded targets, not measured positions.")
        else:
            self.zero_readout.set("Hardware zero-relative angles appear after calibration")
        self.readout.set(readout)
        if hasattr(self, "plot_cursors"):
            for line in self.plot_cursors: line.set_xdata([self.time_s, self.time_s])
            self.plot_canvas.draw_idle()

    def _cal_from_form(self, validate=True):
        def one(side):
            vals = {field: (int(var.get()) if field == "direction" else float(var.get()))
                    for (s, field), var in self.cal_vars.items() if s == side}
            vals["calibrated"] = self.calibrated.get()
            vals["clockwise_branch"] = side == "rear"
            return ServoCalibration(**vals)
        cal = HardwareCalibration(one("rear"), one("front"))
        return cal.validate(self.traj.config if self.traj else Config()) if validate else cal

    def _update_reachability(self):
        try:
            rows = []
            for side, needed in (("rear", -180), ("front", 180)):
                pulse = float(self.cal_vars[(side, "reference_pulse_us")].get())
                direction = int(self.cal_vars[(side, "direction")].get())
                slope = float(self.cal_vars[(side, "measured_deg_per_us")].get())
                if slope <= 0:
                    rows.append(f"{side}: physical travel unknown; mark face-down pose")
                    continue
                lo, hi = reachable_travel_deg(pulse, direction, slope)
                rows.append(f"{side}: {lo:+.0f}° to {hi:+.0f}° from zero "
                            f"({'180° pose reachable' if lo <= needed <= hi else '180° pose NOT reachable'})")
            self.reachability.set("Measured mapping + PWM limits — " + "  |  ".join(rows))
        except (ValueError, HardwareError):
            self.reachability.set("Capture both zeros and set PWM direction to see pulse-limited travel")

    def begin_zeroing(self):
        if not self.link or self.link.closed:
            messagebox.showerror("Servo zero", "Connect Robot first")
            return
        if self.playback and self.playback.state in ("READY", "ENABLED", "PAUSED", "RUNNING"):
            messagebox.showerror("Servo zero", "Stop hardware playback before zeroing")
            return
        try:
            self.link.assert_safe()
        except HardwareError as error:
            messagebox.showerror("Servo zero", str(error)); return
        if not messagebox.askyesno("Enter servo zeroing mode",
                                   "Confirm brushless motor power is disconnected, the robot is supported, "
                                   "and the servo paths are clear. Jog in small steps while watching both motors?"):
            return
        try:
            self.link.send_stop()
        except HardwareError as error:
            messagebox.showerror("Servo zero", str(error)); return
        self.jog_origin = tuple(self.link.latest["gimbal_deg"])
        self.jog_target = list(self.jog_origin)
        self.zeroing_active = True
        self.hardware_info.set("ZEROING — ESC disarmed; jog gently until both motor faces point up")

    def jog_servo(self, index, sign):
        if not self.zeroing_active or self.jog_target is None:
            messagebox.showerror("Servo jog", "Enter zeroing mode first")
            return
        try:
            self.link.assert_safe()
            step = float(self.jog_step.get())
            limit = float(self.jog_limit.get())
            if not np.isfinite(step) or not .05 <= step <= 5:
                raise HardwareError("Jog step must be 0.05–5 degrees")
            if not np.isfinite(limit) or not 0 < limit <= 270:
                raise HardwareError("Jog command range must be 0–270 firmware degrees")
            target = self.jog_target.copy()
            target[index] += sign * step
            if abs(target[index] - self.jog_origin[index]) > limit + 1e-8 or abs(target[index]) > 270:
                raise HardwareError("Jog exceeds the entered range or Teensy ±270° command limit")
            zeros = self.link.zeros
            if zeros is None:
                raise HardwareError("Read Teensy EEPROM zeros before jogging")
            pulse = 1500 + (zeros[index] + (1 if index == 0 else -1) * target[index]) / .150
            if not 500 <= pulse <= 2500:
                raise HardwareError(f"Pulse {pulse:.0f} µs exceeds Teensy 500–2500 µs range")
            self.link.send_servos(*target)
            self.jog_target = target
            self.hardware_info.set(f"JOG — rear command {target[0]:+.1f}, front {target[1]:+.1f} firmware deg; "
                                   f"selected pulse {pulse:.0f} µs; physical angle not measured")
        except (ValueError, HardwareError) as error:
            messagebox.showerror("Servo jog", str(error))

    def capture_zero(self):
        if not self.zeroing_active or self.jog_target is None:
            messagebox.showerror("Servo zero", "Enter zeroing mode and jog both motor faces upward first")
            return
        if not messagebox.askyesno("Save horizontal servo zero",
                                   "Are BOTH physical motor faces pointing upward relative to the supported chassis? "
                                   "This saves the current commanded positions in Teensy EEPROM as zero, without a jump."):
            return
        target = tuple(self.jog_target)
        def work():
            deadline = time.monotonic() + max(abs(a-b) for a,b in
                zip(self.link.latest["gimbal_deg"], target)) / 120 + 2
            while time.monotonic() < deadline:
                self.link.assert_safe()
                if max(abs(a-b) for a,b in zip(self.link.latest["gimbal_deg"], target)) < .5:
                    time.sleep(.3)
                    zeros = self.link.capture_servo_zeros()
                    self.events.put(("zero_capture", zeros))
                    return
                time.sleep(.05)
            raise HardwareError("Servo command estimate did not settle; zero was not saved")
        self._background(work)

    def mark_down_pose(self, side):
        """Use a visually verified down-facing pose to measure physical degrees per pulse."""
        try:
            cal = self._direction_check_calibration()
            if not self.zeroing_active or self.jog_target is None:
                raise HardwareError("Enter zeroing mode and jog from the saved up-facing zero")
            self.link.assert_safe()
            index = 0 if side == "rear" else 1
            target = self.jog_target[index]
            if abs(self.link.latest["gimbal_deg"][index] - target) > .5:
                raise HardwareError("Wait for the servo command estimate to settle before marking")
            if not messagebox.askyesno("Mark physical 180° pose",
                    f"Is servo {1 if side == 'rear' else 2} physically facing straight DOWN, "
                    "180° from its saved up-facing zero? This records your visual observation; no servo motion occurs."):
                return
            servo = getattr(cal, side)
            pulse = 1500 + (servo.firmware_zero_deg + (1 if index == 0 else -1) * target) / .150
            slope = measured_slope_from_down_pose(
                servo.reference_pulse_us, pulse, servo.direction, -180 if side == "rear" else 180)
            self.cal_vars[(side, "measured_deg_per_us")].set(f"{slope:.6f}")
            self.calibrated.set(False)
            self.hardware_info.set(f"{side} visually marked at 180°: {pulse:.0f} µs, "
                                   f"physical mapping {slope:.4f}°/µs. Set safe travel and validate.")
        except (ValueError, HardwareError) as error:
            messagebox.showerror("Mark 180° pose", str(error))

    def _direction_check_calibration(self):
        if not self.link or self.link.closed or self.zeroing_active:
            raise HardwareError("Connect, save both upward-facing zeros, then check directions")
        self.link.assert_safe()
        cal = self._cal_from_form(validate=False)
        if any(abs(saved.firmware_zero_deg - reported) > .11 for saved, reported in
               zip((cal.rear, cal.front), self.link.zeros)):
            raise HardwareError("Teensy zeros changed; capture the upward-facing zeros again")
        return cal

    def test_direction(self, side):
        try:
            cal = self._direction_check_calibration()
            relative = -1 if side == "rear" else 1
            if not messagebox.askyesno("Check servo direction",
                    f"Move servo {'1 rear clockwise' if side == 'rear' else '2 front counterclockwise'} "
                    f"by 1 firmware command degree from its saved zero? Physical travel may be larger. "
                    "Keep brushless motor power disconnected and watch the linkage."):
                return
            c = self.traj.config if self.traj else Config()
            rear = small_direction_test_to_firmware(
                relative if side == "rear" else 0, cal.rear.reference_pulse_us,
                cal.rear.direction, cal.rear.firmware_zero_deg, c.deg_per_us, 1)
            front = small_direction_test_to_firmware(
                relative if side == "front" else 0, cal.front.reference_pulse_us,
                cal.front.direction, cal.front.firmware_zero_deg, c.deg_per_us, -1)
            self.link.send_stop()
            self.link.send_servos(rear, front)
            self.hardware_info.set(f"Direction check sent: servo {1 if side == 'rear' else 2} "
                                   f"{relative:+.0f} firmware command degree from up-facing zero. Confirm actual rotation visually; "
                                   "change PWM direction ±1 if wrong, then retest.")
        except (ValueError, HardwareError) as error:
            messagebox.showerror("Direction check", str(error))

    def return_to_zeros(self):
        try:
            self._direction_check_calibration()
            self.link.send_stop()
            self.link.send_servos(0, 0)
            self.hardware_info.set("Both servos commanded to their captured up-facing zeros; physical position is not measured")
        except (ValueError, HardwareError) as error:
            messagebox.showerror("Servo zero", str(error))

    def save_calibration(self):
        try:
            self.calibration = self._cal_from_form()
            path = Path(__file__).with_name("calibration.json")
            self.calibration.save(path)
            self.hardware_info.set(f"Calibration saved to {path}; physical feedback is unavailable")
        except (ValueError, HardwareError) as error: messagebox.showerror("Calibration", str(error))

    def load_calibration(self):
        path = filedialog.askopenfilename(title="Select servo calibration JSON", filetypes=[("JSON", "*.json")])
        if not path: return
        try:
            cal = HardwareCalibration.load(path)
            self._apply_calibration(cal, path)
        except Exception as error: messagebox.showerror("Calibration", str(error))

    def _apply_calibration(self, cal, path):
        if cal.rear.calibrated and cal.front.calibrated:
            cal.validate(self.traj.config if self.traj else Config())
        self.calibration = cal
        for side in ("rear", "front"):
            for field in ("reference_pulse_us", "reference_model_deg", "direction", "measured_deg_per_us", "minimum_deg",
                          "maximum_deg", "safe_deg", "firmware_zero_deg"):
                self.cal_vars[(side, field)].set(str(getattr(getattr(cal, side), field)))
        self.calibrated.set(cal.rear.calibrated and cal.front.calibrated)
        self.hardware_info.set(f"Calibration loaded: {path}" +
                               (" (finish safe limits before playback)" if not self.calibrated.get() else ""))
        if self.traj: self._draw(force=True)

    def dry_run(self):
        try:
            if not self.traj: raise HardwareError("Run or load a trajectory first")
            cal = self._cal_from_form()
            commands = validate_trajectory(self.traj, cal)
            self.hardware_info.set(f"Dry run passed: {len(commands)} servo-only commands, 0 ESC commands")
        except (HardwareError, ValueError) as error: messagebox.showerror("Dry run", str(error))

    def _background(self, work):
        def run():
            try:
                result = work()
                if result is not None: self.events.put(("hardware", result))
            except Exception as error: self.events.put(("error", str(error)))
        threading.Thread(target=run, daemon=True).start()

    def connect_robot(self):
        if self.link and not self.link.closed: return
        def work():
            self.link = PiLink()
            self.link.connect()
            deadline = time.monotonic() + 3
            while time.monotonic() < deadline:
                try: self.link.assert_safe(); break
                except HardwareError: time.sleep(.05)
            try: self.link.assert_safe()
            except HardwareError:
                self.link.disconnect()
                raise
            return f"Connected to Pi/Teensy, ESC disarmed, EEPROM zeros {self.link.zeros}"
        self._background(work)

    def disconnect_robot(self):
        if self.playback: self.playback.stop()
        if self.link: self.link.disconnect()
        self.hardware_info.set("DISARMED — disconnected")

    def initialize_servos(self):
        if not self.traj or not self.link: messagebox.showerror("Initialize", "Run a simulation and connect first"); return
        try:
            cal = self._cal_from_form()
            cal.validate(self.traj.config, self.link.zeros)
            self.playback = ServoPlayback(self.link, cal, self.traj)
        except (HardwareError, ValueError) as error: messagebox.showerror("Initialize", str(error)); return
        if not messagebox.askyesno("Initialize servos", "Confirm motor power is disconnected, robot is supported, and servo path is clear. Move to the trajectory's first pose?"):
            return
        def work():
            self.playback.initialize()
            return "READY — initial servo command estimate reached; inspect physical pose"
        self._background(work)

    def enable_hardware(self):
        try:
            if not self.playback: raise HardwareError("Initialize physical servos first")
            self.playback.enable()
            self.hardware_info.set("ENABLED — waiting for deliberate Start")
        except HardwareError as error: messagebox.showerror("Enable", str(error))

    def start_hardware(self):
        if not self.playback: messagebox.showerror("Playback", "Initialize and enable servo-only mode first"); return
        warning = (f"Trajectory status: {self.traj.status}. Only its available commands will be replayed.\n\n"
                   if self.traj.status != "Completed" else "")
        if not messagebox.askyesno("Start servo-only playback", warning + "Confirm brushless motor power is independently disabled, the robot is supported, and the path is clear. Start precomputed servo commands at 1x?"):
            return
        try:
            self.pause_sim()
            self.playback.start(authorized=True)
            self.hardware_info.set("RUNNING — precomputed servo commands only; ESCs disarmed")
        except HardwareError as error: messagebox.showerror("Playback", str(error))

    def pause_hardware(self):
        if self.playback:
            self.playback.pause()
            self.hardware_info.set("PAUSED — servos hold last command")

    def restart_hardware(self):
        if not self.playback or not self.link or self.link.closed:
            messagebox.showerror("Restart", "Connect, calibrate and initialize first")
            return
        self.stop_hardware()
        self.initialize_servos()  # new operator confirmation; does not auto-enable or start

    def stop_hardware(self):
        self.pause_sim()
        if self.playback:
            self.playback.stop()
            if self.folder: save_playback_log(self.folder, self.playback.logs)
            if self.traj: self._refresh_plots()
        elif self.link and not self.link.closed:
            try: self.link.send_stop()
            except HardwareError: pass
        self.hardware_info.set("DISARMED — stop sent; calibrated safe pose requested if available")

    def seek_hardware(self):
        if not self.playback: messagebox.showerror("Hardware seek", "Initialize and enable playback first"); return
        if not messagebox.askyesno("Hardware seek", f"Move physical servos safely to t={self.time_s:.3f}s, then remain paused?"):
            return
        self._background(lambda: (self.playback.seek(self.time_s), "PAUSED — hardware seek complete; resume explicitly")[1])

    def _tick(self):
        while True:
            try: event = self.events.get_nowait()
            except queue.Empty: break
            if event[0] == "simulation": self._install(event[1], event[2])
            elif event[0] == "hardware": self.hardware_info.set(event[1])
            elif event[0] == "zero_capture":
                zeros = event[1]
                for side, zero in zip(("rear", "front"), zeros):
                    self.cal_vars[(side, "reference_pulse_us")].set(
                        f"{reference_pulse_from_firmware_zero(zero, self.traj.config.deg_per_us if self.traj else Config().deg_per_us):.2f}")
                    self.cal_vars[(side, "firmware_zero_deg")].set(f"{zero:.1f}")
                    self.cal_vars[(side, "measured_deg_per_us")].set("0.0")
                self.calibrated.set(False)
                self.zeroing_active = False
                self.jog_origin = (0.0, 0.0)
                self.jog_target = [0.0, 0.0]
                try:
                    self.calibration = self._cal_from_form(validate=False)
                    self.calibration.save(Path(__file__).with_name("calibration.json"))
                    self.hardware_info.set("Hardware zero saved in Teensy EEPROM and calibration.json. "
                                           "Verify clockwise rear, counterclockwise front, then safe travel.")
                except (ValueError, OSError) as error:
                    self.hardware_info.set(f"Teensy EEPROM zero saved; fix calibration form and save it: {error}")
            else:
                self.status.set(event[1]); messagebox.showerror("VertiGo", event[1])
        if self.traj:
            if self.playback and self.playback.state == "RUNNING":
                self._set_time(self.playback.elapsed())
            elif self.sim_playing:
                self._set_time((time.monotonic() - self.sim_epoch) * self._speed())
                if self.time_s >= self.traj.duration: self.sim_playing = False
        if (self.playback and self.playback.state in ("ABORT", "COMPLETE")
                and self._last_playback_save_state != self.playback.state):
            self.hardware_info.set(f"{self.playback.state}: {self.playback.error or 'trajectory ended'}; "
                                   f"missed {sum(r['status']=='missed' for r in self.playback.logs)} deadlines")
            if self.folder and self.playback.logs: save_playback_log(self.folder, self.playback.logs)
            if self.traj: self._refresh_plots()
            self._last_playback_save_state = self.playback.state
        self.root.after(33, self._tick)

    def _close(self):
        self.cancel.set()
        self.stop_hardware()
        if self.link: self.link.disconnect()
        self.root.destroy()


def main(replay=None):
    root = tk.Tk()
    Dashboard(root, replay)
    root.mainloop()
