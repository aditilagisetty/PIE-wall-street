"""Minimal persistent-zero, IMU wall-tracking, manual-thrust dashboard."""
import csv
from datetime import datetime
import math
from pathlib import Path
import queue
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk

from .hardware import HardwareError, PoweredPiLink
from .thrust import MotorCurves
from .wall_tracking import ANGLE_MAX_DEG, ANGLE_MIN_DEG, ImuZero, WallZeros, firmware_command_for_pulse
from pi_bridge.wall_tracker import SOFTFALL_OFF_DEG, SOFTFALL_REAR_CUT_DEG, SOFTFALL_TRIGGER_DEG, backout_rear_target_pulse


HERE = Path(__file__).resolve().parent
DATA_DIR = Path.home() / ".config" / "vertigo"
ZERO_PATH = DATA_DIR / "wall_servo_zeros.json"
IMU_ZERO_PATH = DATA_DIR / "wall_imu_zero.json"
LEGACY_CURVE_PATH = HERE / "thrust_vs_pwm_dec01_ramp_up.csv"
CURVE_PATH = HERE.parent / "pi_bridge" / "thrust_curve.csv"

# P flip-up: front_N = base + extra * (90 - angle) / 90, angle clamped to 0..90.
# Rear holds P_REAR_N. Both ease in over P_RAMP_IN_S after arming, then hold
# (front settles at base at the wall) until STOP. The laptop converts this to an
# angle->ESC% table once; the Pi applies it on every IMU sample (laptop not in loop).
P_DEFAULT_BASE_N = 11.0
P_DEFAULT_EXTRA_N = 6.0
P_REAR_N = 5.0
P_MAX_FRONT_N = 20.0
P_RAMP_IN_S = 7.0
LOG_DIR = HERE / "logs"

# Soft fall = reverse flip-up, run on the Teensy (the Pi passes it on). On the wall: front at
# wall-facing + 72° CCW and ramps to SOFTFALL_FRONT_N, then the rear (pulling away) ramps to
# SOFTFALL_REAR_N; SOFTFALL_FINAL_DELAY_S into the rear ramp the front ramps to
# SOFTFALL_FINAL_FRONT_N. Separately, once the chassis drops below
# SOFTFALL_TRIGGER_DEG the rear servo holds still and the front turns to
# wall-facing + 85° CCW and follows the angle. The Teensy stops both motors at SOFTFALL_OFF_DEG.
SOFTFALL_FRONT_N = 8.0
SOFTFALL_REAR_N = 6.0
SOFTFALL_FRONT_RAMP_S = 3.0
SOFTFALL_REAR_RAMP_S = 2.0
SOFTFALL_FINAL_FRONT_N = 20.0
SOFTFALL_FINAL_RAMP_S = 0.5
SOFTFALL_FINAL_DELAY_S = 0.8     # front final ramp starts this long after the rear ramp starts
SOFTFALL_REAR_HOLD_S = 0.5       # rear holds SOFTFALL_REAR_N this long after its ramp, then turns off
DRY_AUTOS = ("softfall_dry",)
CLIMB_STEER_DEG, CLIMB_STEER_MAX_DEG = 8.0, 20.0   # front wheels while a steer key is held on the wall
FLIPDOWN_CONFIRM_S = 3.0         # FLIP DOWN must be pressed twice within this
FLIPDOWN_FRONT_RAMP_S = 0.05     # the front is already at SOFTFALL_FRONT_N when soft fall takes over

# Wall climb: both props always get the same thrust and the same angle. Angle 0° pushes
# straight into the wall, 90° pushes straight up. The angle is locked while armed; only thrust changes.
CLIMB_DEFAULT_N = 12.0             # each motor; below lift-off at the default angle
CLIMB_DEFAULT_DEG = 65.0
CLIMB_UP_N, CLIMB_HOLD_N, CLIMB_DOWN_N = 19.0, 17.0, 15.0   # each motor: the UP / HOLD / DOWN buttons
CLIMB_MIN_CHASSIS_DEG = 60.0       # below this it cannot be on the wall: HOLD is refused (the Pi checks too)
CLIMB_MAX_N = 20.0                 # each motor
CLIMB_RAMP_UP_N_PER_S = 2.0
CLIMB_RAMP_DOWN_N_PER_S = 5.0
CLIMB_CATCH_N_PER_S = 5.0          # up to HOLD after flip-up, and from DOWN back to HOLD
ROBOT_WEIGHT_N = 2.694 * 9.81


def p_flip_pulses(command_curves, base, extra):
    """Retain the known P-flip PWM schedule from the previous bench mapping."""
    rear_us = command_curves.rear.pulse_for_manual_bench_thrust(P_REAR_N)
    front_us = [command_curves.front.pulse_for_manual_bench_thrust(
        base + extra * (90 - angle) / 90) for angle in range(91)]
    return rear_us, front_us


class WallPanel:
    def __init__(self, root):
        DATA_DIR.mkdir(parents=True, exist_ok=True)
        self.root = root
        root.title("Wall thrust tracking")
        root.geometry("1240x820")
        self.link = None
        self.events = queue.Queue()
        self.zeros = WallZeros.load(ZERO_PATH, HERE / "servo_pulses.json")
        self.imu_zero = ImuZero.load(IMU_ZERO_PATH)
        self.curves = MotorCurves.shared_static(CURVE_PATH)
        self.command_curves = MotorCurves.shared_ramp(LEGACY_CURVE_PATH)
        self.tracking = False
        self.esc_state = "DISARMED"
        self.arm_until = 0.0
        self.angle = float("nan")
        self.closed = False
        self._setting = False
        self._jog_job = None
        self.wheel_before = None      # wheel zeros before the last click, until the Teensy confirms
        self.wheel_wait_until = 0.0
        self.auto = None           # None or "p": P flip-up owns the thrust sliders
        self.auto_start = 0.0
        self.free = False          # armed without a tracking mode: laptop sends servo + thrust sliders
        self.p_gains = (P_DEFAULT_BASE_N, P_DEFAULT_EXTRA_N)
        self.p_log = None
        self.p_log_file = None
        self.p_log_path = None

        body = ttk.Frame(root, padding=14)
        body.pack(fill="both", expand=True)
        top = ttk.Frame(body); top.pack(fill="x")
        self.connect_button = ttk.Button(top, text="Connect", command=self.connect)
        self.connect_button.pack(side="left", padx=4)
        self.imu_zero_button = ttk.Button(top, text="Zero IMU", command=self.zero_imu, state="disabled")
        self.imu_zero_button.pack(side="left", padx=4)
        self.flip_button = ttk.Button(top, text="Flip-up", command=lambda: self.start_tracking("staged"), state="disabled")
        self.flip_button.pack(side="left", padx=4)
        self.both_button = ttk.Button(top, text="Both toward wall", command=lambda: self.start_tracking("both_wall"), state="disabled")
        self.both_button.pack(side="left", padx=4)
        self.backout_button = ttk.Button(top, text="Wall backout", command=lambda: self.start_tracking("backout"), state="disabled")
        self.backout_button.pack(side="left", padx=4)
        self.arm_button = ttk.Button(top, text="Arm motors", command=self.arm, state="disabled")
        self.arm_button.pack(side="left", padx=4)
        self.free_arm_button = ttk.Button(top, text="Arm (no mode)", command=self.free_arm, state="disabled")
        self.free_arm_button.pack(side="left", padx=4)
        tk.Button(top, text="STOP (Esc)", command=self.stop, bg="#c62828", fg="white",
                  activebackground="#8e0000", activeforeground="white",
                  font=("TkDefaultFont", 11, "bold"), padx=14).pack(side="left", padx=12)
        # Escape stops from anywhere in the window (Space is avoided: it presses focused buttons).
        root.bind_all("<Escape>", lambda event: self.stop())

        prow = ttk.Frame(body); prow.pack(fill="x", pady=(8, 0))
        self.p_button = ttk.Button(prow, text="P flip-up (45°)", command=self.p_flip, state="disabled")
        self.p_button.pack(side="left", padx=4)
        ttk.Label(prow, text="previous-curve front = base").pack(side="left", padx=(8, 2))
        self.p_base_var = tk.StringVar(value=f"{P_DEFAULT_BASE_N:g}")
        ttk.Entry(prow, textvariable=self.p_base_var, width=6).pack(side="left")
        ttk.Label(prow, text="N  +  extra").pack(side="left", padx=2)
        self.p_extra_var = tk.StringVar(value=f"{P_DEFAULT_EXTRA_N:g}")
        ttk.Entry(prow, textvariable=self.p_extra_var, width=6).pack(side="left")
        ttk.Label(prow, text=f"N × (90° − angle) / 90     rear {P_REAR_N:g} previous N, front ≤ {P_MAX_FRONT_N:g}").pack(side="left", padx=2)
        self.p_pwm_text = tk.StringVar()
        ttk.Label(body, textvariable=self.p_pwm_text, wraplength=900).pack(anchor="w", pady=(2, 0))
        self.p_base_var.trace_add("write", lambda *_: self._update_p_command_preview())
        self.p_extra_var.trace_add("write", lambda *_: self._update_p_command_preview())
        self._update_p_command_preview()
        srow = ttk.Frame(body); srow.pack(fill="x", pady=(4, 0))
        self.softfall_button = ttk.Button(
            srow, text=f"Soft fall (reverse flip, {SOFTFALL_FINAL_FRONT_N:g} N up below {SOFTFALL_TRIGGER_DEG:g}°)",
            command=self.soft_fall, state="disabled")
        self.softfall_button.pack(side="left", padx=4)
        self.softfall_dry_button = ttk.Button(srow, text="Soft fall dry run (no thrust)",
                                              command=lambda: self.soft_fall(dry=True), state="disabled")
        self.softfall_dry_button.pack(side="left", padx=4)
        ttk.Label(srow, text=f"wall: front {SOFTFALL_FRONT_N:g} N (wall + 72° CCW), rear {SOFTFALL_REAR_N:g} N pulling away; "
                  f"then front → {SOFTFALL_FINAL_FRONT_N:g} N; below {SOFTFALL_TRIGGER_DEG:g}° rear servo holds still").pack(
            side="left", padx=6)
        crow = ttk.Frame(body); crow.pack(fill="x", pady=(4, 0))
        self.climb_button = ttk.Button(crow, text="Wall climb", command=self.wall_climb, state="disabled")
        self.climb_button.pack(side="left", padx=4)
        ttk.Label(crow, text="each motor").pack(side="left", padx=(8, 2))
        self.climb_n_var = tk.StringVar(value=f"{CLIMB_DEFAULT_N:g}")
        self.climb_deg_var = tk.StringVar(value=f"{CLIMB_DEFAULT_DEG:g}")
        n_box = ttk.Spinbox(crow, textvariable=self.climb_n_var, width=6, from_=0, to=CLIMB_MAX_N, increment=.5)
        n_box.pack(side="left")
        ttk.Label(crow, text="N     theta (0° = into wall, 90° = straight up)").pack(side="left", padx=2)
        deg_box = ttk.Spinbox(crow, textvariable=self.climb_deg_var, width=6, from_=0, to=90, increment=5)
        deg_box.pack(side="left")
        ttk.Button(crow, text="Apply (Enter)", command=self.apply_climb).pack(side="left", padx=6)
        for box in (n_box, deg_box):
            box.bind("<Return>", lambda event: self.apply_climb())
        self.climb_text = tk.StringVar()
        ttk.Label(crow, textvariable=self.climb_text).pack(side="left", padx=6)
        self.climb_target = (CLIMB_DEFAULT_N, CLIMB_DEFAULT_DEG)   # last applied (N each, degrees)
        self.climb_N = 0.0                           # thrust now, ramping to the target
        self.climb_tick_s = 0.0
        for var in (self.climb_n_var, self.climb_deg_var):
            var.trace_add("write", lambda *_: self._update_climb_preview())
        self._update_climb_preview()
        trow = ttk.Frame(body); trow.pack(fill="x", pady=(4, 0))
        self.climb_presets = {}
        self.climb_buttons = {}
        for name, key, default, color in (("UP", "u", CLIMB_UP_N, "#a5d6a7"), ("HOLD", "h", CLIMB_HOLD_N, "#fff59d"),
                                          ("DOWN", "d", CLIMB_DOWN_N, "#90caf9")):
            button = tk.Button(trow, text=f"{name} ({key.upper()})", bg=color, width=12, height=2,
                               font=("TkDefaultFont", 12, "bold"), command=lambda n=name: self.climb_go(n))
            button.pack(side="left", padx=(4, 2))
            self.climb_buttons[name] = button
            self.climb_presets[name] = tk.StringVar(value=f"{default:g}")
            ttk.Entry(trow, textvariable=self.climb_presets[name], width=5).pack(side="left")
            ttk.Label(trow, text="N").pack(side="left", padx=(2, 10))
            root.bind_all(f"<KeyPress-{key}>", lambda event, n=name: self._climb_key(event, n))
            root.bind_all(f"<KeyPress-{key.upper()}>", lambda event, n=name: self._climb_key(event, n))
        tk.Button(trow, text="FLIP DOWN (F) x2", bg="#ffab91", height=2, font=("TkDefaultFont", 12, "bold"),
                  command=self.flip_down).pack(side="left", padx=(4, 10))
        for key in ("f", "F"):
            root.bind_all(f"<KeyPress-{key}>", lambda event: None if isinstance(event.widget, (tk.Entry, ttk.Entry))
                          else self.flip_down())
        ttk.Label(trow, text="After P flip-up reaches the wall, HOLD switches to wall climb").pack(side="left", padx=4)
        self._climb_reset()
        strow = ttk.Frame(body); strow.pack(fill="x", pady=(4, 0))
        ttk.Label(strow, text="Steer on the wall (hold):").pack(side="left", padx=4)
        for text, sign in (("◀ LEFT", 1), ("RIGHT ▶", -1)):
            button = tk.Button(strow, text=text, width=10, bg="#e1bee7", font=("TkDefaultFont", 11, "bold"))
            button.pack(side="left", padx=2)
            button.bind("<ButtonPress-1>", lambda event, s=sign: self.steer(s))
            button.bind("<ButtonRelease-1>", lambda event: self.steer(0))
        self.steer_var = tk.StringVar(value=f"{CLIMB_STEER_DEG:g}")
        ttk.Entry(strow, textvariable=self.steer_var, width=5).pack(side="left", padx=(8, 2))
        ttk.Label(strow, text=f"° wheel angle (max {CLIMB_STEER_MAX_DEG:g}). Left / Right arrow keys work too; "
                  "letting go straightens the wheels.").pack(side="left")
        self.steer_sign = 0
        self._steer_release_job = None
        for key, sign in (("Left", 1), ("Right", -1)):
            root.bind_all(f"<KeyPress-{key}>", lambda event, s=sign: self._steer_key(event, s))
            root.bind_all(f"<KeyRelease-{key}>", lambda event, s=sign: self._steer_key_up(s))
        root.bind("<FocusOut>", lambda event: self.steer(0) if event.widget is root else None)
        self.front_mode = None

        self.status = tk.StringVar(value="Disconnected. Motors off.")
        ttk.Label(body, textvariable=self.status, wraplength=800,
                  font=("TkDefaultFont", 10, "bold")).pack(fill="x", pady=12)
        self.imu_text = tk.StringVar(value="IMU angle: —")
        ttk.Label(body, textvariable=self.imu_text, font=("TkDefaultFont", 13)).pack(anchor="w")
        ttk.Label(body, text="Hold chassis at your 0° pose, then click Zero IMU. The offset is saved.",
                  wraplength=800).pack(anchor="w")
        self.front_target_text = tk.StringVar(value="Servo targets: —")
        ttk.Label(body, textvariable=self.front_target_text).pack(anchor="w")
        self.zero_text = tk.StringVar()
        ttk.Label(body, textvariable=self.zero_text).pack(anchor="w", pady=(2, 8))
        ttk.Button(body, text="Reset all servo marks", command=self.reset_marks).pack(anchor="w", pady=(0, 5))

        wrow = ttk.Frame(body); wrow.pack(anchor="w", pady=(0, 5))
        ttk.Label(wrow, text="Front wheels straight-ahead zero (saves right away):").pack(side="left")
        self.wheel_texts = []
        for wheel, side in enumerate(("Left", "Right")):
            ttk.Label(wrow, text=f"{side} wheel").pack(side="left", padx=(14, 3))
            for text, step in (("◀ 2", -2.0), ("◀ 0.5", -.5)):
                ttk.Button(wrow, text=text, width=5, command=lambda w=wheel, d=step: self.trim_wheel(w, d)).pack(side="left")
            self.wheel_texts.append(tk.StringVar(value="—"))
            ttk.Label(wrow, textvariable=self.wheel_texts[-1], width=7, anchor="center").pack(side="left")
            for text, step in (("0.5 ▶", .5), ("2 ▶", 2.0)):
                ttk.Button(wrow, text=text, width=5, command=lambda w=wheel, d=step: self.trim_wheel(w, d)).pack(side="left")

        self.pulse_vars = []
        self.pulse_sliders = []
        self.pulse_texts = []
        for i, side in enumerate(("rear", "front")):
            row = ttk.Frame(body); row.pack(fill="x", pady=5)
            pin = 1 if side == "rear" else 0
            ttk.Label(row, text=f"{side.capitalize()} servo (pin {pin})", width=21).pack(side="left")
            var = tk.DoubleVar(value=getattr(self.zeros, f"{side}_zero_us") or 1500)
            slider = ttk.Scale(row, from_=500, to=2500, variable=var, state="disabled",
                               command=lambda value, index=i: self._pulse_changed(index))
            slider.pack(side="left", fill="x", expand=True)
            self.pulse_vars.append(var); self.pulse_sliders.append(slider)
            pulse_text = tk.StringVar(value=f"{var.get():.0f} µs")
            ttk.Label(row, textvariable=pulse_text, width=9).pack(side="left", padx=4)
            self.pulse_texts.append(pulse_text)
            ttk.Button(row, text="Save up zero", command=lambda s=side: self.save_mark(s, "zero")).pack(side="left", padx=4)
            if side == "rear":
                ttk.Button(row, text="Save wall pose", command=lambda s=side: self.save_mark(s, "wall")).pack(side="left", padx=4)
            if side == "front":
                ttk.Button(row, text="Save down pose", command=lambda: self.save_mark("front", "down")).pack(side="left", padx=4)

        ttk.Label(body, text="With chassis flat, save rear UP and WALL poses, and front UP and DOWN poses. "
                  "The front wall direction is calculated halfway between UP and DOWN. Both sliders span 500–2500 µs.",
                  wraplength=800).pack(anchor="w", pady=(2, 9))
        self.thrust_vars = []
        self.thrust_sliders = []
        self.thrust_texts = []
        for side, pin, curve in (("rear", 12, self.curves.rear), ("front", 11, self.curves.front)):
            row = ttk.Frame(body); row.pack(fill="x", pady=5)
            ttk.Label(row, text=f"{side.capitalize()} thrust (pin {pin})", width=21).pack(side="left")
            var = tk.DoubleVar(value=0)
            slider = ttk.Scale(row, from_=0, to=curve.thrust_N[-1],
                               variable=var, state="disabled", command=lambda value, s=side: self._thrust_changed(s))
            slider.pack(side="left", fill="x", expand=True)
            label = tk.StringVar(value="0.00 N / 1000 µs")
            ttk.Label(row, textvariable=label, width=22).pack(side="left", padx=7)
            tk.Button(row, text=f"{side.capitalize()} OFF", bg="#e57373", activebackground="#c62828",
                      command=lambda i=len(self.thrust_vars): self.motor_off(i)).pack(side="left", padx=4)
            self.thrust_vars.append(var); self.thrust_sliders.append(slider); self.thrust_texts.append(label)
        ttk.Label(body, text="Thrust sliders use the settled new bench curve (estimate, not a force reading). "
                  "Servo angles are commands, not measured positions.", wraplength=800).pack(anchor="w", pady=8)
        self._show_zeros()
        root.protocol("WM_DELETE_WINDOW", self.close)
        root.after(50, self._tick)

    def _show_zeros(self):
        rear = "—" if self.zeros.rear_zero_us is None else f"{self.zeros.rear_zero_us:.0f} µs"
        front = "—" if self.zeros.front_zero_us is None else f"{self.zeros.front_zero_us:.0f} µs"
        rear_wall = "—" if self.zeros.rear_wall_us is None else f"{self.zeros.rear_wall_us:.0f} µs"
        front_down = "—" if self.zeros.front_down_us is None else f"{self.zeros.front_down_us:.0f} µs"
        front_wall = ("—" if self.zeros.front_zero_us is None or self.zeros.front_down_us is None
                      else f"{(self.zeros.front_zero_us + self.zeros.front_down_us) / 2:.0f} µs")
        self.zero_text.set(f"Rear: up {rear}, wall {rear_wall}    |    Front: up {front}, down {front_down}, computed wall {front_wall}")

    def _update_p_command_preview(self):
        try:
            base, extra = float(self.p_base_var.get()), float(self.p_extra_var.get())
            if not all(math.isfinite(v) and v >= 0 for v in (base, extra)) or base + extra > P_MAX_FRONT_N:
                raise ValueError
            rear_us, front_us = p_flip_pulses(self.command_curves, base, extra)
            rear_n = self.curves.rear.estimated_thrust_for_pulse(rear_us)
            start_n = self.curves.front.estimated_thrust_for_pulse(front_us[0])
            wall_n = self.curves.front.estimated_thrust_for_pulse(front_us[-1])
            self.p_pwm_text.set(
                f"P PWM retained: front at 0° {front_us[0]:.0f} µs ≈ {start_n:.1f} new N; "
                f"front at 90° {front_us[-1]:.0f} µs ≈ {wall_n:.1f} new N; "
                f"rear {rear_us:.0f} µs ≈ {rear_n:.1f} new N.")
        except ValueError:
            self.p_pwm_text.set("Enter valid previous-curve base and extra values to preview the P flip PWM.")

    def _climb_inputs(self):
        try:
            thrust, deg = float(self.climb_n_var.get()), float(self.climb_deg_var.get())
        except ValueError:
            raise ValueError("Wall climb: thrust and theta must be numbers") from None
        if not 0 <= thrust <= CLIMB_MAX_N or not 0 <= deg <= 90:
            raise ValueError(f"Wall climb: thrust must be 0–{CLIMB_MAX_N:g} N and theta 0–90°")
        return thrust, deg

    def _update_climb_preview(self):
        try:
            thrust, deg = self._climb_inputs()
        except ValueError:
            self.climb_text.set("—")
            return
        up, wall = (2 * thrust * f(math.radians(deg)) for f in (math.sin, math.cos))
        self.climb_text.set(f"up {up:.1f} N of {ROBOT_WEIGHT_N:.1f} N weight, into wall {wall:.1f} N")

    def wall_climb(self):
        """Both props to the typed theta, motors off. Arm motors locks theta and ramps both motors together."""
        try:
            target = self._climb_inputs()
        except ValueError as error:
            self.status.set(str(error))
            return
        self.start_tracking("climb")
        if self.tracking and self.front_mode == "climb":
            self.climb_N = 0.0
            try:
                self.link.set_climb_angle(target[1])
                self.climb_target = target
            except HardwareError as error:
                self.stop()
                self.status.set(str(error))

    def apply_climb(self):
        if not (self.tracking and self.front_mode == "climb"):
            self.status.set("Click Wall climb first")
            return
        try:
            target = self._climb_inputs()
            if self.flipdown:
                raise ValueError("Flip down is running; only STOP works now")
            if self.climb_turn is not None:
                raise ValueError("Still switching to wall climb; wait for theta to finish turning")
            if self.esc_state != "DISARMED" and target[1] != self.climb_target[1]:
                self.climb_deg_var.set(f"{self.climb_target[1]:g}")
                raise ValueError(f"Theta is locked at {self.climb_target[1]:g}° while armed; nothing changed. "
                                 "Press Enter again to apply the thrust")
            self.link.set_climb_angle(target[1])
            self.climb_target = target
            self.climb_preset = ""
            self.status.set(f"Wall climb: both going to {target[0]:g} N at {target[1]:g}°"
                            + ("." if self.esc_state == "ACTIVE" else " (motors off)."))
        except (HardwareError, ValueError) as error:
            self.status.set(str(error))

    def _climb_key(self, event, name):
        if isinstance(event.widget, (tk.Entry, ttk.Entry)):
            return                                   # typing in a box
        if self.esc_state == "ACTIVE" and (self.front_mode == "climb" or self.auto == "p"):
            self.climb_go(name)

    def _climb_preset_N(self, name):
        try:
            value = float(self.climb_presets[name].get())
        except ValueError:
            raise ValueError(f"{name} thrust must be a number; nothing changed") from None
        if not 0 <= value <= CLIMB_MAX_N:
            raise ValueError(f"{name} thrust must be 0–{CLIMB_MAX_N:g} N; nothing changed")
        return value

    def climb_go(self, name):
        """UP / HOLD / DOWN: same thrust change on both motors. HOLD also takes over from a finished flip-up."""
        self.root.focus_set()                        # so the U / H / D keys work afterwards
        try:
            thrust = self._climb_preset_N(name)
            if self.esc_state != "ACTIVE":
                raise ValueError("Start P flip-up (or Wall climb and arm) first")
            if self.auto == "p":
                if name != "HOLD":
                    raise ValueError("Press HOLD first to switch from flip-up to wall climb")
                if not self.climb_handover:
                    self._climb_inputs()             # theta must be valid before switching
                    if self.angle < CLIMB_MIN_CHASSIS_DEG:
                        raise ValueError(f"Not on the wall yet: {self.angle:.0f}°, needs {CLIMB_MIN_CHASSIS_DEG:g}°")
                    self.climb_handover = True
                    self.climb_handover_s = time.monotonic()
                    self.climb_turn = self._climb_inputs()[1]
                    self.link.flip_to_climb()
                return
            if self.front_mode != "climb":
                raise ValueError("Start P flip-up (or Wall climb and arm) first")
            if self.flipdown:
                raise ValueError("Flip down is running; only STOP works now")
            if self.climb_turn is not None:
                raise ValueError("Still switching to wall climb; wait for theta to finish turning")
            self.climb_target = (thrust, self.climb_target[1])
            self.climb_preset = name
        except (HardwareError, ValueError) as error:
            self.climb_message = (str(error), time.monotonic() + 2.5)
            self.status.set(str(error))

    def _steer_key(self, event, sign):
        if isinstance(event.widget, (tk.Entry, ttk.Entry)):
            return                                   # moving the cursor in a box
        if self._steer_release_job is not None:      # key repeat: a release followed at once by a press
            self.root.after_cancel(self._steer_release_job)
            self._steer_release_job = None
        self.steer(sign)

    def _steer_key_up(self, sign):
        if self.steer_sign == sign and self._steer_release_job is None:
            self._steer_release_job = self.root.after(60, self._steer_released)

    def _steer_released(self):
        self._steer_release_job = None
        self.steer(0)

    def steer(self, sign):
        """+1 left, -1 right, 0 straight. Only during wall climb; never stops the motors."""
        if sign == self.steer_sign:
            return
        if self.front_mode != "climb" or not self.tracking or self.flipdown:
            self.steer_sign = 0
            return
        try:
            size = float(self.steer_var.get()) if sign else 0.0
            if not 0 <= size <= CLIMB_STEER_MAX_DEG:
                raise ValueError
            self.link.set_wall_steer(sign * size)
            self.steer_sign = sign
        except ValueError:
            self._climb_say(f"Steering angle must be 0–{CLIMB_STEER_MAX_DEG:g}°; wheels unchanged", 2.5)
        except HardwareError as error:
            self._climb_say(str(error), 2.5)

    def flip_down(self):
        """Wall climb -> soft fall without disarming. Only with the rear wheels on the floor: needs two presses."""
        if self.front_mode != "climb" or self.flipdown or self.climb_turn is not None:
            if self.tracking and self.front_mode == "climb":
                self.climb_message = ("Still turning or already flipping down; wait", time.monotonic() + 2.5)
            return
        if self.esc_state == "ARMING":
            return
        self.root.focus_set()
        now = time.monotonic()
        if now > self.flipdown_confirm_until:
            self.flipdown_confirm_until = now + FLIPDOWN_CONFIRM_S
            self._climb_say("Are the rear wheels ON THE FLOOR? The lift stops, so it drops if not. Press FLIP DOWN again within 3 s.",
                            FLIPDOWN_CONFIRM_S)
            return
        self.flipdown_confirm_until = 0.0
        try:
            self.steer(0)
            self.link.flip_down()
            self.flipdown, self.flipdown_s = "asked", now
        except HardwareError as error:
            self._climb_say(str(error))

    def _climb_say(self, text, seconds=4.0):
        self.climb_message = (text, time.monotonic() + seconds)
        self.status.set(text)

    def _flipdown_step(self):
        note, age = self.link.flipdown_note, time.monotonic() - self.flipdown_s
        if note.startswith("refused"):
            self.flipdown = None
            self._climb_say(f"Flip down {note}. Still holding on the wall.")
        elif self.flipdown == "asked" and note in ("started", "ready"):
            self.flipdown = "prep"
            self.climb_message = ("", 0.0)
        if self.flipdown == "prep" and note == "ready":
            dry = self.esc_state != "ACTIVE"
            self.flipdown = None
            self._close_p_log()
            self.front_mode = "softfall"
            self.auto = "softfall_dry" if dry else "softfall"
            self.arm_button.configure(state="disabled")
            self.softfall_sent_s = time.monotonic()
            self.auto_start = self.softfall_sent_s - SOFTFALL_FRONT_RAMP_S + FLIPDOWN_FRONT_RAMP_S
            self._softfall_start_on_pi(FLIPDOWN_FRONT_RAMP_S)
            self._softfall_open_log(dry)
        elif self.flipdown == "asked" and age > 1.0:
            self.status.set("Flip down: the Pi has not answered. STOP if it does not start.")
        elif self.flipdown == "prep":
            self.status.set(f"FLIP DOWN: rear off and turning round, front to {SOFTFALL_FRONT_N:g} N "
                            f"(front {self.climb_each[1]:.1f} N, rear {self.climb_each[0]:.1f} N). STOP or Esc cuts both motors."
                            + (" Taking too long: IMU may not read upright. Support it and STOP." if age > 12 else ""))

    def _climb_take_over(self):
        """The Pi switched from flip-up to wall climb: start from the thrusts the motors have now."""
        self.climb_handover = False
        rear_pct, front_pct = self.link.latest["esc_pct"]
        self.climb_each = [curve.estimated_thrust_for_pulse(1000 + 10 * pct) for curve, pct in
                           ((self.curves.rear, rear_pct), (self.curves.front, front_pct))]
        self._close_p_log()
        self.auto = None
        self.front_mode = "climb"
        self.climb_lifted = True
        self.climb_preset = "HOLD"
        self.climb_target = (self._climb_preset_N("HOLD"), 0.0)
        self.climb_N = min(self.climb_each)
        self.auto_start = self.climb_tick_s = time.monotonic()
        self._climb_start_log()

    def _climb_start_log(self):
        try:
            LOG_DIR.mkdir(exist_ok=True)
            self.p_log_path = LOG_DIR / f"climb_{datetime.now():%Y%m%d_%H%M%S}.csv"
            self.p_log_file = open(self.p_log_path, "w", newline="")
            self.p_log = csv.writer(self.p_log_file)
            self.p_log.writerow(["t_s", "chassis_deg", "target_N_each", "target_theta_deg", "commanded_N_each",
                                 "front_teensy_pct", "rear_teensy_pct", "rear_servo_cmd_deg", "front_servo_cmd_deg",
                                 "ax_g", "ay_g", "az_g", "pitch_rate_dps"])
        except OSError:
            self.p_log = self.p_log_file = self.p_log_path = None
        self.climb_t0_ms = self.link.latest["time_ms"]
        self._climb_log_samples()

    def _climb_log_samples(self):
        """One row per Teensy sample (50 Hz). t_s is Teensy time; the last 2.5 s before thrust
        (t_s < 0) are kept as the standing-still accelerometer reference. On the wall ax points up."""
        target_N, target_deg = self.climb_target
        while True:
            try: d = self.link.telemetry_queue.get_nowait()
            except queue.Empty: return
            t = (d["time_ms"] - self.climb_t0_ms) / 1000
            if not self.p_log or t < -2.5:
                continue
            rear_pct, front_pct = d["esc_pct"]
            g = d["gimbal_deg"]
            self.p_log.writerow([f"{t:.3f}", f"{self.imu_zero.raw_pitch_zero_deg - d['pitch_deg']:.2f}", f"{target_N:g}",
                                 f"{target_deg:g}", f"{self.climb_N:.2f}", f"{front_pct:.2f}", f"{rear_pct:.2f}",
                                 f"{g[0]:.1f}", f"{g[1]:.1f}", *(f"{a:.3f}" for a in d["accel_g"]),
                                 f"{d['pitch_rate_dps']:.2f}"])

    def _climb_control(self):
        """Ramp both motors together to the applied thrust."""
        now = time.monotonic()
        dt = min(.1, now - self.climb_tick_s)
        self.climb_tick_s = now
        target_N, target_deg = self.climb_target
        for i, side in enumerate(("rear", "front")):
            value = self.climb_each[i]
            up = CLIMB_RAMP_UP_N_PER_S
            if self.flipdown == "prep":
                target_N = SOFTFALL_FRONT_N if side == "front" else 0.0
            if self.climb_preset == "HOLD" and self.climb_lifted:
                up = CLIMB_CATCH_N_PER_S             # catching it, or getting to HOLD after flip-up
            self.climb_each[i] = value + min(up * dt, max(-CLIMB_RAMP_DOWN_N_PER_S * dt, target_N - value))
            self.thrust_vars[i].set(self.climb_each[i])
            self._thrust_changed(side)
        self.climb_N = min(self.climb_each)
        if self.climb_N >= CLIMB_DOWN_N:
            self.climb_lifted = True
        if self.climb_turn is not None and all(abs(v - target_N) < .05 for v in self.climb_each):
            # Both motors are at HOLD and still pushing straight into the wall: now turn toward up.
            self.link.set_climb_angle(self.climb_turn)
            self.climb_target, target_deg = (target_N, self.climb_turn), self.climb_turn
            self.climb_turn = None
        self._climb_log_samples()
        message, until = self.climb_message
        if self.flipdown:
            return                                   # _flipdown_step shows the status
        if now < until:
            self.status.set(message)
            return
        self.status.set(f"Wall climb {self.climb_preset}: both {self.climb_N:.1f} N (going to {target_N:g} N), theta {target_deg:g}°, "
                        f"{ {1: 'steering LEFT, ', -1: 'steering RIGHT, '}.get(self.steer_sign, '')}"
                        f"chassis {self.angle:.1f}°. STOP or Esc cuts both motors.")

    def _mode_code(self):
        if self.front_mode == "softfall" and self.link and self.link.softfall_switched:
            return "softfall_down"
        return self.front_mode

    def connect(self):
        if self.link and not self.link.closed:
            self.status.set("Already connected")
            return
        if self.link:
            self.link.disconnect()
            self.link = None
        self.connect_button.configure(state="disabled")
        self.status.set("Connecting; motors remain disarmed…")
        def worker():
            link = PoweredPiLink()
            try:
                link.connect()  # sends stop before accepting commands
                deadline = time.monotonic() + 4
                while time.monotonic() < deadline:
                    try:
                        link.assert_telemetry()
                        break
                    except HardwareError:
                        time.sleep(.05)
                link.assert_telemetry()
                if link.latest["armed"]:
                    raise HardwareError("Teensy still reports armed; stop and reconnect")
                self.events.put(("connected", link))
            except Exception as error:
                link.disconnect()
                self.events.put(("error", str(error)))
        threading.Thread(target=worker, daemon=True).start()

    def _pulse_changed(self, index):
        self.pulse_texts[index].set(f"{self.pulse_vars[index].get():.0f} µs")
        if self._setting or not self.link or self.tracking or self.esc_state != "DISARMED":
            return
        if self._jog_job is not None:
            self.root.after_cancel(self._jog_job)
        self._jog_job = self.root.after(80, self._send_jog)

    def _commands(self, pulses):
        if self.link is None or self.link.zeros is None:
            raise HardwareError("Connect and read Teensy zeros first")
        return tuple(firmware_command_for_pulse(p, z, direction)
                     for p, z, direction in zip(pulses, self.link.zeros, (1, -1)))

    def _send_jog(self):
        self._jog_job = None
        try:
            self.link.assert_safe()
            self.link.send_servos(*self._commands([v.get() for v in self.pulse_vars]))
        except (HardwareError, ValueError) as error:
            self.status.set(str(error))

    def save_mark(self, side, kind):
        try:
            if not self.link or self.tracking or self.esc_state != "DISARMED":
                raise HardwareError("Connect, stop tracking, and disarm before saving a pose")
            self.link.assert_safe()
            if self.link.latest["armed"]:
                raise HardwareError("Disarm ESCs before saving servo poses")
            if self._jog_job is not None:
                self.root.after_cancel(self._jog_job)
                self._send_jog()
            index = 0 if side == "rear" else 1
            pulse = float(self.pulse_vars[index].get())
            desired = self._commands([v.get() for v in self.pulse_vars])[index]
            if abs(self.link.latest["gimbal_deg"][index] - desired) > 2:
                raise HardwareError("Wait for the servo to reach the slider pose, then save zero")
            if kind == "wall":
                zero = getattr(self.zeros, f"{side}_zero_us")
                if zero is None:
                    raise HardwareError(f"Save the {side} up-facing zero first")
                if abs(pulse - zero) < 50:
                    raise HardwareError("Wall pose is too close to up zero; move the servo to face away from wall")
                setattr(self.zeros, f"{side}_wall_us", pulse)
                if side == "front":
                    self.zeros.front_wall_estimated = False
            elif kind == "down":
                if side != "front" or self.zeros.front_zero_us is None:
                    raise HardwareError("Save the front up-facing zero before its down pose")
                if abs(pulse - self.zeros.front_zero_us) < 50:
                    raise HardwareError("Down pose is too close to the front up zero")
                self.zeros.front_down_us = pulse
            else:
                setattr(self.zeros, f"{side}_zero_us", pulse)
                setattr(self.zeros, f"{side}_wall_us", None)
                if side == "front":
                    self.zeros.front_down_us = None
                    self.zeros.front_wall_estimated = False
            self.zeros.save(ZERO_PATH)
            self._show_zeros()
            name = {"zero": "up-facing zero", "wall": "wall-thrust pose", "down": "down-facing pose"}[kind]
            self.status.set(f"Saved {side} {name} at {pulse:.0f} µs. It will load next time.")
        except (HardwareError, ValueError, OSError) as error:
            self.status.set(str(error))

    def trim_wheel(self, wheel, step):
        """Nudge one front wheel's straight-ahead zero; the Teensy moves it and saves it at once."""
        try:
            if not self.link or self.link.closed or self.tracking or self.free or self.esc_state != "DISARMED":
                raise HardwareError("Connect and press STOP before changing the wheel zeros")
            if self.link.steer_zeros is None:
                raise HardwareError("Waiting for the Teensy's saved wheel zeros")
            if time.monotonic() < self.wheel_wait_until:
                return                                   # last click not confirmed by the Teensy yet
            new = max(-90.0, min(90.0, self.link.steer_zeros[wheel] + step))
            self.wheel_before = self.link.steer_zeros
            self.link.set_steer_zero(wheel, new)
            self.wheel_wait_until = time.monotonic() + .5
            self.status.set(f"{('Left', 'Right')[wheel]} wheel zero: sent {new:+.1f}° to the Teensy…")
        except HardwareError as error:
            self.status.set(str(error))

    def _show_wheel_zeros(self):
        zeros = self.link.steer_zeros if self.link and not self.link.closed else None
        for text, value in zip(self.wheel_texts, zeros or (None, None)):
            text.set("—" if value is None else f"{value:+.1f}°")
        if self.wheel_before is not None and zeros is not None and zeros != self.wheel_before:
            self.wheel_before, self.wheel_wait_until = None, 0.0
            self.status.set(f"Wheel zeros saved on the Teensy: left {zeros[0]:+.1f}°, right {zeros[1]:+.1f}°.")

    def reset_marks(self):
        if self.tracking or self.esc_state != "DISARMED" or (self.link and self.link.latest and self.link.latest["armed"]):
            self.status.set("STOP and disarm before resetting servo marks")
            return
        self.zeros = WallZeros()
        self.zeros.save(ZERO_PATH)
        self._show_zeros()
        self.status.set("All servo marks cleared. Use the full PWM sliders to save both up and wall poses.")

    def zero_imu(self):
        try:
            if not self.link or self.tracking or self.esc_state != "DISARMED":
                raise HardwareError("Stop tracking and disarm motors before zeroing the IMU")
            self.link.assert_telemetry()
            if self.link.latest["armed"]:
                raise HardwareError("Disarm motors before zeroing the IMU")
            raw = float(self.link.latest["pitch_deg"])
            if not math.isfinite(raw):
                raise HardwareError("Raw IMU pitch is invalid")
            self.imu_zero.raw_pitch_zero_deg = raw
            self.imu_zero.save(IMU_ZERO_PATH)
            self.angle = 0.0
            self.imu_text.set(f"IMU angle: 0.0°   (raw {raw:.1f}°)")
            self.status.set(f"IMU zero saved. Raw {raw:.1f}° now means chassis 0°.")
        except (HardwareError, ValueError, OSError) as error:
            self.status.set(str(error))

    def start_tracking(self, mode):
        if self.tracking:
            self.status.set("Press STOP before starting the other mode")
            return
        try:
            self.link.assert_safe()
            angle = self.imu_zero.angle(float(self.link.latest["pitch_deg"]))
            for test_angle in range(int(ANGLE_MIN_DEG), int(ANGLE_MAX_DEG) + 1):
                self.zeros.track_pulses(test_angle, mode)
            self.zeros.track_pulses(angle, mode)
            front_wall_us = (self.zeros.front_zero_us + self.zeros.front_down_us) / 2
            self.link.start_wall_tracking(self.zeros.rear_zero_us, self.zeros.front_zero_us,
                                          self.zeros.rear_wall_us, front_wall_us,
                                          self.zeros.front_down_us,
                                          *self.link.zeros, front_mode=mode,
                                          imu_zero_raw_deg=self.imu_zero.raw_pitch_zero_deg)
            self.tracking = True
            self.front_mode = mode
            self.flip_button.configure(state="disabled")
            self.p_button.configure(state="disabled")
            self.softfall_button.configure(state="disabled")
            self.climb_button.configure(state="disabled")
            self.softfall_dry_button.configure(state="disabled")
            self.both_button.configure(state="disabled")
            self.backout_button.configure(state="disabled")
            self.free_arm_button.configure(state="disabled")
            self.imu_zero_button.configure(state="disabled")
            for slider in self.pulse_sliders: slider.configure(state="disabled")
            self.arm_button.configure(state="normal")
            if mode == "staged":
                self.status.set("Flip-up: front starts down, reaches wall-facing at 30°, then tracks the wall. Steering holds straight; motors off until armed.")
            elif mode == "staged_45":
                self.status.set("P flip-up: front starts down, reaches wall-facing at 45°, then tracks the wall. Steering holds straight; motors off until armed.")
            elif mode == "backout":
                self.status.set("Wall backout: both servos follow the IMU. Manual motor arming and thrust sliders are available; P control stays off.")
            elif mode == "climb":
                self.status.set("Wall climb: both props turning to theta, motors off. "
                                "Arm motors locks theta and ramps both motors together.")
            else:
                self.status.set("Both toward wall: gimbals track the wall from 0°. Steering holds straight; motors off until armed.")
        except (HardwareError, ValueError) as error:
            self.status.set(str(error))

    def p_flip(self):
        """Flip-up tracking + arm, then front thrust from the tilt angle (P controller)."""
        if self.tracking:
            self.status.set("Press STOP before starting P flip-up")
            return
        try:
            base, extra = float(self.p_base_var.get()), float(self.p_extra_var.get())
        except ValueError:
            self.status.set("P flip-up: base and extra must be numbers")
            return
        if not (math.isfinite(base) and math.isfinite(extra) and base >= 0 and extra >= 0):
            self.status.set("P flip-up: base and extra must be zero or positive")
            return
        if base + extra > P_MAX_FRONT_N:
            self.status.set(f"P flip-up: previous-curve base + extra must be at most {P_MAX_FRONT_N:g} N")
            return
        rear_us, front_us = p_flip_pulses(self.command_curves, base, extra)
        self.start_tracking("staged_45")
        if not self.tracking:
            return
        self.auto = "p"
        self.p_gains = (base, extra)
        self.arm()
        if self.esc_state != "ARMING":
            self.stop()
            self.status.set("P flip-up cancelled; motors not armed.")
            return
        try:
            LOG_DIR.mkdir(exist_ok=True)
            self.p_log_path = LOG_DIR / f"p_flip_{datetime.now():%Y%m%d_%H%M%S}.csv"
            self.p_log_file = open(self.p_log_path, "w", newline="")
            self.p_log = csv.writer(self.p_log_file)
            self.p_log.writerow([f"# previous_curve_base_N={base:g} previous_curve_extra_N={extra:g} "
                                 f"rear_previous_curve_N={P_REAR_N:g} front_start_pwm_us={front_us[0]:.2f} "
                                 f"rear_pwm_us={rear_us:.2f}"])
            self.p_log.writerow(["t_s", "angle_deg", "front_target_est_N", "front_teensy_est_N", "rear_teensy_est_N",
                                 "front_teensy_pct", "rear_teensy_pct"])
        except OSError as error:
            self.p_log = self.p_log_file = None
            self.status.set(f"P flip-up running, but log could not be opened: {error}")
            return
        self.status.set(f"P flip-up: front gimbal wall-facing at 45°. Arming 3 s; "
                        f"front starts at {front_us[0]:.0f} µs, rear {rear_us:.0f} µs. STOP or Esc aborts.")

    def _p_table(self):
        """Keep previous PWM commands; new curve changes only displayed N estimates."""
        base, extra = self.p_gains
        rear_us, front_us = p_flip_pulses(self.command_curves, base, extra)
        return (rear_us - 1000) / 10, [(pulse - 1000) / 10 for pulse in front_us]

    def _p_start_on_pi(self):
        """Hand the controller to the Pi: it now sets thrust on every IMU sample by itself."""
        rear_pct, table = self._p_table()
        self.link.start_pflip(rear_pct, P_RAMP_IN_S, table)

    def _p_control(self):
        """Display and log only. The Pi computes thrust; the laptop just watches the Teensy."""
        base, extra = self.p_gains
        t = time.monotonic() - self.auto_start
        if not self.link.pflip_confirmed and t > 0.7:
            raise HardwareError("Pi did not confirm P flip-up; deploy the updated pi_bridge to the Pi")
        angle = min(90.0, max(0.0, self.angle))
        previous_target = base + extra * (90.0 - angle) / 90.0
        target_pulse = self.command_curves.front.pulse_for_manual_bench_thrust(previous_target)
        target = self.curves.front.estimated_thrust_for_pulse(target_pulse)
        rear_pct, front_pct = self.link.latest["esc_pct"]   # Teensy's actual throttle now
        rear, front = (curve.estimated_thrust_for_pulse(1000 + 10 * pct) for curve, pct in
                       zip((self.curves.rear, self.curves.front), (rear_pct, front_pct)))
        for i, (value, pct) in enumerate(zip((rear, front), (rear_pct, front_pct))):
            self.thrust_vars[i].set(value)
            self.thrust_texts[i].set(f"{value:.2f} N / {1000 + 10*pct:.0f} µs")
        if self.p_log:
            self.p_log.writerow([f"{t:.3f}", f"{self.angle:.2f}", f"{target:.3f}", f"{front:.3f}", f"{rear:.3f}",
                                 f"{front_pct:.2f}", f"{rear_pct:.2f}"])
        self.status.set(f"P flip-up (running on Pi): angle {self.angle:.1f}°, front {front:.2f} N, "
                        f"rear {rear:.2f} N. STOP or Esc to disarm.")

    def _softfall_pcts(self):
        """ESC % for the soft-fall thrusts (front, rear, final front), from the settled bench curve."""
        front_us = self.curves.front.pulse_for_manual_bench_thrust(SOFTFALL_FRONT_N)
        rear_us = self.curves.rear.pulse_for_manual_bench_thrust(SOFTFALL_REAR_N)
        final_us = self.curves.front.pulse_for_manual_bench_thrust(SOFTFALL_FINAL_FRONT_N)
        return tuple((pulse - 1000) / 10 for pulse in (front_us, rear_us, final_us)), (front_us, rear_us, final_us)

    def soft_fall(self, dry=False):
        if self.tracking:
            self.status.set("Press STOP before starting soft fall")
            return
        _, (front_us, rear_us, final_us) = self._softfall_pcts()
        self.start_tracking("softfall")
        if not self.tracking:
            return
        if dry:
            self.auto = "softfall_dry"
            self.arm_button.configure(state="disabled")
            self.auto_start = self.softfall_sent_s = time.monotonic()
            try:
                self._softfall_start_on_pi()
            except HardwareError as error:
                self.stop()
                self.status.set(f"Soft fall dry run refused: {error}")
                return
        else:
            self.auto = "softfall"
            self.arm()
            if self.esc_state != "ARMING":
                self.stop()
                self.status.set("Soft fall cancelled; motors not armed.")
                return
        self._softfall_open_log(dry)

    def _softfall_open_log(self, dry):
        _, (front_us, rear_us, final_us) = self._softfall_pcts()
        try:
            LOG_DIR.mkdir(exist_ok=True)
            self.p_log_path = LOG_DIR / f"softfall{'_dry' if dry else ''}_{datetime.now():%Y%m%d_%H%M%S}.csv"
            self.p_log_file = open(self.p_log_path, "w", newline="")
            self.p_log = csv.writer(self.p_log_file)
            self.p_log.writerow([f"# front_N={SOFTFALL_FRONT_N:g} ({front_us:.0f} us) ramp {SOFTFALL_FRONT_RAMP_S:g} s; "
                                 f"rear_N={SOFTFALL_REAR_N:g} ({rear_us:.0f} us) ramp {SOFTFALL_REAR_RAMP_S:g} s; "
                                 f"switch below {SOFTFALL_TRIGGER_DEG:g} deg; final front {SOFTFALL_FINAL_FRONT_N:g} N "
                                 f"({final_us:.0f} us) ramp {SOFTFALL_FINAL_RAMP_S:g} s; dry={int(dry)}"])
            self.p_log.writerow(["t_s", "angle_deg", "switched", "front_teensy_est_N", "rear_teensy_est_N",
                                 "front_teensy_pct", "rear_teensy_pct", "rear_servo_cmd_deg", "front_servo_cmd_deg"])
        except OSError as error:
            self.p_log = self.p_log_file = None
            self.status.set(f"Soft fall running, but log could not be opened: {error}")
            return
        what = "DRY RUN (motors off)" if dry else "arming 3 s, then"
        self.status.set(f"Soft fall {what}: front {SOFTFALL_FRONT_N:g} N at wall + 72° CCW, rear {SOFTFALL_REAR_N:g} N away; "
                        f"below {SOFTFALL_TRIGGER_DEG:g}° rear servo holds still, front up to {SOFTFALL_FINAL_FRONT_N:g} N. "
                        f"Both motors off at {SOFTFALL_OFF_DEG:g}°, or STOP / Esc.")

    def _softfall_start_on_pi(self, front_ramp_s=SOFTFALL_FRONT_RAMP_S):
        (front_pct, rear_pct, final_pct), _ = self._softfall_pcts()
        if self.auto == "softfall_dry":
            front_pct = rear_pct = final_pct = 0.0
        self.link.start_softfall(front_pct, rear_pct, front_ramp_s, SOFTFALL_REAR_RAMP_S,
                                 final_pct, SOFTFALL_FINAL_RAMP_S, SOFTFALL_FINAL_DELAY_S,
                                 SOFTFALL_REAR_HOLD_S)

    def _softfall_control(self):
        """Display and log only; the Teensy runs the sequence."""
        t = time.monotonic() - self.auto_start
        if not self.link.softfall_confirmed and time.monotonic() - self.softfall_sent_s > 0.7:
            raise HardwareError("Soft fall not confirmed; flash the updated Teensy firmware and deploy the updated pi_bridge")
        rear_pct, front_pct = self.link.latest["esc_pct"]
        rear, front = (curve.estimated_thrust_for_pulse(1000 + 10 * pct) for curve, pct in
                       zip((self.curves.rear, self.curves.front), (rear_pct, front_pct)))
        for i, (value, pct) in enumerate(zip((rear, front), (rear_pct, front_pct))):
            self.thrust_vars[i].set(value)
            self.thrust_texts[i].set(f"{value:.2f} N / {1000 + 10*pct:.0f} µs")
        switched = self.link.softfall_switched
        if self.p_log:
            g = self.link.latest.get("gimbal_deg", (float("nan"), float("nan")))
            self.p_log.writerow([f"{t:.3f}", f"{self.angle:.2f}", int(switched), f"{front:.3f}", f"{rear:.3f}",
                                 f"{front_pct:.2f}", f"{rear_pct:.2f}", f"{g[0]:.1f}", f"{g[1]:.1f}"])
        if t < SOFTFALL_FRONT_RAMP_S:
            phase = "front ramping (wall + 72° CCW)"
        elif t < SOFTFALL_FRONT_RAMP_S + SOFTFALL_FINAL_DELAY_S:
            phase = "rear ramping (pulling away)"
        elif t < SOFTFALL_FRONT_RAMP_S + SOFTFALL_REAR_RAMP_S:
            phase = f"rear ramping, front → {SOFTFALL_FINAL_FRONT_N:g} N"
        elif t < SOFTFALL_FRONT_RAMP_S + SOFTFALL_REAR_RAMP_S + SOFTFALL_REAR_HOLD_S:
            phase = f"front at {SOFTFALL_FINAL_FRONT_N:g} N, rear holding {SOFTFALL_REAR_N:g} N"
        else:
            phase = f"front at {SOFTFALL_FINAL_FRONT_N:g} N, rear off"
        if t > SOFTFALL_FRONT_RAMP_S and self.angle < SOFTFALL_REAR_CUT_DEG:
            phase = f"tipping (below {SOFTFALL_REAR_CUT_DEG:g}°), rear cut"
        phase += (f"; below {SOFTFALL_TRIGGER_DEG:g}°: rear servo holding still" if switched
                  else f"; gimbals switch below {SOFTFALL_TRIGGER_DEG:g}°")
        label = "Soft fall DRY RUN, motors off" if self.auto == "softfall_dry" else "Soft fall"
        self.status.set(f"{label} (on Teensy): {phase}. Angle {self.angle:.1f}°, front {front:.2f} N, "
                        f"rear {rear:.2f} N. STOP or Esc to disarm.")

    def _climb_reset(self):
        self.climb_each = [0.0, 0.0]                 # rear, front thrust now
        self.climb_handover = False                  # HOLD pressed during P flip-up, waiting for the Pi
        self.climb_lifted = False                    # thrust has been near HOLD: go back to HOLD quickly
        self.climb_turn = None                       # theta to turn to once both motors reach HOLD
        self.climb_preset = ""
        self.climb_message = ("", 0.0)
        self.steer_sign = 0                          # 1 = left, -1 = right
        self.flipdown = None                         # None, "asked" or "prep": on the way to soft fall
        self.flipdown_s = self.flipdown_confirm_until = 0.0

    def _close_p_log(self):
        if self.p_log_file:
            try: self.p_log_file.close()
            except OSError: pass
        self.p_log = self.p_log_file = None

    def _thrust_changed(self, side):
        index = 0 if side == "rear" else 1
        value = self.thrust_vars[index].get()
        curve = self.curves.rear if index == 0 else self.curves.front
        pulse = curve.pulse_for_manual_bench_thrust(value)
        self.thrust_texts[index].set(f"{value:.2f} N / {pulse:.0f} µs")

    def arm(self):
        try:
            if not self.tracking or self.esc_state != "DISARMED":
                raise HardwareError("Start wall tracking before arming")
            if self.flipdown or self.auto in DRY_AUTOS:
                raise HardwareError("Dry run in progress; press STOP first")
            if any(v.get() > .01 for v in self.thrust_vars):
                raise HardwareError("Set both thrust sliders to zero before arming")
            self.link.assert_safe()
            limit_note = ""
            if self.front_mode == "backout" and math.isfinite(self.angle):
                requested = backout_rear_target_pulse(
                    self.zeros.rear_zero_us, self.zeros.rear_wall_us,
                    min(90.0, max(0.0, self.angle)))
                if requested > 2500:
                    limit_note = (f"\n\nRear backout target is {requested:.0f} µs, but the servo "
                                  "is limited to 2500 µs. Its thrust direction is not at the requested pose.")
            if not messagebox.askyesno("Arm motors", "This arms BOTH ESCs. Is the robot restrained, "
                    "props guarded, everyone clear, and an independent power cutoff ready?" + limit_note):
                return
            if self.front_mode == "climb":       # lock theta at the typed value, thrust from 0
                self._climb_reset()
                self.climb_target, self.climb_N = self._climb_inputs(), 0.0
                self.link.set_climb_angle(self.climb_target[1])
            self.link.arm_escs()
            self.esc_state = "ARMING"
            self.arm_until = time.monotonic() + 3.0
            self.arm_button.configure(state="disabled")
            self.status.set("Arming: both ESCs held at 1000 µs for 3 seconds…")
        except (HardwareError, ValueError) as error:
            self.status.set(str(error))

    def _thrust_pcts(self):
        thrusts = [v.get() if self.esc_state == "ACTIVE" else 0.0 for v in self.thrust_vars]
        esc_us = [curve.pulse_for_manual_bench_thrust(float(value)) for curve, value in
                  zip((self.curves.rear, self.curves.front), thrusts)]
        return esc_us, [(pulse - 1000) / 10 for pulse in esc_us]

    def _send_free(self):
        """No-mode arm: send the servo slider poses and slider thrust every tick (feeds the Teensy watchdog)."""
        esc_us, _ = self._thrust_pcts()
        self.link.send_actuators(*self._commands([v.get() for v in self.pulse_vars]), *esc_us)

    def motor_off(self, index):
        """Set one motor to 0 right away. In an automatic sequence, stop everything instead."""
        if (self.auto or self.front_mode == "climb") and self.esc_state != "DISARMED":
            self.stop()
            self.status.set("Motor OFF during an automatic sequence: both ESCs disarmed.")
            return
        self.thrust_vars[index].set(0)
        self._thrust_changed("rear" if index == 0 else "front")
        if not self.link or self.link.closed or self.esc_state == "DISARMED":
            return
        try:
            if self.free:
                self._send_free()
            elif self.tracking:
                self.link.set_wall_thrust(*self._thrust_pcts()[1])
            self.status.set(f"{'Rear' if index == 0 else 'Front'} motor set to 0 N; other motor unchanged.")
        except (HardwareError, ValueError) as error:
            self.stop()
            self.status.set(f"ABORT: {error}. ESCs disarmed.")

    def free_arm(self):
        """Arm both ESCs without a tracking mode; servos stay where the pulse sliders put them."""
        try:
            if self.tracking or self.free or self.esc_state != "DISARMED":
                raise HardwareError("Press STOP first")
            if not self.link or self.link.closed:
                raise HardwareError("Connect first")
            if any(v.get() > .01 for v in self.thrust_vars):
                raise HardwareError("Set both thrust sliders to zero before arming")
            self.link.assert_safe()
            if not messagebox.askyesno("Arm motors (no mode)", "This arms BOTH ESCs with no tracking mode. "
                    "The servo sliders stay live, so you can change the angles while armed. Is the robot restrained, props guarded, "
                    "everyone clear, and an independent power cutoff ready?"):
                return
            if self._jog_job is not None:
                self.root.after_cancel(self._jog_job)
                self._jog_job = None
            self.link.arm_escs()
            self.free = True
            self.esc_state = "ARMING"
            self.arm_until = time.monotonic() + 3.0
            for button in (self.flip_button, self.p_button,
                           self.softfall_button, self.softfall_dry_button, self.climb_button,
                           self.both_button, self.backout_button, self.imu_zero_button,
                           self.arm_button, self.free_arm_button):
                button.configure(state="disabled")
            self.status.set("Arm (no mode): both ESCs held at 1000 µs for 3 seconds…")
        except (HardwareError, ValueError) as error:
            self.status.set(str(error))

    def stop(self):
        self._climb_reset()
        self.tracking = False
        self.free = False
        was_p, log_path = (self.auto in ("p", "softfall", *DRY_AUTOS) or self.front_mode == "climb"), self.p_log_path
        self.auto = None
        self._close_p_log()
        self.p_log_path = None
        self.front_mode = None
        self.esc_state = "DISARMED"
        if self.link and not self.link.closed:
            try: self.link.send_stop()
            except HardwareError: pass
        for var, slider, label in zip(self.thrust_vars, self.thrust_sliders, self.thrust_texts):
            slider.configure(state="disabled")
            var.set(0)
            label.set("0.00 N / 1000 µs")
        for slider in self.pulse_sliders:
            slider.configure(state="normal" if self.link and not self.link.closed else "disabled")
        available = "normal" if self.link and not self.link.closed else "disabled"
        self.flip_button.configure(state=available)
        self.p_button.configure(state=available)
        self.softfall_button.configure(state=available)
        self.climb_button.configure(state=available)
        self.softfall_dry_button.configure(state=available)
        self.both_button.configure(state=available)
        self.backout_button.configure(state=available)
        self.free_arm_button.configure(state=available)
        self.imu_zero_button.configure(state=available)
        self.arm_button.configure(state="disabled")
        self.front_target_text.set("Servo targets: —")
        if not self.closed:
            note = f" Log: {log_path.name}" if was_p and log_path else ""
            self.status.set(f"Stopped. Both ESCs disarmed; servo positions held.{note}")

    def _tick(self):
        if self.closed:
            return
        if self.link and self.link.closed:
            self.stop()
            self.link.disconnect()
            self.link = None
            self.connect_button.configure(state="normal")
            self.flip_button.configure(state="disabled")
            self.p_button.configure(state="disabled")
            self.softfall_button.configure(state="disabled")
            self.climb_button.configure(state="disabled")
            self.softfall_dry_button.configure(state="disabled")
            self.both_button.configure(state="disabled")
            self.backout_button.configure(state="disabled")
            self.free_arm_button.configure(state="disabled")
            self.imu_zero_button.configure(state="disabled")
            for slider in self.pulse_sliders: slider.configure(state="disabled")
            self.status.set("Connection dropped. Click Connect to reconnect; ESCs remain disarmed.")
        while True:
            try: kind, payload = self.events.get_nowait()
            except queue.Empty: break
            if kind == "error":
                self.status.set(f"Connection failed: {payload}")
                self.connect_button.configure(state="normal")
            else:
                self.link = payload
                self._setting = True
                for i, (zero, direction) in enumerate(zip(payload.zeros, (1, -1))):
                    pulse = 1500 + (zero + direction * payload.latest["gimbal_deg"][i]) / .150
                    self.pulse_vars[i].set(max(500, min(2500, pulse)))
                    self.pulse_texts[i].set(f"{self.pulse_vars[i].get():.0f} µs")
                    self.pulse_sliders[i].configure(state="normal")
                self._setting = False
                self.flip_button.configure(state="normal")
                self.p_button.configure(state="normal")
                self.softfall_button.configure(state="normal")
                self.climb_button.configure(state="normal")
                self.softfall_dry_button.configure(state="normal")
                self.both_button.configure(state="normal")
                self.backout_button.configure(state="normal")
                self.free_arm_button.configure(state="normal")
                self.imu_zero_button.configure(state="normal")
                self.status.set("Connected. Motors off. Save up-facing zeros, then click Flip-up or Both toward wall.")
        self._show_wheel_zeros()
        if self.link and not self.link.closed:
            sample = self.link.latest
            if sample:
                raw_pitch = float(sample["pitch_deg"])
                try:
                    self.angle = self.imu_zero.angle(raw_pitch)
                    self.imu_text.set(f"IMU angle: {self.angle:.1f}°   (raw {raw_pitch:.1f}°)")
                    if self.tracking and self.front_mode == "climb":   # on the wall counts as 90° everywhere
                        self.imu_text.set(f"On the wall: counted as 90°   (IMU reads {self.angle:.1f}°)")
                        self.angle = 90.0
                except ValueError as error:
                    self.angle = float("nan")
                    self.imu_text.set("IMU angle: invalid")
                    if self.tracking:
                        self.stop()
                        self.status.set(f"ABORT: {error}")
                if self.tracking and ANGLE_MIN_DEG <= self.angle <= ANGLE_MAX_DEG:
                    try:
                        mode = self._mode_code()
                        rear_us, front_us = self.zeros.track_pulses(
                            self.angle, mode, self.climb_target[1] if mode == "climb" else 0.0)
                        limit_note = ""
                        if mode == "backout":
                            theta = min(90.0, max(0.0, self.angle))
                            requested = backout_rear_target_pulse(
                                self.zeros.rear_zero_us, self.zeros.rear_wall_us, theta)
                            power_state = {"DISARMED": "Motors off", "ARMING": "ESCs arming at minimum pulse",
                                           "ACTIVE": "Manual thrust sliders active"}[self.esc_state]
                            if requested > 2500:
                                limit_note = f" (PWM LIMIT; requested {requested:.0f} µs)"
                                self.status.set(f"Wall backout: rear target beyond 2500 µs limit. {power_state}.")
                            else:
                                self.status.set(f"Wall backout: rear goes from up + 180° at 90° to 2400 µs at 0°; front follows wall. {power_state}.")
                        self.front_target_text.set(
                            f"Servo targets: rear {rear_us:.0f} µs{limit_note}, front {front_us:.0f} µs")
                        self._setting = True
                        self.pulse_vars[0].set(rear_us)
                        self.pulse_vars[1].set(front_us)
                        self.pulse_texts[0].set(f"{rear_us:.0f} µs")
                        self.pulse_texts[1].set(f"{front_us:.0f} µs")
                        self._setting = False
                    except ValueError as error:
                        self.stop()
                        self.status.set(f"ABORT: {error}")
            if self.tracking:
                try:
                    self.link.assert_telemetry()
                    laptop_age_s = time.monotonic() - self.link.last_rx
                    if laptop_age_s > .2:
                        raise HardwareError(f"Laptop telemetry delayed {laptop_age_s*1000:.0f} ms")
                    if self.esc_state != "DISARMED" and not self.link.latest["armed"]:
                        raise HardwareError("Teensy ESC arm lost")
                    self.zeros.track_pulses(self.angle, self._mode_code())
                    self.link.wall_heartbeat()
                    if self.esc_state == "ARMING" and time.monotonic() >= self.arm_until:
                        self.esc_state = "ACTIVE"
                        if self.auto:
                            self.auto_start = self.softfall_sent_s = time.monotonic()
                            if self.auto == "p":
                                self._p_start_on_pi()
                            elif self.auto == "softfall":
                                self._softfall_start_on_pi()
                        elif self.front_mode == "climb":
                            self.auto_start = self.climb_tick_s = time.monotonic()
                            self._climb_start_log()
                        else:
                            for slider in self.thrust_sliders: slider.configure(state="normal")
                            self.status.set("Pi tracking wall; manual thrust sliders active. STOP disarms both ESCs.")
                    if self.flipdown:
                        self._flipdown_step()
                    if self.auto == "p" and self.climb_handover:
                        if self.link.climb_confirmed:
                            self._climb_take_over()
                        elif self.link.climb_refused or time.monotonic() - self.climb_handover_s > 1.0:
                            reason = self.link.climb_refused or "the Pi did not answer; flip-up is still holding"
                            if self.link.climb_refused:
                                self.climb_handover = False     # no answer: keep waiting, never send a second request
                            self.climb_message = (f"Not switched: {reason}", time.monotonic() + 2.5)
                    if self.auto == "p" and self.esc_state == "ACTIVE":
                        self._p_control()
                        if time.monotonic() < self.climb_message[1]:
                            self.status.set(self.climb_message[0])
                        elif self.angle >= CLIMB_MIN_CHASSIS_DEG:
                            self.status.set(f"On the wall at {self.angle:.0f}°, flip-up holding. Press HOLD (H) to switch to "
                                            "wall climb. STOP or Esc to disarm.")
                    elif ((self.auto == "softfall" and self.esc_state == "ACTIVE")
                          or self.auto == "softfall_dry"):
                        self._softfall_control()
                    elif self.front_mode == "climb" and self.esc_state == "ACTIVE":
                        self._climb_control()
                    pi_owns_thrust = (self.auto and self.esc_state == "ACTIVE") or self.auto in DRY_AUTOS
                    if not pi_owns_thrust:  # Pi owns thrust in automatic modes
                        thrusts = [v.get() if self.esc_state == "ACTIVE" else 0.0 for v in self.thrust_vars]
                        esc_us = [curve.pulse_for_manual_bench_thrust(float(value)) for curve, value in
                                  zip((self.curves.rear, self.curves.front), thrusts)]
                        self.link.set_wall_thrust(*[(pulse - 1000) / 10 for pulse in esc_us])
                except (HardwareError, ValueError) as error:
                    self.stop()
                    if "soft fall finished" in f"{error} {self.link.wall_tracking_error if self.link else str()}":
                        self.status.set(f"Soft fall finished at {SOFTFALL_OFF_DEG:g}°. Both motors off.")
                    else:
                        self.status.set(f"ABORT: {error}. ESCs disarmed; no automatic restart.")
            if self.free:
                try:
                    self.link.assert_telemetry()
                    laptop_age_s = time.monotonic() - self.link.last_rx
                    if laptop_age_s > .2:
                        raise HardwareError(f"Laptop telemetry delayed {laptop_age_s*1000:.0f} ms")
                    if not self.link.latest["armed"]:
                        raise HardwareError("Teensy ESC arm lost")
                    if self.esc_state == "ARMING" and time.monotonic() >= self.arm_until:
                        self.esc_state = "ACTIVE"
                        for slider in self.thrust_sliders: slider.configure(state="normal")
                        self.status.set("Armed (no mode): servo and thrust sliders live. "
                                        "Rear/Front OFF zero one motor; STOP or Esc disarms both.")
                    self._send_free()
                except (HardwareError, ValueError) as error:
                    self.stop()
                    self.status.set(f"ABORT: {error}. ESCs disarmed; no automatic restart.")
        self.root.after(50, self._tick)

    def close(self):
        self.closed = True
        self.stop()
        if self.link: self.link.disconnect()
        self.root.destroy()


def main():
    root = tk.Tk()
    WallPanel(root)
    root.mainloop()
