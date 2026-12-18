"""
Rig Control: laptop app for the test rig.

Control the props and gimbals, see live graphs, and save runs to CSV.
There's no RPM sensor: RPM, thrust and amps are estimated from throttle
using T-Motor's test table below.
Needs test_rig.ino on the Teensy 4.0.

Connect two ways (pick in the Port list):
    USB             the Teensy's USB port (COMx).
    Wi-Fi: Pi ...   through the Raspberry Pi on the car (pi_bridge/pi_bridge.py
                    must be running on it). The Pi joins OLIN-DEVICES; Olin
                    blocks ".local" names there, so PI_HOST below is its IP
                    (the Pi writes its current IP to wallstreet/LAST_IP.txt
                    on the SD card). If that Wi-Fi isn't there, after 2 min
                    the Pi makes its own network "WallStreetCar": join it
                    and set PI_HOST = "10.42.0.1".

Install once:
    pip install pyserial matplotlib numpy

Run:
    python rig_control.py

Keyboard controls (click on the app window first so it gets your key presses):

    Space or Esc    STOP. Props turn off right away and throttle goes to 0.
                    Use this any time something looks wrong.

    A               Arm the props. Until you arm, the props won't spin no matter
                    what the throttle says. Only works when throttle is at 0,
                    so the props can't jump to speed the moment you arm.

    Up / Down       Hold to raise or lower power smoothly (both props
                    together; if they differ, the gap stays). Speed per mode
                    is in MODES below. Hold Shift too for slow, fine control.
                    Max is MAX_THROTTLE_PCT below.

    Left / Right    Hold to move both gimbals' outer axis smoothly, TILT_RATE
                    degrees per second. Hold Shift too for slow, fine control.
                    If the gimbals are at different angles, both move by the
                    same amount (the gap between them stays).

    I               Zero the IMU here (hold the car still 1 s).

    L               Center both gimbals at their saved zeros.

    R               Start recording to a CSV file in the logs folder.
                    Press R again to stop and save.

The sliders in the window do the same thing as the arrow keys.

Power modes (pick one above the power slider):
    ESC us      The ESC pulse width, like RCBenchmark's "ESC" control.
                1000 us = off, 2000 us = full. Exact, no estimating.
    Throttle %  Same thing as a percent: 1000 us = 0 %, 2000 us = 100 %.
    Amps        Amps per motor. The app works out the throttle from
                MOTOR_CURVE. No current sensor, so this is an estimate.
    Put your own RCBenchmark numbers in MOTOR_CURVE to match your motors.

Props and the two directly driven gimbals each have three sliders.
    "Both ..." sets both to the same value.
    "Prop 1" / "Prop 2" or "Gimbal 1" / "Gimbal 2" set just that one.
    Same angle = both props tilt the same way. The Teensy flips gimbal 2
    for you, since it's mounted on the other side of the car.
    Rear gimbal is on Teensy pin 1 and front gimbal is on pin 0. No inner-axis or
    steering servos are connected in this build.
To go to an exact value, type it in the box next to the slider and press
Enter (or Set). The Teensy glides there smoothly; it never jumps.

Sequence box (under the sliders):
    One step per line, held for its seconds, then the next step:
        seconds, outer, 0, prop                         (both the same)
        seconds, outer1, outer2, 0, 0, prop1, prop2      (each its own)
    Inner-axis fields are required by the protocol but have no output here.
    Commas or spaces; "#" starts a comment; a header row is skipped.
    Prop numbers are in the unit picked above the power sliders (us, %, A or
    rpm), checked when you press Play. Import file... loads a .csv / .txt.
    Press ARM first if any step spins the props, then Play. The Teensy glides
    between steps (it never jumps). STOP / Space / the sequence Stop button
    end it; at the end the props go to 0 and the gimbals stay put.
    "record while playing" starts a CSV for the run; its seq_step column says
    which step each row was in (0 = no sequence).

Recording (R / Start recording): every telemetry row (~20 per second) with
the Teensy's timestamp, servo angles, throttle and estimates, and IMU
pitch_deg / roll_deg / yaw_deg.

IMU (big readout at the top, also on the angle graph):
    Zero here     pitch/roll/yaw become 0 where the car sits now (hold still
                  1 s). Pitch/roll reference is saved on the Teensy; yaw is
                  relative to this session and resets after power cycling.
    True zero     forget "Zero here": pitch/roll measured from real level
                  (gravity). Right only if the IMU board is mounted flat.

Graphs always run live (last PLOT_SECONDS). Data is only saved to CSV
while recording (R or "Start recording").

Gimbal zero (each gimbal set on its own):
    "Save current servo positions as zero (both)" captures the currently
    commanded positions without moving the servos and saves them on the Teensy.
    In the "Gimbal zero" box, type an angle for gimbal 1 or 2 and press Set
    (or Enter). The gimbal moves there, and that spot becomes its new 0.
    -/+ nudge it by ZERO_STEP. The Teensy saves the zeros, so they stay
    after unplugging. The tilt slider and keys still move both gimbals
    together, measured from each one's zero.
    Angles here are degrees from the servo's middle (1500 us).
    Keys like A and Space don't fire while you're typing in these boxes
    (Esc still STOPs).
"""

import csv
import math
import os
import queue
import socket
import threading
import time
import tkinter as tk
from collections import deque
from tkinter import messagebox, ttk

import matplotlib
matplotlib.use("TkAgg")
import numpy as np
import serial
import serial.tools.list_ports
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure

# Settings 

BAUD = 115200
PI_HOST = "192.168.34.135"         # Pi address shown in the dashboard
PI_TUNNEL_HOST = "127.0.0.1"        # localhost end of the SSH tunnel
PI_PORT = 8765                     # same as TCP_PORT in pi_bridge.py
WIFI_CHOICE = ("Pi via SSH tunnel" if os.environ.get("WALLSTREET_TRANSPORT") == "pi_ssh"
               else "Wi-Fi: Pi (address in the Pi IP box)")
SEND_EVERY_MS = 20                 # how often to send commands
MAX_THROTTLE_PCT = 100             # ESC pulse command range: 1000-2000 us
GIMBAL_LIMIT_DEG = 150             # max tilt (servo does 300 deg total = +-150)
AXIS2_LIMIT_DEG = 150              # max 2nd-axis angle (match test_rig.ino)
PLOT_SECONDS = 30                  # seconds shown on the graphs
PLOT_EVERY_MS = 400                # graph redraw (slower = smoother controls)
LOG_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "logs")

# Motor: T-Motor V3115 900KV
# Numbers from T-Motor's test (10.5" prop, 6S battery), for one motor.
# Swap in your own numbers once you measure.
MOTOR_TEST_VOLTS = 22.2
MOTOR_CURVE = [
    # thr   RPM    thrust_g  amps
    (0,       0,      0,     0.0),
    (10,   1715,     55,     0.24),
    (20,   3428,    254,     1.27),
    (30,   5048,    593,     3.69),
    (40,   6509,   1009,     7.91),
    (50,   7815,   1475,    13.69),
    (60,   8932,   1942,    21.28),
    (70,   9957,   2427,    30.46),
    (80,  10778,   2853,    41.19),
    (90,  11398,   3216,    52.47),
    (100, 11873,   3496,    64.37),
]

# battery voltage (6S = 22.2, 4S = 14.8)
BATTERY_VOLTS = 22.2

# How fast the arrow keys move things while held (Shift = slow)
THROTTLE_RATE = 15                 # % per second
THROTTLE_RATE_SLOW = 3
TILT_RATE = 40                     # degrees per second
TILT_RATE_SLOW = 8
STEER_LIMIT_DEG = 45               # max steering each way (match test_rig.ino)
STEER_RATE = 60                    # degrees per second (Q / E keys)
STEER_RATE_SLOW = 12
KEY_TICK_MS = 15
ZERO_STEP = 0.5                    # -/+ buttons in the zero box (deg)
ZERO_NAMES = ["G1 outer", "G2 outer", "Steer 1", "Steer 2",    # z 1..6 on the Teensy
              "G1 inner", "G2 inner"]


_THR, _RPM, _THRUST, _AMPS = (np.array(col, dtype=float) for col in zip(*MOTOR_CURVE))
_V_SCALE = BATTERY_VOLTS / MOTOR_TEST_VOLTS


def estimate_rpm(throttle_pct):
    return float(np.interp(throttle_pct, _THR, _RPM)) * _V_SCALE


def estimate_thrust_g(throttle_pct):
    return float(np.interp(throttle_pct, _THR, _THRUST)) * _V_SCALE ** 2


def estimate_amps(throttle_pct):
    return float(np.interp(throttle_pct, _THR, _AMPS)) * _V_SCALE ** 2


def throttle_for_amps(amps):
    """Throttle % that should draw this many amps per motor (from MOTOR_CURVE)."""
    return float(np.interp(amps / _V_SCALE ** 2, _AMPS, _THR))


def throttle_for_rpm(rpm):
    """Throttle % that should spin the prop at this RPM (from MOTOR_CURVE, no sensor)."""
    return float(np.interp(rpm / _V_SCALE, _RPM, _THR))


MAX_AMPS = round(estimate_amps(MAX_THROTTLE_PCT), 1)   # amps at the throttle cap

# ESC pulse: 1000 us = 0 %, 2000 us = 100 % (same as test_rig.ino)
ESC_MIN_US, ESC_MAX_US = 1000, 2000


def pct_to_us(pct):
    return ESC_MIN_US + pct * (ESC_MAX_US - ESC_MIN_US) / 100.0


def us_to_pct(us):
    return (us - ESC_MIN_US) * 100.0 / (ESC_MAX_US - ESC_MIN_US)


# Power slider modes:
#   name: (title, unit, min, max, key speed per s, slow key speed, to throttle %, from throttle %)
MODES = {
    "us":       ("ESC pulse", "us", ESC_MIN_US, round(pct_to_us(MAX_THROTTLE_PCT)), 150, 30,
                 us_to_pct, pct_to_us),
    "throttle": ("Throttle", "%", 0, MAX_THROTTLE_PCT, 15, 3,
                 lambda v: v, lambda t: t),
    "amps":     ("Amps per motor", "A", 0, MAX_AMPS, 2, 0.4,
                 throttle_for_amps, estimate_amps),
    "rpm":      ("Prop speed (est.)", "rpm", 0, round(estimate_rpm(MAX_THROTTLE_PCT)), 1500, 300,
                 throttle_for_rpm, estimate_rpm),
}

SEQ_EXAMPLE = (
    "# one step per line. 4 numbers = both the same:\n"
    "#   seconds, outer, 0, prop\n"
    "# or 7 numbers = each one on its own:\n"
    "#   seconds, outer1, outer2, 0, 0, prop1, prop2\n"
    "# inner-axis fields are unused in this two-servo build\n"
    "# prop is in the unit picked above (us / % / A / rpm)\n"
    "2, 0, 0, 1000\n"
    "3, 20, 0, 1150\n"
    "3, 20, 10, 0, 0, 1200, 1150\n"
    "2, 0, 0, 1000\n")


# USB connection


class Link:
    """Talks to the Teensy."""

    def __init__(self, port):
        self.ser = serial.Serial(port, BAUD, timeout=0.1)
        self.lines = queue.Queue()
        self.running = True
        threading.Thread(target=self._reader, daemon=True).start()

    def _reader(self):
        while self.running:
            try:
                raw = self.ser.readline()
            except (serial.SerialException, OSError, TypeError):
                self.lines.put(None)       # connection lost
                return
            if raw:
                self.lines.put(raw.decode("ascii", errors="replace").strip())

    def send(self, text):
        try:
            self.ser.write((text + "\n").encode("ascii"))
            return True
        except (serial.SerialException, OSError):
            return False

    def close(self):
        self.running = False
        try:
            self.ser.close()
        except Exception:
            pass


class NetLink:
    """Talks to the Teensy over Wi-Fi, through pi_bridge.py on the Pi."""

    def __init__(self, host, port):
        self.sock = socket.create_connection((host, port), timeout=3)
        self.sock.settimeout(None)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.lines = queue.Queue()
        self.running = True
        threading.Thread(target=self._reader, daemon=True).start()

    def _reader(self):
        buf = b""
        while self.running:
            try:
                data = self.sock.recv(4096)
            except OSError:
                data = b""
            if not data:
                if self.running:
                    self.lines.put(None)   # connection lost
                return
            buf += data
            *done, buf = buf.split(b"\n")
            for raw in done:
                self.lines.put(raw.decode("ascii", errors="replace").strip())

    def send(self, text):
        try:
            self.sock.sendall((text + "\n").encode("ascii"))
            return True
        except OSError:
            return False

    def close(self):
        self.running = False
        try:
            self.sock.close()
        except Exception:
            pass


# App

FIELDS = ["time_s", "gimbal1_deg", "gimbal2_deg", "axis2_1_deg", "axis2_2_deg",
          "steer_deg", "throttle1_pct", "throttle2_pct",
          "esc1_us", "esc2_us", "armed",
          "rpm1_est", "rpm2_est",
          "thrust1_g_est", "thrust2_g_est", "amps1_est", "amps2_est",
          "pitch_deg", "roll_deg", "yaw_deg",
          "accel_x_g", "accel_y_g", "accel_z_g", "seq_step"]


class App:
    def __init__(self, root):
        self.root = root
        root.title("Rig Control")
        self.link = None
        self.armed = False
        self.t0_ms = None
        self.history = deque()             # graph data (last PLOT_SECONDS)
        self.latest = None                 # newest data, for the status panel
        self.rec_file = None
        self.rec_writer = None
        self.rec_rows = []                 # recorded data
        self.rec_start = None
        self.cmd_tilt = 0.0
        self.cmd_throttle = 0.0
        self.seq = None                    # playing sequence: list of steps (see parse_sequence)
        self.seq_step = 0                  # 1-based step now playing (0 = none), saved in the CSV
        self.seq_step_end = 0.0            # when the step now playing ends (time.monotonic)
        self.seq_started_rec = False

        self._build_ui()
        self.refresh_ports()
        self._bind_keys()
        root.protocol("WM_DELETE_WINDOW", self.on_close)

        if os.environ.get("WALLSTREET_TRANSPORT") == "pi_ssh":
            self.port_var.set(WIFI_CHOICE)
            if os.environ.get("WALLSTREET_AUTOCONNECT", "1") != "0":
                root.after(100, self.toggle_connect)
        elif getattr(self, "teensy_usb_port", None):
            root.after(100, self.toggle_connect)

        self.root.after(SEND_EVERY_MS, self.tick_control)
        self.root.after(20, self.tick_read)
        self.plot_dirty = True
        self.layout_dirty = True
        self.root.after(PLOT_EVERY_MS, self.tick_plot)

    # Window

    def _build_ui(self):
        top = ttk.Frame(self.root, padding=6)
        top.pack(fill="x")
        ttk.Label(top, text="Port").pack(side="left")
        self.port_var = tk.StringVar()
        self.port_box = ttk.Combobox(top, textvariable=self.port_var, width=28, state="readonly")
        self.port_box.pack(side="left", padx=4)
        ttk.Button(top, text="Refresh", command=self.refresh_ports).pack(side="left")
        ssh_mode = os.environ.get("WALLSTREET_TRANSPORT") == "pi_ssh"
        ttk.Label(top, text="Pi IP (SSH)" if ssh_mode else "Pi IP").pack(side="left", padx=(8, 0))
        self.pi_host_var = tk.StringVar(value=PI_HOST)   # used when the Wi-Fi port is picked
        ttk.Entry(top, textvariable=self.pi_host_var, width=15,
                  state="readonly" if ssh_mode else "normal").pack(side="left", padx=4)
        self.connect_btn = ttk.Button(top, text="Connect", command=self.toggle_connect)
        self.connect_btn.pack(side="left", padx=4)

        ttk.Label(self.root, text="Direct servo outputs: rear gimbal = Teensy pin 1, front gimbal = pin 0. Inner axis and steering are not connected.",
                  padding=(6, 2)).pack(anchor="w")

        self.stop_btn = tk.Button(top, text="STOP  (Space)", bg="#c62828", fg="white",
                                  font=("Segoe UI", 11, "bold"), command=self.stop, width=14)
        self.stop_btn.pack(side="right", padx=4)
        self.arm_btn = tk.Button(top, text="ARM", font=("Segoe UI", 11, "bold"), command=self.arm, width=8)
        self.arm_btn.pack(side="right", padx=4)
        self.rec_btn = ttk.Button(top, text="Start recording", command=self.toggle_record)
        self.rec_btn.pack(side="right", padx=4)

        # IMU readout, big, right under the top bar
        imu_bar = ttk.Frame(self.root, padding=(6, 0, 6, 4))
        imu_bar.pack(fill="x")
        ttk.Label(imu_bar, text="IMU", font=("Segoe UI", 12, "bold")).pack(side="left", padx=(0, 10))
        self.pitch_lbl = tk.Label(imu_bar, text="pitch   --", font=("Consolas", 20, "bold"), fg="#1565c0", width=15, anchor="w")
        self.pitch_lbl.pack(side="left")
        self.roll_lbl = tk.Label(imu_bar, text="roll   --", font=("Consolas", 20, "bold"), fg="#2e7d32", width=15, anchor="w")
        self.roll_lbl.pack(side="left", padx=(10, 0))
        self.yaw_lbl = ttk.Label(imu_bar, text="yaw --", font=("Consolas", 11))
        self.yaw_lbl.pack(side="left", padx=(10, 0))
        ttk.Button(imu_bar, text="Save IMU zero here  (I)", command=self.zero_imu).pack(side="left", padx=(16, 4))
        ttk.Button(imu_bar, text="True zero (real level)", command=self.true_zero_imu).pack(side="left", padx=4)

        accel_bar = ttk.Frame(self.root, padding=(6, 0, 6, 4))
        accel_bar.pack(fill="x")
        self.accel_lbl = ttk.Label(accel_bar, text="Acceleration: X --  Y --  Z -- g", font=("Consolas", 12))
        self.accel_lbl.pack(side="left")

        body = ttk.Frame(self.root, padding=6)
        body.pack(fill="both", expand=True)

        sliders = ttk.Frame(body)
        sliders.pack(side="left", fill="y", padx=(0, 10))
        controls = ttk.Frame(body, width=260)
        controls.pack(side="left", fill="y", padx=(0, 8))

        # Props. Slider values are in the picked mode's units (us, %, A).
        pbox = ttk.LabelFrame(sliders, text="Props", padding=4)
        pbox.pack(anchor="w", fill="x", pady=(0, 6))
        mode_row = ttk.Frame(pbox)
        mode_row.pack(anchor="w")
        self.mode_var = tk.StringVar(value="us")
        self.prev_mode = "us"
        for value, text in (("us", "ESC us"), ("throttle", "Throttle %"), ("amps", "Amps"), ("rpm", "RPM")):
            ttk.Radiobutton(mode_row, text=text, value=value, variable=self.mode_var,
                            command=self.change_mode).pack(side="left", padx=(0, 8))
        self.power_title = ttk.Label(pbox)
        self.power_title.pack(anchor="w")
        self.throttle_var = tk.DoubleVar(value=self.power_min())        # "both props" slider
        self.p_vars = [tk.DoubleVar(value=self.power_min()), tk.DoubleVar(value=self.power_min())]
        self.power_scales = []
        self.throttle_entry_var, self.p_entry_vars = self._slider_group(
            pbox, ["Both props", "Prop 1", "Prop 2"], self.throttle_var, self.p_vars,
            self.power_min(), self.power_max(), self.set_power_both,
            self.set_throttle_from_box, self.set_prop_from_box, self.power_scales)
        self.throttle_lbl = ttk.Label(pbox, text="0 %", font=("Consolas", 8))
        self.throttle_lbl.pack(anchor="w")
        self._update_power_title()

        # Outer axis (main gimbal servos). "Both" sets both gimbals; Gimbal 1 / 2 set just one.
        obox = ttk.LabelFrame(sliders, text="Outer axis (deg)   keys: Left / Right", padding=4)
        obox.pack(anchor="w", fill="x", pady=(0, 6))
        self.tilt_var = tk.DoubleVar(value=0)
        self.g_vars = [tk.DoubleVar(value=0), tk.DoubleVar(value=0)]
        self.tilt_entry_var, self.g_entry_vars = self._slider_group(
            obox, ["Both gimbals", "Gimbal 1", "Gimbal 2"], self.tilt_var, self.g_vars,
            -GIMBAL_LIMIT_DEG, GIMBAL_LIMIT_DEG, self.set_both,
            self.set_tilt_from_box, self.set_one_from_box)
        self.tilt_lbl = ttk.Label(obox, text="0 deg", font=("Consolas", 8))
        self.tilt_lbl.pack(anchor="w")

        # Keep protocol fields at zero; this build has no inner-axis servos.
        self.axis2_var = tk.DoubleVar(value=0)
        self.a2_vars = [tk.DoubleVar(value=0), tk.DoubleVar(value=0)]
        self.axis2_entry_var = tk.StringVar()
        self.a2_entry_vars = [tk.StringVar(), tk.StringVar()]
        ttk.Button(sliders, text="Center gimbals   L",
                   command=self.level_gimbals).pack(anchor="w", pady=(0, 6))

        # Sequence: steps of (seconds, angles, prop) played in order
        sbox = ttk.LabelFrame(sliders, text="Sequence", padding=4)
        sbox.pack(anchor="w", fill="both", expand=True)
        self.seq_text = tk.Text(sbox, width=44, height=8, font=("Consolas", 8), undo=True)
        self.seq_text.pack(anchor="w", fill="both", expand=True)
        self.seq_text.insert("1.0", SEQ_EXAMPLE)
        srow = ttk.Frame(sbox)
        srow.pack(anchor="w", pady=(4, 0))
        ttk.Button(srow, text="Import file...", command=self.import_sequence).pack(side="left")
        self.play_btn = ttk.Button(srow, text="Play", command=self.play_sequence)
        self.play_btn.pack(side="left", padx=4)
        ttk.Button(srow, text="Stop", command=lambda: self.end_sequence("stopped")).pack(side="left")
        self.seq_rec_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(srow, text="record while playing", variable=self.seq_rec_var).pack(side="left", padx=(6, 0))
        self.seq_lbl = ttk.Label(sbox, text="", font=("Consolas", 8))
        self.seq_lbl.pack(anchor="w")

        # Keep steering protocol field at zero; no steering servos are connected.
        self.steer_var = tk.DoubleVar(value=0)
        self.steer_entry_var = tk.StringVar()

        zbox = ttk.LabelFrame(controls, text="Zero (deg from servo middle)", padding=4)
        zbox.pack(anchor="w", fill="x", pady=(0, 10))
        ttk.Button(zbox, text="Save current servo positions as zero (both)",
                   command=self.save_servo_zeros_here).pack(anchor="w", pady=(0, 5))
        self.zero_vars = []
        for i, name in enumerate(ZERO_NAMES):
            var = tk.StringVar(value="?")
            self.zero_vars.append(var)
            if i >= 2:
                continue  # only the two direct gimbal servos have outputs
            row = ttk.Frame(zbox)
            row.pack(anchor="w", pady=1)
            ttk.Label(row, text=name, width=8).pack(side="left")
            ent = ttk.Entry(row, textvariable=var, width=7)
            ent.pack(side="left", padx=2)
            ent.bind("<Return>", lambda e, n=i: self.set_zero(n))
            ttk.Button(row, text="-", width=2, command=lambda n=i: self.set_zero(n, -ZERO_STEP)).pack(side="left")
            ttk.Button(row, text="+", width=2, command=lambda n=i: self.set_zero(n, +ZERO_STEP)).pack(side="left")
            ttk.Button(row, text="Set", width=4, command=lambda n=i: self.set_zero(n)).pack(side="left", padx=2)

        ttk.Label(controls, font=("Consolas", 8), justify="left", text=(
            "Keys (click this window first), Shift = slow\n"
            " Space/Esc STOP   A arm    R record\n"
            " Up/Down props    Left/Right gimbals\n"
            " L center gimbals   I zero IMU")).pack(anchor="w")

        ttk.Separator(controls).pack(fill="x", pady=6)
        brow = ttk.Frame(controls)
        brow.pack(anchor="w", pady=(0, 4))
        ttk.Button(brow, text="I2C check", command=self.check_i2c).pack(side="left", padx=(0, 6))
        ttk.Button(brow, text="Shut down Pi", command=self.shutdown_pi).pack(side="left")
        self.status_lbl = ttk.Label(controls, text="", justify="left", font=("Consolas", 10))
        self.status_lbl.pack(anchor="w")

        ttk.Separator(controls).pack(fill="x", pady=8)
        ttk.Label(controls, text="Messages").pack(anchor="w")
        self.log_box = tk.Text(controls, width=34, height=7, font=("Consolas", 9), state="disabled")
        self.log_box.pack(anchor="w", fill="y", expand=True)

        self.fig = Figure(figsize=(5.5, 6), dpi=90)
        self.ax_angle = self.fig.add_subplot(3, 1, 1)
        self.ax_rpm = self.fig.add_subplot(3, 1, 2, sharex=self.ax_angle)
        self.ax_xy = self.fig.add_subplot(3, 1, 3)

        self.ax_angle.set_ylabel("angle (deg)")
        self.ax_angle.set_ylim(-GIMBAL_LIMIT_DEG - 5, GIMBAL_LIMIT_DEG + 5)
        self.l_g1, = self.ax_angle.plot([], [], label="outer g1")
        self.l_g2, = self.ax_angle.plot([], [], label="outer g2", linestyle="--")
        self.l_a2, = self.ax_angle.plot([], [], label="inner g1", linestyle="-.")
        self.l_st, = self.ax_angle.plot([], [], label="steering", linestyle=":")
        self.l_pitch, = self.ax_angle.plot([], [], label="IMU pitch", color="#1565c0", linewidth=2)
        self.l_roll, = self.ax_angle.plot([], [], label="IMU roll", color="#2e7d32", linewidth=2)
        self.ax_angle.legend(loc="upper left", fontsize=7, ncol=3)

        self.ax_rpm.set_ylabel("prop RPM (estimated)")
        self.ax_rpm.set_xlabel("time (s)")
        self.l_r1e, = self.ax_rpm.plot([], [], label="prop 1")
        self.l_r2e, = self.ax_rpm.plot([], [], label="prop 2", linestyle="--")
        self.ax_rpm.legend(loc="upper left", fontsize=8)

        self.ax_xy.set_xlabel("prop RPM (estimated)")
        self.ax_xy.set_ylabel("gimbal angle (deg)")
        self.sc1 = self.ax_xy.scatter([], [], s=8, label="gimbal 1 vs prop 1")
        self.sc2 = self.ax_xy.scatter([], [], s=8, marker="x", label="gimbal 2 vs prop 2")
        self.ax_xy.legend(loc="upper left", fontsize=8)

        self.canvas = FigureCanvasTkAgg(self.fig, master=body)
        self.canvas.get_tk_widget().pack(side="left", fill="both", expand=True)
        self.canvas.get_tk_widget().bind("<Configure>", lambda e: self._mark_layout(), add="+")

    def _slider_group(self, parent, names, both_var, one_vars, lo, hi, on_both, both_box, one_box, scales=None):
        """'Both' slider + one slider each for 1 and 2, each with a 'Go to' box. Returns the box vars."""
        both_entry, one_entries = None, []
        grid = ttk.Frame(parent)
        grid.pack(anchor="w")
        for k, name in enumerate(names):
            ttk.Label(grid, text=name, font=("Segoe UI", 9, "bold" if k == 0 else "normal")).grid(
                row=k, column=0, sticky="w", padx=(0, 6), pady=1)
            var = both_var if k == 0 else one_vars[k - 1]
            sc = ttk.Scale(grid, from_=lo, to=hi, variable=var, orient="horizontal", length=170,
                           command=(lambda v: on_both(float(v))) if k == 0 else None)
            sc.grid(row=k, column=1)
            if scales is not None:
                scales.append(sc)
            ent_var = tk.StringVar()
            ent = ttk.Entry(grid, textvariable=ent_var, width=6)
            ent.grid(row=k, column=2, padx=(4, 0))
            act = both_box if k == 0 else (lambda n=k - 1: one_box(n))
            ent.bind("<Return>", lambda e, a=act: a())
            ttk.Button(grid, text="Set", width=4, command=act).grid(row=k, column=3, padx=(2, 0))
            if k == 0:
                both_entry = ent_var
            else:
                one_entries.append(ent_var)
        return both_entry, one_entries

    def _value_box(self, parent, on_set):
        """Small 'type a value' box + Set button under a slider."""
        row = ttk.Frame(parent)
        row.pack(anchor="w", pady=(2, 0))
        ttk.Label(row, text="Go to").pack(side="left")
        var = tk.StringVar()
        ent = ttk.Entry(row, textvariable=var, width=7)
        ent.pack(side="left", padx=4)
        ent.bind("<Return>", lambda e: on_set())
        ttk.Button(row, text="Set", width=4, command=on_set).pack(side="left")
        return var

    def _read_box(self, var, lo, hi, name):
        try:
            v = float(var.get())
        except ValueError:
            messagebox.showwarning("Rig Control", f"{name} must be a number.")
            return None
        v = max(lo, min(hi, v))
        var.set(f"{v:g}")
        self.root.focus_set()              # so the keys work again
        return v

    def set_throttle_from_box(self):
        v = self._read_box(self.throttle_entry_var, self.power_min(), self.power_max(),
                           self.mode()[0])
        if v is not None:
            self.set_power_both(v)

    def set_prop_from_box(self, i):
        v = self._read_box(self.p_entry_vars[i], self.power_min(), self.power_max(), f"Prop {i + 1}")
        if v is not None:
            self.p_vars[i].set(v)

    def set_power_both(self, v):
        """Both props at the same power (slider units)."""
        v = min(self.power_max(), max(self.power_min(), v))
        self.throttle_var.set(v)
        for p in self.p_vars:
            p.set(v)

    # Power modes: ESC us / Throttle % / Amps

    def mode(self, name=None):
        return MODES[name or self.mode_var.get()]

    def power_min(self):
        return self.mode()[2]

    def power_max(self):
        return self.mode()[3]

    def prop_pct(self, i):
        """Throttle % to send for prop i, from its slider (converted from the mode's units)."""
        t = self.mode()[6](self.p_vars[i].get())
        return min(MAX_THROTTLE_PCT, max(0.0, t))

    def change_mode(self):
        # Keep the props at the same speed when switching
        old, new = self.mode(self.prev_mode), self.mode(self.mode_var.get())
        self.prev_mode = self.mode_var.get()
        for sc in self.power_scales:
            sc.configure(from_=self.power_min(), to=self.power_max())
        for var in [self.throttle_var] + self.p_vars:
            v = new[7](old[6](var.get()))
            var.set(round(min(self.power_max(), max(self.power_min(), v)), 2))
        for ev in [self.throttle_entry_var] + self.p_entry_vars:
            ev.set("")
        self._update_power_title()
        self.root.focus_set()

    def _update_power_title(self):
        title, unit, lo, hi = self.mode()[:4]
        self.power_title.configure(text=f"{title} ({lo}-{hi} {unit})   keys: Up / Down")

    def set_tilt_from_box(self):
        v = self._read_box(self.tilt_entry_var, -GIMBAL_LIMIT_DEG, GIMBAL_LIMIT_DEG, "Tilt")
        if v is not None:
            self.set_both(v)

    def set_one_from_box(self, i):
        v = self._read_box(self.g_entry_vars[i], -GIMBAL_LIMIT_DEG, GIMBAL_LIMIT_DEG, f"Gimbal {i + 1} tilt")
        if v is not None:
            self.g_vars[i].set(v)

    def set_steer_from_box(self):
        v = self._read_box(self.steer_entry_var, -STEER_LIMIT_DEG, STEER_LIMIT_DEG, "Steering")
        if v is not None:
            self.steer_var.set(v)

    def set_axis2_from_box(self):
        v = self._read_box(self.axis2_entry_var, -AXIS2_LIMIT_DEG, AXIS2_LIMIT_DEG, "Inner axis")
        if v is not None:
            self.set_axis2_both(v)

    def set_axis2_one_from_box(self, i):
        v = self._read_box(self.a2_entry_vars[i], -AXIS2_LIMIT_DEG, AXIS2_LIMIT_DEG, f"Gimbal {i + 1} inner axis")
        if v is not None:
            self.a2_vars[i].set(v)

    def set_axis2_both(self, v):
        """Both gimbals' inner axis at the same angle."""
        v = min(AXIS2_LIMIT_DEG, max(-AXIS2_LIMIT_DEG, v))
        self.axis2_var.set(v)
        for a in self.a2_vars:
            a.set(v)

    def level_gimbals(self):
        """Both axes of both gimbals back to 0."""
        self.set_both(0)
        self.set_axis2_both(0)

    def set_both(self, v):
        """Put both gimbals at the same angle."""
        v = min(GIMBAL_LIMIT_DEG, max(-GIMBAL_LIMIT_DEG, v))
        self.tilt_var.set(v)
        for g in self.g_vars:
            g.set(v)

    # Keyboard

    def _bind_keys(self):
        keys = {
            "<space>": self.stop,
            "<Escape>": self.stop,
            "<KeyPress-a>": self.arm,
            "<KeyPress-A>": self.arm,
            "<KeyPress-r>": self.toggle_record,
            "<KeyPress-R>": self.toggle_record,
            "<KeyPress-l>": self.level_gimbals,
            "<KeyPress-L>": self.level_gimbals,
            "<KeyPress-i>": self.zero_imu,
            "<KeyPress-I>": self.zero_imu,
        }
        for key, action in keys.items():
            if key == "<Escape>":
                self.root.bind(key, lambda e, act=action: act())
            else:
                self.root.bind(key, lambda e, act=action: None if self.typing(e) else act())

        # Arrow keys: move smoothly while held (see tick_keys)
        self.held = set()
        self.shift = False
        for key in ("Up", "Down", "Left", "Right"):
            for mod in ("", "Shift-"):
                for widget in (self.root, self.port_box):   # port_box: don't let the dropdown grab arrows
                    widget.bind(f"<{mod}KeyPress-{key}>", lambda e, k=key: self._arrow(e, k, True))
                    widget.bind(f"<{mod}KeyRelease-{key}>", lambda e, k=key: self._arrow(e, k, False))
        for key in ("Shift_L", "Shift_R"):
            self.root.bind(f"<KeyPress-{key}>", lambda e: setattr(self, "shift", True))
            self.root.bind(f"<KeyRelease-{key}>", lambda e: setattr(self, "shift", False))
        self.root.bind("<FocusOut>", lambda e: self.held.clear())
        self.port_box.bind("<<ComboboxSelected>>", lambda e: self.root.focus_set())
        self.last_key_tick = time.monotonic()
        self.root.after(KEY_TICK_MS, self.tick_keys)

    def _arrow(self, event, key, down):
        if self.typing(event):
            return None
        self.shift = bool(event.state & 0x0001)
        if down:
            self.held.add(key)
        else:
            self.held.discard(key)
        return "break"

    @staticmethod
    def typing(event):
        return isinstance(event.widget, (tk.Entry, ttk.Entry, tk.Text))

    def tick_keys(self):
        """While an arrow key is held, move throttle/tilt a little every tick."""
        now = time.monotonic()
        dt = min(0.3, now - self.last_key_tick)
        self.last_key_tick = now
        thr = ("Up" in self.held) - ("Down" in self.held)
        tilt = ("Right" in self.held) - ("Left" in self.held)
        if thr:
            rate = self.mode()[5] if self.shift else self.mode()[4]
            step = thr * rate * dt           # move both props by the same amount
            for p in self.p_vars:
                p.set(min(self.power_max(), max(self.power_min(), p.get() + step)))
            self.throttle_var.set(sum(p.get() for p in self.p_vars) / 2)
        if tilt:
            rate = TILT_RATE_SLOW if self.shift else TILT_RATE
            step = tilt * rate * dt          # move both by the same amount
            for g in self.g_vars:
                g.set(min(GIMBAL_LIMIT_DEG, max(-GIMBAL_LIMIT_DEG, g.get() + step)))
            self.tilt_var.set(sum(g.get() for g in self.g_vars) / 2)
        self.root.after(KEY_TICK_MS, self.tick_keys)

    def log(self, text):
        self.log_box.configure(state="normal")
        self.log_box.insert("end", text + "\n")
        self.log_box.see("end")
        self.log_box.configure(state="disabled")

    # Connection

    def refresh_ports(self):
        ports = list(serial.tools.list_ports.comports())
        names = [f"{p.device} - {p.description}" for p in ports]
        self.teensy_usb_port = next((n for p, n in zip(ports, names)
                                     if p.vid == 0x16C0 and p.pid == 0x0483), None)
        self.port_box["values"] = names + [WIFI_CHOICE]
        if not self.port_var.get():
            # Pick the Teensy if we can spot it, else Wi-Fi
            pick = self.teensy_usb_port or next(
                (n for n in names if any(k in n for k in ("Teensy", "USB"))), WIFI_CHOICE)
            self.port_var.set(pick)

    def toggle_connect(self):
        if self.link:
            self.disconnect()
            return
        if not self.port_var.get():
            messagebox.showwarning("Rig Control", "Pick a port first.")
            return
        if self.port_var.get() == WIFI_CHOICE:
            host = (PI_TUNNEL_HOST if os.environ.get("WALLSTREET_TRANSPORT") == "pi_ssh"
                    else self.pi_host_var.get().strip() or PI_HOST)
            port = f"{host}:{PI_PORT}"
            self.log(f"connecting to the Pi at {port}...")
            self.root.update_idletasks()
            try:
                self.link = NetLink(host, PI_PORT)
            except OSError as e:
                hint = ("Check the SSH tunnel and Pi bridge."
                        if os.environ.get("WALLSTREET_TRANSPORT") == "pi_ssh" else
                        "Check the Pi IP box and Wi-Fi connection.")
                messagebox.showerror("Rig Control", f"Couldn't reach the Pi at {port}.\n\n{e}\n\n{hint}")
                return
        else:
            port = self.port_var.get().split(" - ")[0]
            try:
                self.link = Link(port)
            except serial.SerialException as e:
                messagebox.showerror("Rig Control", f"Couldn't open {port}.\n\n{e}\n\n"
                                     "Is the Serial Monitor (or another app) still using it?")
                return
        self.t0_ms = None
        self.history.clear()
        self.connect_btn.configure(text="Disconnect")
        self.log(f"connected to {port}")
        self.root.focus_set()              # so the keys work right away

    def disconnect(self):
        self.end_sequence("stopped (disconnected)")
        if self.link:
            self.link.send("x")
            self.link.close()
            self.link = None
        self.armed = False
        self.connect_btn.configure(text="Connect")
        self.log("disconnected")

    # Commands

    def arm(self):
        if not self.link:
            self.log("connect first")
            return
        if self.cmd_throttle > 0:
            messagebox.showwarning("Rig Control", "Set the throttle to 0 before arming.")
            return
        self.link.send("a")

    def stop(self):
        self.end_sequence("STOP pressed")
        self.set_power_both(self.power_min())
        self.cmd_throttle = 0
        if self.link:
            self.link.send("x")
        self.log("STOP")

    # Sequence

    def parse_sequence(self, text):
        """Lines of 'seconds, outer, inner, prop' or 'seconds, outer1, outer2, inner1, inner2, prop1, prop2'.
        Props are in the current power mode's units. Returns steps with prop as throttle %."""
        to_pct = self.mode()[6]
        steps = []
        for n, raw in enumerate(text.splitlines(), 1):
            line = raw.split("#", 1)[0].strip()
            if not line:
                continue
            try:
                v = [float(x) for x in line.replace(",", " ").split()]
            except ValueError:
                if not steps:              # a header row like "seconds,outer,..." is fine
                    continue
                raise ValueError(f"line {n}: not numbers: {raw.strip()}")
            if len(v) == 4:
                v = [v[0], v[1], v[1], v[2], v[2], v[3], v[3]]
            if len(v) != 7:
                raise ValueError(f"line {n}: needs 4 or 7 numbers, has {len(v)}: {raw.strip()}")
            secs, o1, o2, i1, i2, p1, p2 = v
            if secs <= 0:
                raise ValueError(f"line {n}: seconds must be more than 0")
            for name, a, lim in (("outer", o1, GIMBAL_LIMIT_DEG), ("outer", o2, GIMBAL_LIMIT_DEG),
                                 ("inner", i1, AXIS2_LIMIT_DEG), ("inner", i2, AXIS2_LIMIT_DEG)):
                if abs(a) > lim:
                    raise ValueError(f"line {n}: {name} {a:g} deg is past the +-{lim} limit")
            for p in (p1, p2):
                if not self.power_min() <= p <= self.power_max():
                    raise ValueError(f"line {n}: prop {p:g} is outside {self.power_min()}-{self.power_max()} "
                                     f"{self.mode()[1]} (the unit picked above)")
            steps.append({"secs": secs, "outer": (o1, o2), "inner": (i1, i2),
                          "pct": (min(MAX_THROTTLE_PCT, max(0.0, to_pct(p1))),
                                  min(MAX_THROTTLE_PCT, max(0.0, to_pct(p2))))})
        if not steps:
            raise ValueError("no steps found")
        return steps

    def import_sequence(self):
        from tkinter import filedialog
        path = filedialog.askopenfilename(title="Import sequence",
                                          filetypes=[("Sequence", "*.csv *.txt"), ("All files", "*.*")])
        if not path:
            return
        with open(path, encoding="utf-8-sig") as f:
            text = f.read()
        self.seq_text.delete("1.0", "end")
        self.seq_text.insert("1.0", text)
        self.log(f"imported {os.path.basename(path)}")

    def play_sequence(self):
        if not self.link:
            messagebox.showinfo("Rig Control", "Connect first.")
            return
        if self.seq:
            return
        try:
            steps = self.parse_sequence(self.seq_text.get("1.0", "end"))
        except ValueError as e:
            messagebox.showwarning("Rig Control", f"Sequence problem:\n\n{e}")
            return
        if any(max(s["pct"]) > 0 for s in steps) and not self.armed:
            messagebox.showinfo("Rig Control", "This sequence spins the props. Press ARM (A) first, then Play.")
            return
        total = sum(s["secs"] for s in steps)
        self.seq, self.seq_step = steps, 0        # step 1 starts on the next control tick
        self.seq_started_rec = False
        if self.seq_rec_var.get() and not self.rec_file:
            self.toggle_record()
            self.seq_started_rec = True
        self.play_btn.configure(state="disabled")
        self.log(f"sequence: {len(steps)} steps, {total:g} s")
        self.root.focus_set()

    def end_sequence(self, why):
        if not self.seq:
            return
        self.seq, self.seq_step = None, 0
        self.set_power_both(self.power_min())       # props to 0 at the end, gimbals stay where they are
        self.play_btn.configure(state="normal")
        self.seq_lbl.configure(text=f"sequence {why}")
        self.log(f"sequence {why}, props to 0")
        if self.seq_started_rec and self.rec_file:
            self.toggle_record()
        self.seq_started_rec = False

    def tick_sequence(self):
        """Move to the next step when this one's time is up. Every step gets its full time:
        steps start back-to-back on schedule, but if the app froze, the next one starts now
        instead of being skipped. The Teensy glides between steps."""
        now = time.monotonic()
        if self.seq_step == 0 or now >= self.seq_step_end:
            k = self.seq_step + 1
            if k > len(self.seq):
                self.end_sequence("done")
                return
            start = now if self.seq_step == 0 or now - self.seq_step_end > 0.1 else self.seq_step_end
            s = self.seq[k - 1]
            self.seq_step, self.seq_step_end = k, start + s["secs"]
            from_pct = self.mode()[7]
            for i in range(2):
                self.g_vars[i].set(s["outer"][i])
                self.a2_vars[i].set(s["inner"][i])
                self.p_vars[i].set(round(from_pct(s["pct"][i]), 2))
            self.tilt_var.set(sum(s["outer"]) / 2)
            self.axis2_var.set(sum(s["inner"]) / 2)
            self.throttle_var.set(self.p_vars[0].get())
        left = self.seq_step_end - now
        total = left + sum(x["secs"] for x in self.seq[self.seq_step:])
        self.seq_lbl.configure(text=f"step {self.seq_step}/{len(self.seq)}: {left:4.1f} s left in step, "
                                    f"{total:5.1f} s total")

    def zero_imu(self):
        """Save pitch/roll zero; yaw zero lasts until the next reboot."""
        if not self.link:
            self.log("connect first")
            return
        if self.armed:
            messagebox.showwarning("Rig Control", "Stop the props before zeroing the IMU.")
            return
        self.link.send("i")
        self.root.focus_set()

    def save_servo_zeros_here(self):
        """Save the two current commanded servo positions as their new zeros."""
        if not self.link:
            self.log("connect first")
            return
        if self.armed:
            messagebox.showwarning("Rig Control", "Stop the props before saving servo zeros.")
            return
        self.link.send("Z")
        self.set_both(0)  # keep the servos at the captured positions on the next command
        self.log("saving current commanded servo positions as zero...")
        self.root.focus_set()

    def true_zero_imu(self):
        """Forget the 'zero here' so pitch/roll are from real level (gravity). Assumes the IMU is mounted flat."""
        if not self.link:
            self.log("connect first")
            return
        if self.armed:
            messagebox.showwarning("Rig Control", "Stop the props before changing the IMU reference.")
            return
        if not messagebox.askyesno("Rig Control", "Use true zero?\n\nPitch and roll will be measured from real level "
                                   "(gravity) instead of where you last pressed 'Zero here'.\n"
                                   "Only right if the IMU board is mounted flat and square on the car."):
            return
        self.link.send("u")
        self.root.focus_set()

    def check_i2c(self):
        """Ask the Teensy what it finds on bus 0 (servo driver, 0x40) and bus 1 (IMU, 0x68/0x69); answer shows in the log."""
        if not self.link:
            self.log("connect first")
            return
        self.link.send("b")
        self.root.focus_set()

    def shutdown_pi(self):
        """Stop the props, then tell pi_bridge.py to power the Pi off safely (only over Wi-Fi)."""
        if not isinstance(self.link, NetLink):
            messagebox.showinfo("Rig Control", "Connect to the Pi over Wi-Fi first (pick the Wi-Fi option and Connect).")
            return
        if not messagebox.askyesno("Rig Control", "Shut down the Pi?\n\nThe props stop and Wi-Fi control ends. "
                                   "To use it again you have to unplug and replug the Pi's power."):
            return
        self.stop()
        self.link.send("!shutdown")
        self.log("Pi is shutting down. Wait until its green light stays off (about 20 s), then unplug power.")
        link = self.link
        self.root.after(1500, lambda: self.link is link and self.disconnect())

    def set_zero(self, i, nudge=0.0):
        """Send zero i (gimbal 1, gimbal 2, steer 1, steer 2) to the Teensy (it saves it)."""
        if not self.link:
            self.log("connect first")
            return
        if self.armed:
            messagebox.showwarning("Rig Control", "Stop the props before changing servo zeros.")
            return
        try:
            deg = float(self.zero_vars[i].get()) + nudge
        except ValueError:
            messagebox.showwarning("Rig Control", f"{ZERO_NAMES[i]} zero must be a number.")
            return
        deg = round(max(-GIMBAL_LIMIT_DEG, min(GIMBAL_LIMIT_DEG, deg)), 1)
        self.zero_vars[i].set(f"{deg:g}")
        self.link.send(f"z {i + 1} {deg}")
        self.root.focus_set()              # so the keys work again

    def toggle_record(self):
        if self.rec_file:
            self.rec_file.close()
            self.rec_file = None
            self.rec_btn.configure(text="Start recording")
            self.log(f"saved {len(self.rec_rows)} rows to\n  {self.rec_path}")
            return
        os.makedirs(LOG_DIR, exist_ok=True)
        self.rec_path = os.path.join(LOG_DIR, time.strftime("run_%Y%m%d_%H%M%S.csv"))
        self.rec_file = open(self.rec_path, "w", newline="")
        self.rec_writer = csv.DictWriter(self.rec_file, fieldnames=FIELDS)
        self.rec_writer.writeheader()
        self.rec_rows = []
        self.rec_start = None
        self.rec_btn.configure(text="Stop recording")
        self.log("recording...")

    # Repeating jobs

    def tick_control(self):
        """Read the sliders (keys move them too), send to the Teensy."""
        if self.seq:
            if not self.link or not self.armed and self.seq_step and max(self.seq[self.seq_step - 1]["pct"]) > 0:
                self.end_sequence("stopped (props disarmed or link lost)")
            else:
                self.tick_sequence()
        t1, t2 = (round(self.prop_pct(i), 1) for i in range(2))
        self.cmd_throttle = max(t1, t2)
        g1, g2 = (round(g.get(), 1) for g in self.g_vars)
        self.cmd_tilt = (g1 + g2) / 2
        self.throttle_lbl.configure(text="\n".join(
            f"prop {i + 1}: {pct_to_us(t):.0f}us {t:4.1f}% ~{estimate_amps(t):.1f}A "
            f"~{estimate_rpm(t):.0f}rpm {estimate_thrust_g(t):.0f}g" for i, t in enumerate((t1, t2))))
        self.tilt_lbl.configure(text=f"gimbal 1: {g1:+.1f} deg    gimbal 2: {g2:+.1f} deg")
        steer = round(self.steer_var.get(), 1)
        a21, a22 = (round(a.get(), 1) for a in self.a2_vars)

        if self.link:
            self.link.send(f"s {g1} {g2} {t1} {t2} {steer} {a21} {a22}")
        self.root.after(SEND_EVERY_MS, self.tick_control)

    def tick_read(self):
        """Read what the Teensy sent."""
        while self.link:
            try:
                line = self.link.lines.get_nowait()
            except queue.Empty:
                break
            if line is None:
                self.log("lost connection to the Teensy")
                self.disconnect()
                break
            if line.startswith("T,"):
                self.on_telemetry(line)
            elif line:
                if line.startswith("# zero:"):
                    self.on_zero(line)
                self.log(line.lstrip("# "))
        self.update_status()
        self.root.after(20, self.tick_read)

    def on_telemetry(self, line):
        parts = line.split(",")
        if len(parts) not in (7, 8, 10, 13, 16, 17):   # 16 = + raw X/Y/Z acceleration, 17 = + pitch rate
            return
        try:
            ms = int(parts[1])
            g1, g2, t1, t2 = (float(x) for x in parts[2:6])
            armed = parts[6] == "1"
            steer = float(parts[7]) if len(parts) >= 8 else 0.0
            a21, a22 = (float(x) for x in parts[8:10]) if len(parts) >= 10 else (0.0, 0.0)
            pitch, roll, yaw = (float(x) for x in parts[10:13]) if len(parts) >= 13 else (math.nan,) * 3
            ax, ay, az = (float(x) for x in parts[13:16]) if len(parts) >= 16 else (math.nan,) * 3
        except ValueError:
            return
        if self.t0_ms is None or ms < self.t0_ms:
            self.t0_ms = ms
        self.armed = armed
        row = {"time_s": (ms - self.t0_ms) / 1000.0, "gimbal1_deg": g1, "gimbal2_deg": g2,
               "axis2_1_deg": a21, "axis2_2_deg": a22,
               "steer_deg": steer,
               "throttle1_pct": t1, "throttle2_pct": t2,
               "esc1_us": round(pct_to_us(t1)), "esc2_us": round(pct_to_us(t2)), "armed": int(armed),
               "rpm1_est": round(estimate_rpm(t1)), "rpm2_est": round(estimate_rpm(t2)),
               "thrust1_g_est": round(estimate_thrust_g(t1)), "thrust2_g_est": round(estimate_thrust_g(t2)),
               "amps1_est": round(estimate_amps(t1), 2), "amps2_est": round(estimate_amps(t2), 2),
               "pitch_deg": pitch, "roll_deg": roll, "yaw_deg": yaw,
               "accel_x_g": ax, "accel_y_g": ay, "accel_z_g": az,
               "seq_step": self.seq_step}
        self.latest = row
        self.history.append(row)
        self.plot_dirty = True
        while self.history and row["time_s"] - self.history[0]["time_s"] > PLOT_SECONDS:
            self.history.popleft()

        # CSV only while recording
        if self.rec_file:
            if self.rec_start is None:
                self.rec_start = row["time_s"]
            rec = dict(row, time_s=round(row["time_s"] - self.rec_start, 3))
            self.rec_writer.writerow(rec)
            self.rec_rows.append(rec)

    def on_zero(self, line):
        parts = line.split(":", 1)[1].split()
        if len(parts) in (2, 4, 6):            # 4 = + steering, 6 = + 2nd axis
            for var, val in zip(self.zero_vars, parts):
                var.set(f"{float(val):g}")

    def update_status(self):
        lines = [
            f"link:       {'connected' if self.link else 'not connected'}",
            f"props:      {'ARMED' if self.armed else 'disarmed'}",
            f"recording:  {'YES' if self.rec_file else 'no'}",
        ]
        r = self.latest
        if not self.link or r is None:
            self.pitch_lbl.configure(text="pitch   --")
            self.roll_lbl.configure(text="roll   --")
            self.yaw_lbl.configure(text="not connected")
        elif math.isnan(r["pitch_deg"]):
            self.pitch_lbl.configure(text="pitch   --")
            self.roll_lbl.configure(text="roll   --")
            self.yaw_lbl.configure(text="no IMU data (wired? try I2C check)")
        else:
            self.pitch_lbl.configure(text=f"pitch {r['pitch_deg']:+6.1f}°")
            self.roll_lbl.configure(text=f"roll {r['roll_deg']:+6.1f}°")
            self.yaw_lbl.configure(text=f"yaw {r['yaw_deg']:+.1f}° (drifts)\n+pitch = nose up, +roll = right down")
        if r and self.link and math.isfinite(r["accel_x_g"]):
            self.accel_lbl.configure(text=(f"Acceleration (g): X {r['accel_x_g']:+.3f}  "
                                           f"Y {r['accel_y_g']:+.3f}  Z {r['accel_z_g']:+.3f}"))
        else:
            self.accel_lbl.configure(text="Acceleration (g): X --  Y --  Z --")
        if r:
            lines += ["",
                      f"outer 1/2:  {r['gimbal1_deg']:+.1f} / {r['gimbal2_deg']:+.1f} deg",
                      f"inner 1/2:  {r['axis2_1_deg']:+.1f} / {r['axis2_2_deg']:+.1f} deg",
                      f"steering:   {r['steer_deg']:+.1f} deg",
                      f"throttle:   {r['throttle1_pct']:.1f} / {r['throttle2_pct']:.1f} %",
                      f"RPM est:    {r['rpm1_est']} / {r['rpm2_est']}",
                      f"thrust est: {r['thrust1_g_est']} / {r['thrust2_g_est']} g",
                      f"amps est:   {r['amps1_est'] + r['amps2_est']:.1f} A total"]
        self.status_lbl.configure(text="\n".join(lines))
        self.arm_btn.configure(bg="#2e7d32" if self.armed else "#e0e0e0",
                               fg="white" if self.armed else "black",
                               text="ARMED" if self.armed else "ARM")

    def rpm_of(self, rows, i):
        return np.array([r[f"rpm{i}_est"] for r in rows], dtype=float)

    def _mark_layout(self):
        self.layout_dirty = True
        self.plot_dirty = True

    def tick_plot(self):
        # Redrawing is slow, so only do it when something changed
        if not self.plot_dirty:
            self.root.after(PLOT_EVERY_MS, self.tick_plot)
            return
        self.plot_dirty = False
        rows = list(self.history)
        if rows:
            t = np.array([r["time_s"] for r in rows])
            self.l_g1.set_data(t, [r["gimbal1_deg"] for r in rows])
            self.l_g2.set_data(t, [r["gimbal2_deg"] for r in rows])
            self.l_a2.set_data(t, [r["axis2_1_deg"] for r in rows])
            self.l_st.set_data(t, [r["steer_deg"] for r in rows])
            self.l_pitch.set_data(t, [r["pitch_deg"] for r in rows])
            self.l_roll.set_data(t, [r["roll_deg"] for r in rows])
            self.l_r1e.set_data(t, [r["rpm1_est"] for r in rows])
            self.l_r2e.set_data(t, [r["rpm2_est"] for r in rows])
            self.ax_angle.set_xlim(max(0, t[-1] - PLOT_SECONDS), max(PLOT_SECONDS, t[-1]))
            self.ax_rpm.relim()
            self.ax_rpm.autoscale_view(scalex=False)

        # Angle vs RPM: the recording if there is one, otherwise live
        xy_rows = self.rec_rows or rows
        if xy_rows:
            g1 = [r["gimbal1_deg"] for r in xy_rows]
            g2 = [r["gimbal2_deg"] for r in xy_rows]
            r1, r2 = self.rpm_of(xy_rows, 1), self.rpm_of(xy_rows, 2)
            self.sc1.set_offsets(np.column_stack([r1, g1]))
            self.sc2.set_offsets(np.column_stack([r2, g2]))
            self.ax_xy.set_xlim(0, max(1000, float(max(r1.max(), r2.max())) * 1.1))
            self.ax_xy.set_ylim(-GIMBAL_LIMIT_DEG - 5, GIMBAL_LIMIT_DEG + 5)
            src = "recording" if self.rec_rows else f"last {PLOT_SECONDS} s"
            self.ax_xy.set_title(f"gimbal angle vs RPM ({src})", fontsize=9)

        if self.layout_dirty:              # fit the graphs to the window (slow, so only on resize)
            self.layout_dirty = False
            self.fig.set_layout_engine("constrained")
            self.canvas.draw()
            self.fig.set_layout_engine("none")
        else:
            self.canvas.draw()
        self.root.after(PLOT_EVERY_MS, self.tick_plot)

    def on_close(self):
        if self.rec_file:
            self.toggle_record()
        self.disconnect()
        self.root.destroy()


if __name__ == "__main__":
    root = tk.Tk()
    try:
        root.state("zoomed")               # full screen size on Windows, so nothing is cut off
    except tk.TclError:
        pass
    App(root)
    root.mainloop()
