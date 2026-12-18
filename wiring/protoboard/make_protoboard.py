"""
Protoboard plan for the Wall Street car: one board holds everything.

    python make_protoboard.py

Writes, next to this file:
    protoboard_layout.png / .pdf   top view (parts side) + bottom view (solder side, flipped)
    protoboard_wirelist.md         every part pin and wire, by hole

On the board:
    - Teensy 4.0 in two 1x14 female headers (USB at the board edge).
    - IMU (ICM45686 module) in a 1x8 female header.
    - Pi: 1x5 male header in the same order as Pi pins 2, 4, 6, 8, 10, so one
      5-wire female-female cable plugs straight onto the Pi.
    - 6 servo headers (3 male pins each: signal, +5V, GND). SV1 / SV2 = rear / front
      gimbal (Teensy 1 / 0), SV3 / SV4 = left / right steering (Teensy 4 / 5),
      SV5 / SV6 spare (Teensy 6, 9).
    - 2 ESC headers (signal, no pin, GND), ESC1 = rear (Teensy 12), ESC2 = front
      (Teensy 11): the ESC's red BEC wire lands on the empty middle spot. The bare
      +5V bus also stops before these two columns, so there is no 5 V there at all.
    - 2-pin screw terminal for +5V / GND from the buck.
Only the servo and ESC leads, the Pi cable and the buck wires leave the board.

Holes are named row letter + column number (A1 = top-left, seen from the parts side).
Bare wire = tinned solid wire on the bottom (power buses, short jumpers).
Insulated wire = everything that has to cross something.
The script checks every net against the schematic and fails on any short.
"""
import os
import string
from collections import defaultdict

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import FancyBboxPatch, Rectangle

HERE = os.path.dirname(os.path.abspath(__file__))
COLS, ROWS = 30, 16                     # holes used: 30 x 16 (7.6 x 4.1 cm)
ROW_NAMES = string.ascii_uppercase


def hole(x, y):
    return f"{ROW_NAMES[y]}{x + 1}"


# ---------------------------------------------------------------- parts
# part: (title, color, [(x, y, pin label, net)], note)
PARTS = {}


def part(ref, title, color, pins, note=""):
    PARTS[ref] = (title, color, pins, note)


# Teensy 4.0, USB toward the left board edge. Top row y=2, bottom row y=8 (0.6" apart).
TOP = ["VIN", "GND", "3V3", "23", "22", "21", "20", "19", "18", "17", "16", "15", "14", "13"]
BOT = ["GND", "0", "1", "2", "3", "4", "5", "6", "7", "8", "9", "10", "11", "12"]
TEENSY_NET = {"VIN": "+5V", "GND": "GND", "3V3": "+3V3", "17": "I2C1_SDA", "16": "I2C1_SCL",
              "12": "ESC1_SIG", "11": "ESC2_SIG", "1": "SERVO1_SIG", "0": "SERVO2_SIG",
              "4": "STEER1_SIG", "5": "STEER2_SIG", "6": "SPARE5_SIG", "9": "SPARE6_SIG",
              "7": "UART_RX2", "8": "UART_TX2"}
part("A1", "Teensy 4.0 (in 2x 1x14 female headers)", "#2e7d32",
     [(1 + i, 2, n, None if n == "GND" else TEENSY_NET.get(n)) for i, n in enumerate(TOP)]   # top GND: tied inside the Teensy
     + [(1 + i, 8, n, TEENSY_NET.get(n)) for i, n in enumerate(BOT)],
     "USB end at column 1")

# IMU: 1x8 female header, module lies flat over rows D-I to the right of the Teensy
IMU = [("VCC", "+3V3"), ("GND", "GND"), ("SCL", "I2C1_SCL"), ("SDA", "I2C1_SDA"),
       ("SA0", "GND"), ("CS", "+3V3"), ("INT1", None), ("INT2", None)]
part("IMU1", "ICM45686 IMU (1x8 female header)", "#6a1b9a",
     [(17 + i, 2, n, net) for i, (n, net) in enumerate(IMU)], "module body lies over the dashed area")

# Servo + ESC headers under the Teensy: signal row K (y=10), +5V row L (y=11), GND row M (y=12)
HDRS = [("SV2", 2, "SERVO2_SIG", True), ("SV1", 3, "SERVO1_SIG", True),
        ("SV3", 6, "STEER1_SIG", True), ("SV4", 7, "STEER2_SIG", True),
        ("SV5", 8, "SPARE5_SIG", True), ("SV6", 11, "SPARE6_SIG", True),
        ("ESC2", 13, "ESC2_SIG", False), ("ESC1", 14, "ESC1_SIG", False)]
ROLE = {"SV1": "rear gimbal", "SV2": "front gimbal", "SV3": "left steer", "SV4": "right steer",
        "SV5": "spare", "SV6": "spare", "ESC1": "rear", "ESC2": "front"}
for ref, x, sig, servo in HDRS:
    pins = [(x, 10, "S", sig), (x, 12, "-", "GND")]
    if servo:
        pins.insert(1, (x, 11, "+", "+5V"))
    part(ref, f"({ROLE[ref]})", "#e65100" if servo else "#1565c0", pins,
         "" if servo else "3-pin male header with the MIDDLE PIN PULLED OUT (ESC red BEC wire lands there)")

# Pi: 1x5 male header, same order as Pi pins 2, 4, 6, 8, 10
part("J_PI", "Pi cable (1x5 male, = Pi pins 2 4 6 8 10)", "#c2185b",
     [(17, 14, "5V", "+5V"), (18, 14, "5V", "+5V"), (19, 14, "GND", "GND"),
      (20, 14, "TXD", "UART_RX2"), (21, 14, "RXD", "UART_TX2")])

# Buck input: 2-pin 5.08 mm screw terminal (pins 2 holes apart)
part("J_PWR", "5V in from buck (screw terminal)", "#b71c1c",
     [(28, 11, "+5V", "+5V"), (28, 13, "GND", "GND")])

# ---------------------------------------------------------------- wires
# (net, [(x, y), ...], kind)   kind: "bare" (bottom, straight runs) or "ins" (insulated, point to point)
WIRES = [
    # power buses (bare, bottom, 20-22 AWG solid tinned)
    ("+5V", [(2, 11), (11, 11)], "bare"),                # servo side, stops before the ESC columns
    ("+5V", [(16, 11), (28, 11)], "bare"),               # supply side, from the screw terminal
    ("+5V", [(11, 11), (16, 11)], "ins"),                # hops over the ESC columns: ALL the servo current
    ("GND", [(1, 12), (28, 12)], "bare"),
    ("GND", [(28, 12), (28, 13)], "bare"),
    ("GND", [(1, 8), (1, 12)], "ins"),                  # Teensy GND down to the bus (passes the +5V bus end)
    # signal drops: each Teensy pin straight down to its header's S pin
    *[(sig, [(x, 8), (x, 10)], "bare") for _, x, sig, _ in HDRS],
    # Teensy power
    ("+5V", [(1, 2), (18, 11)], "ins"),                 # VIN to the supply side of the +5V bus
    # IMU
    ("+3V3", [(3, 2), (17, 2)], "ins"),
    ("+3V3", [(17, 2), (22, 2)], "ins"),                # CS high = I2C mode
    ("GND", [(18, 2), (18, 12)], "ins"),
    ("GND", [(21, 2), (18, 2)], "ins"),                 # SA0 low = address 0x68
    ("I2C1_SCL", [(11, 2), (19, 2)], "ins"),
    ("I2C1_SDA", [(10, 2), (20, 2)], "ins"),
    # Pi
    ("+5V", [(17, 14), (18, 14)], "bare"),
    ("+5V", [(17, 14), (17, 11)], "ins"),               # hops over the GND bus
    ("GND", [(19, 14), (19, 12)], "bare"),
    ("UART_RX2", [(20, 14), (9, 8)], "ins"),            # Pi TXD -> Teensy 7 (RX2)
    ("UART_TX2", [(21, 14), (10, 8)], "ins"),           # Teensy 8 (TX2) -> Pi RXD
]

# optional bulk cap spot (not counted as a connection)
CAP = ((26, 11), (26, 13))
IMU_KEEPOUT = (16.5, 2.5, 8, 6.2)                       # x, y, w, h (module body)
MOUNT = [(0, 0), (COLS - 1, 0), (0, ROWS - 1), (COLS - 1, ROWS - 1)]

# What each net must connect (from wiring/wallstreet_wiring.kicad_sch rev G + spare servos)
EXPECTED = {
    "+5V": {"A1.VIN", "SV1.+", "SV2.+", "SV3.+", "SV4.+", "SV5.+", "SV6.+", "J_PI.5V", "J_PWR.+5V"},
    "GND": {"A1.GND", "ESC1.-", "ESC2.-", "SV1.-", "SV2.-", "SV3.-", "SV4.-", "SV5.-", "SV6.-",
            "IMU1.GND", "IMU1.SA0", "J_PI.GND", "J_PWR.GND"},
    "+3V3": {"A1.3V3", "IMU1.VCC", "IMU1.CS"},
    "I2C1_SDA": {"A1.17", "IMU1.SDA"}, "I2C1_SCL": {"A1.16", "IMU1.SCL"},
    "ESC1_SIG": {"A1.12", "ESC1.S"}, "ESC2_SIG": {"A1.11", "ESC2.S"},
    "SERVO1_SIG": {"A1.1", "SV1.S"}, "SERVO2_SIG": {"A1.0", "SV2.S"},
    "STEER1_SIG": {"A1.4", "SV3.S"}, "STEER2_SIG": {"A1.5", "SV4.S"},
    "SPARE5_SIG": {"A1.6", "SV5.S"}, "SPARE6_SIG": {"A1.9", "SV6.S"},
    "UART_RX2": {"A1.7", "J_PI.TXD"}, "UART_TX2": {"A1.8", "J_PI.RXD"},
}


# ---------------------------------------------------------------- check
def check():
    pin_at = {}
    for ref, (_, _, pins, _) in PARTS.items():
        for x, y, name, net in pins:
            assert 0 <= x < COLS and 0 <= y < ROWS, (ref, name)
            assert (x, y) not in pin_at, f"two pins in hole {hole(x, y)}"
            pin_at[(x, y)] = (ref, name, net)
    parent = {}

    def find(a):
        parent.setdefault(a, a)
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    hole_net = {}
    for net, pts, kind in WIRES:
        assert len(pts) == 2, "wires are single segments"
        (x0, y0), (x1, y1) = pts
        if kind == "bare":
            assert x0 == x1 or y0 == y1, f"bare wire must be straight: {pts}"
            path = [(x, y) for x in range(min(x0, x1), max(x0, x1) + 1) for y in range(min(y0, y1), max(y0, y1) + 1)]
        else:
            path = [pts[0], pts[1]]
        for h in path:
            p = pin_at.get(h)
            if p and p[2] != net:
                raise SystemExit(f"SHORT: {net} wire runs through {hole(*h)} = {p[0]}.{p[1]} ({p[2]})")
            if hole_net.setdefault(h, net) != net:
                raise SystemExit(f"SHORT: {net} and {hole_net[h]} share hole {hole(*h)}")
            find(h)
            parent[find(h)] = find(path[0])
    got = defaultdict(set)
    for h, (ref, name, net) in pin_at.items():
        if net is None:
            assert h not in hole_net, f"unused pin {ref}.{name} is wired"
            continue
        got[find(h)].add((net, f"{ref}.{name}"))
    by_net = defaultdict(list)
    for members in got.values():
        nets = {n for n, _ in members}
        if len(nets) > 1:
            raise SystemExit(f"SHORT between nets {nets}")
        by_net[nets.pop()].append({m for _, m in members})
    for net, want in EXPECTED.items():
        groups = by_net.get(net, [])
        if len(groups) != 1:
            raise SystemExit(f"{net} is split into {len(groups)} pieces: {groups}")
        if groups[0] != want:
            raise SystemExit(f"{net}: got {sorted(groups[0])}, want {sorted(want)}")
    extra = set(by_net) - set(EXPECTED)
    assert not extra, extra
    print(f"check ok: {len(EXPECTED)} nets, {len(WIRES)} wires, no shorts")


# ---------------------------------------------------------------- drawing
NET_COLOR = {"+5V": "#d32f2f", "GND": "#212121", "+3V3": "#f57c00", "I2C1_SDA": "#1e88e5",
             "I2C1_SCL": "#00897b", "UART_RX2": "#8e24aa", "UART_TX2": "#c2185b"}


def net_color(net):
    return NET_COLOR.get(net, "#43a047")       # signals to headers: green


def draw(ax, mirror):
    X = (lambda x: COLS - 1 - x) if mirror else (lambda x: x)
    ax.set_aspect("equal")
    ax.set_xlim(-2, COLS + 0.5)
    ax.set_ylim(ROWS + 0.9, -2.2)
    ax.axis("off")
    ax.add_patch(FancyBboxPatch((-0.8, -0.8), COLS + 0.6, ROWS + 0.6, boxstyle="round,pad=0.1",
                                fc="#f3e5c0" if not mirror else "#e8d6a8", ec="#8d6e63", lw=1.5))
    for x in range(COLS):
        ax.text(X(x), -1.3, str(x + 1), ha="center", va="center", fontsize=5.5, color="#5d4037")
    for y in range(ROWS):
        ax.text(-1.4 if not mirror else -1.4, y, ROW_NAMES[y], ha="center", va="center", fontsize=6, color="#5d4037")
    for x in range(COLS):
        for y in range(ROWS):
            ax.plot(X(x), y, "o", ms=2.2, color="#a1887f", zorder=1)
    for mx, my in MOUNT:
        ax.add_patch(plt.Circle((X(mx), my), 0.45, fc="white", ec="#8d6e63", lw=1, zorder=2))

    if not mirror:
        # parts (top side)
        kx, ky, kw, kh = IMU_KEEPOUT
        ax.add_patch(Rectangle((kx, ky), kw, kh, fc="#ede7f6", ec="#6a1b9a", ls="--", lw=1, zorder=1.5))
        ax.text(kx + kw / 2, ky + kh / 2 + 0.3, "IMU module body\n(lies flat; check its size)",
                ha="center", va="center", fontsize=6.5, color="#6a1b9a", zorder=1.6)
        ax.add_patch(Rectangle((0.4, 2.6), 14.2, 5.0, fc="#c8e6c9", ec="#2e7d32", lw=1.2, alpha=0.6, zorder=1.5))
        ax.text(7.5, 5.1, "Teensy 4.0\n(sits in the female headers)", ha="center", va="center",
                fontsize=8, color="#1b5e20", weight="bold", zorder=1.6)
        ax.add_patch(Rectangle((-0.75, 3.7), 1.1, 2.6, fc="#bdbdbd", ec="#616161", zorder=1.6))
        ax.text(-0.2, 5.0, "USB", rotation=90, ha="center", va="center", fontsize=6, zorder=1.7)
        (cx, cy0), (_, cy1) = CAP
        ax.add_patch(Rectangle((X(cx) - 0.45, cy0 - 0.45), 0.9, cy1 - cy0 + 0.9, fc="none", ec="#9e9e9e", ls=":", lw=1))
        ax.text(X(cx), cy1 + 0.6, "C1 opt.\n1000uF", ha="center", va="top", fontsize=5.5, color="#757575")

    # wires
    for net, pts, kind in WIRES:
        xs = [X(p[0]) for p in pts]
        ys = [p[1] for p in pts]
        if kind == "bare":
            ax.plot(xs, ys, "-", color="#9e9e9e", lw=5.5, solid_capstyle="round", zorder=3)
            ax.plot(xs, ys, "-", color=net_color(net), lw=1.6, solid_capstyle="round", zorder=3.1)
        else:
            dx, dy = xs[1] - xs[0], ys[1] - ys[0]
            bend = 0.12 if abs(dx) > abs(dy) else -0.12
            mxp, myp = (xs[0] + xs[1]) / 2 - dy * bend, (ys[0] + ys[1]) / 2 + dx * bend
            t = np.linspace(0, 1, 30)
            bx = (1 - t) ** 2 * xs[0] + 2 * (1 - t) * t * mxp + t ** 2 * xs[1]
            by = (1 - t) ** 2 * ys[0] + 2 * (1 - t) * t * myp + t ** 2 * ys[1]
            ax.plot(bx, by, color=net_color(net), lw=2.2, alpha=0.9, zorder=4,
                    ls="-" if not mirror else (0, (4, 1.5)))
            ax.plot(xs, ys, "o", ms=3.5, color=net_color(net), zorder=4.1)

    # pins
    for ref, (title, color, pins, note) in PARTS.items():
        for x, y, name, net in pins:
            sq = ref == "A1" or ref == "IMU1"
            ax.plot(X(x), y, "s" if sq else "o", ms=6.5, mfc="white" if net is None else color,
                    mec=color, mew=1.2, zorder=5)
            if ref in ("A1", "IMU1"):
                off = -0.62 if (y == 2) != (ref == "A1") else 0.62   # Teensy labels inside its outline
                ax.text(X(x), y + off, name, ha="center", va="center", fontsize=5.3, zorder=6,
                        color=color, weight="bold", rotation=90 if len(name) > 2 else 0)
            elif ref == "J_PI":
                ax.text(X(x), y + 0.7, name, ha="center", va="center", fontsize=5.3, color=color, weight="bold",
                        rotation=90 if len(name) > 2 else 0, zorder=6)
            elif ref == "J_PWR":
                ax.text(X(x) + (0.6 if not mirror else -0.6), y, name, ha="left" if not mirror else "right",
                        va="center", fontsize=6, color=color, weight="bold", zorder=6)
        if ref.startswith(("SV", "ESC")):
            x = pins[0][0]
            ax.text(X(x), 12.55, f"{ref} {ROLE[ref]}", ha="center", va="top", fontsize=5.6, color=color,
                    weight="bold", rotation=90, zorder=6)
            if ref.startswith("ESC"):
                ax.plot(X(x), 11, "x", ms=5, color="#1565c0", mew=1.3, zorder=5)
    if not mirror:
        ax.text(0.2, 16.35, "Headers:  row K = signal   row L = +5V   row M = GND", ha="left", va="center",
                fontsize=6.5, weight="bold", color="#4e342e")
        ax.text(17, 15.35, "Pi cable", ha="left", va="center", fontsize=6.5, color="#c2185b", weight="bold")
    ax.set_title("BOTTOM (solder side, flipped left-right: what you see when you turn it over)" if mirror
                 else "TOP (parts side)", fontsize=10, weight="bold", loc="left")


def write_png_pdf():
    fig, axes = plt.subplots(2, 1, figsize=(13, 15.5))
    draw(axes[0], mirror=False)
    draw(axes[1], mirror=True)
    legend = ("Grey wide line = BARE tinned wire on the bottom (power buses, short straight jumpers).   "
              "Thin curve with dots = INSULATED wire.\n"
              "Red +5V   black GND   orange 3.3V   blue SDA1   teal SCL1   purple/pink Pi UART   green Teensy -> header signal.\n"
              "Servo headers: 3 male pins, S on row K, +5V row L, GND row M (brown/black servo wire toward row M).   "
              "ESC headers: middle pin pulled out (x) so the ESC's red BEC wire touches nothing.")
    fig.text(0.02, 0.015, legend, fontsize=8.5, va="bottom")
    fig.suptitle("Wall Street protoboard, pins updated Dec 16 2026 (30 x 16 holes used, 0.1\" grid)", fontsize=13, weight="bold", x=0.02, ha="left")
    fig.tight_layout(rect=(0, 0.05, 1, 0.97))
    for ext in ("png", "pdf"):
        fig.savefig(os.path.join(HERE, f"protoboard_layout.{ext}"), dpi=170)
    plt.close(fig)


def write_wirelist():
    L = ["# Protoboard wire list", "",
         "Generated by `make_protoboard.py` (edit that, not this). Picture: `protoboard_layout.png`.", "",
         "Holes: row letter + column number, **A1 = top-left seen from the parts side** (USB end of the Teensy).",
         f"Board area used: {COLS} x {ROWS} holes ({COLS * 2.54 / 10:.1f} x {ROWS * 2.54 / 10:.1f} cm). "
         "A 7 x 9 cm (24 x 30 hole) board fits it with rows to spare.", "",
         "## Parts", "", "| Part | Pin | Hole | Net |", "|---|---|---|---|"]
    for ref, (title, _, pins, note) in PARTS.items():
        for x, y, name, net in pins:
            L.append(f"| {ref} {title if pins[0][:2] == (x, y) else ''} | {name} | {hole(x, y)} | {net or 'not connected'} |")
        if note:
            L.append(f"| | *{note}* | | |")
    L += ["", "## Wires", "", "Do the bare wires first (bottom side), then the insulated ones.", "",
          "| # | Net | From | To | Wire |", "|---|---|---|---|---|"]
    for i, (net, pts, kind) in enumerate(sorted(WIRES, key=lambda w: w[2] != "bare"), 1):
        L.append(f"| {i} | {net} | {hole(*pts[0])} | {hole(*pts[1])} | "
                 f"{'bare, bottom' if kind == 'bare' else 'insulated'} |")
    L += ["", "## Notes", "",
          "- Power buses (rows L and M) carry all the servo current: use 20-22 AWG solid tinned wire and solder it "
          "to every pin it passes.",
          "- ESC headers: pull the middle pin out of a 3-pin male header (pliers) before soldering. The ESC plug "
          "still fits, and its red BEC wire lands on nothing.",
          "- Plug servos in with the brown/black wire toward row M (GND). Label SV1-SV6 and ESC1/2 on the board.",
          f"- The +5V bus is in two bare pieces joined by one insulated wire ({hole(11, 11)} to {hole(16, 11)}) that "
          "hops over the ESC columns. It carries ALL the servo current: use 18-20 AWG. Trim the bare ends so they "
          "don't reach the ESC columns.",
          "- SV1 = rear gimbal (Teensy 1), SV2 = front gimbal (Teensy 0), SV3 = left steering (Teensy 4), "
          "SV4 = right steering (Teensy 5). ESC1 = rear (Teensy 12), ESC2 = front (Teensy 11).",
          "- Steering only moves with the firmware on the `rc-controller` branch.",
          "- SV5 / SV6 are spare: Teensy 6 and 9 are already wired to their signal pins. Teensy 2, 3 and 10 are "
          "free too.",
          f"- Pi cable: 5-wire female-female jumper. Board header {hole(17, 14)}-{hole(21, 14)} goes to Pi pins "
          "2, 4, 6, 8, 10 in that order: the Pi's outer pin row, starting at the SD-card end (check the Pi's pinout).",
          "- Teensy: if you plug in USB while the buck powers VIN, cut the VIN-VUSB pad on the Teensy first.",
          "- C1 (optional 1000 uF 10 V): only if servos twitch or the Pi resets. + leg on row L, - leg on row N "
          "jumped to row M, at column 27.",
          "- IMU: measure the module; it must lie flat in the dashed area without touching the Teensy. "
          "If its axes don't match the car (x forward, y left, z up), fix IMU_AXIS / IMU_SIGN in test_rig.ino.",
          ]
    open(os.path.join(HERE, "protoboard_wirelist.md"), "w", encoding="utf-8").write("\n".join(L) + "\n")


if __name__ == "__main__":
    check()
    write_png_pdf()
    write_wirelist()
    print("wrote protoboard_layout.png / .pdf, protoboard_wirelist.md")
