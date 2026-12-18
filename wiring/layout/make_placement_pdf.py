"""
Electronics placement (no wires), top view, to scale, for the CURRENT build:
no servo driver, no inner-axis servos, Teensy + IMU on the protoboard, steering servos SV3 / SV4.

Positions come from make_layout_dxf.py (measured from the CAD screenshot, scaled by the duct size).
    python make_placement_pdf.py   -> electronics_placement.pdf / .png  (PDF imports into Canva as editable shapes + text)
"""
import os

import matplotlib

matplotlib.use("Agg")
matplotlib.rcParams["pdf.fonttype"] = 42      # real text in the PDF (editable after import)
matplotlib.rcParams["font.family"] = "DejaVu Sans"
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, FancyBboxPatch, Rectangle

HERE = os.path.dirname(os.path.abspath(__file__))
PROP_IN, TIP_GAP_MM, RING_INNER_PX, CENTER_PX = 10.5, 8, 362, (279.5, 455)
K = RING_INNER_PX / (PROP_IN * 25.4 + TIP_GAP_MM)          # px per mm


def mm(x, y):
    return (x - CENTER_PX[0]) / K, (CENTER_PX[1] - y) / K   # +Y = rear (top of page), front at the bottom


# category: (fill, edge)
CAT = {
    "power":   ("#fde2e1", "#c62828"),
    "thrust":  ("#e3edfb", "#1565c0"),
    "control": ("#e6f4e4", "#2e7d32"),
    "servo":   ("#fff1d6", "#b26a00"),
    "board":   ("#f1e8f7", "#7b1fa2"),
}

# name, sub-label, center px, size mm (w, h) or diameter, category, label side
PARTS = [
    ("Battery", "6S 4500 mAh (under bracket)", (280, 455), (155, 48), "power", "below"),
    ("Kill switch", "S1", (78, 452), (45, 45), "power", "below"),
    ("Buck", "LM2596 5.1 V", (158, 410), (43, 21), "power", "above"),
    ("Pi Zero 2 W", "", (405, 455), (65, 30), "control", "inside"),
    ("ESC 1", "80 A", (488, 320), (32, 75), "thrust", "inside"),
    ("ESC 2", "80 A", (80, 590), (32, 75), "thrust", "inside"),
    ("Motor 1", "V3115", (300, 212), 37, "thrust", "inside"),
    ("Motor 2", "V3115", (272, 690), 37, "thrust", "inside"),
    ("Gimbal servo 1", "SV1", (58, 207), (20, 40), "servo", "right"),
    ("Gimbal servo 2", "SV2", (502, 690), (20, 40), "servo", "left"),
    ("Steering servo 1", "SV3", (70, 770), (20, 40), "servo", "right"),
    ("Steering servo 2", "SV4", (490, 770), (20, 40), "servo", "left"),
]
PROTO_C, PROTO_SIZE = (257, 455), (76, 41)                     # Teensy + IMU live on it
TEENSY = ((232, 455), (35.6, 17.8))
IMU = ((282, 455), (20, 20))

fig, ax = plt.subplots(figsize=(8.5, 11))
ax.set_aspect("equal")
ax.axis("off")

# frame, ducts, center bracket (reference, grey)
fx0, fy0 = mm(45, 822)
fx1, fy1 = mm(525, 88)
ax.add_patch(Rectangle((fx0, fy0), fx1 - fx0, fy1 - fy0, fill=False, ec="#9e9e9e", lw=1.2))
duct_r = (PROP_IN * 25.4 + TIP_GAP_MM) / 2
for c in [(280, 218), (279, 692)]:
    ax.add_patch(Circle(mm(*c), duct_r, fill=False, ec="#bdbdbd", lw=1.2, ls="--"))
bx0, by0 = mm(200, 487)
bx1, by1 = mm(355, 422)
ax.add_patch(Rectangle((bx0, by0), bx1 - bx0, by1 - by0, fill=False, ec="#bdbdbd", lw=1))
ax.text(0, mm(0, 140)[1], "Rear duct", ha="center", va="center", fontsize=9, color="#9e9e9e")
ax.text(0, mm(0, 765)[1], "Front duct", ha="center", va="center", fontsize=9, color="#9e9e9e")


def rect(c_px, size, cat, z=2, dashed=False):
    x, y = mm(*c_px)
    w, h = size
    f, e = CAT[cat]
    ax.add_patch(FancyBboxPatch((x - w / 2, y - h / 2), w, h, boxstyle="round,pad=0,rounding_size=2.5",
                                fc=f, ec=e, lw=1.4, ls="--" if dashed else "-", zorder=z))
    return x, y, w, h


for name, sub, c, size, cat, side in PARTS:
    f, e = CAT[cat]
    if isinstance(size, (int, float)):
        x, y = mm(*c)
        ax.add_patch(Circle((x, y), size / 2, fc=f, ec=e, lw=1.4, zorder=3))
        w = h = size
    else:
        x, y, w, h = rect(c, size, cat, z=1 if name == "Battery" else 3, dashed=(name == "Battery"))
    label = name + ("\n" + sub if sub else "")
    if side == "inside":
        ax.text(x, y, label, ha="center", va="center", fontsize=8, color="#1a1a1a", zorder=6, linespacing=1.15)
    elif side == "below":
        ax.text(x, y - h / 2 - 3, label, ha="center", va="top", fontsize=8, color="#1a1a1a", zorder=6)
    elif side == "above":
        ax.text(x, y + h / 2 + 3, label, ha="center", va="bottom", fontsize=8, color="#1a1a1a", zorder=6)
    elif side == "right":
        ax.text(x + w / 2 + 4, y, label, ha="left", va="center", fontsize=8, color="#1a1a1a", zorder=6)
    else:
        ax.text(x - w / 2 - 4, y, label, ha="right", va="center", fontsize=8, color="#1a1a1a", zorder=6)

# protoboard with Teensy + IMU on top of it
px, py, pw, ph = rect(PROTO_C, PROTO_SIZE, "board", z=4)
ax.text(px, py + ph / 2 + 3, "Protoboard", ha="center", va="bottom", fontsize=8, color="#1a1a1a", zorder=6)
for (c, s), lab in ((TEENSY, "Teensy 4.0"), (IMU, "IMU")):
    x, y, w, h = rect(c, s, "control", z=5)
    ax.text(x, y, lab, ha="center", va="center", fontsize=6.5, color="#1a1a1a", zorder=6)

# front / rear marks, title, key
ax.text(0, -duct_r - 180 - 4, "FRONT", ha="center", va="top", fontsize=11, fontweight="bold", color="#424242")
ax.text(0, duct_r + 180 + 4, "REAR", ha="center", va="bottom", fontsize=11, fontweight="bold", color="#424242")
ax.text(fx0, duct_r + 180 + 48, "Wall Street: electronics placement", ha="left", va="bottom", fontsize=16,
        fontweight="bold", color="#1a1a1a")
ax.text(fx0, duct_r + 180 + 34, "Top view, to scale (frame about 364 x 557 mm). Grey = chassis and ducts.",
        ha="left", va="bottom", fontsize=9, color="#616161")
keys = [("Power", "power"), ("Motors and ESCs", "thrust"), ("Control", "control"), ("Servos", "servo"),
        ("Protoboard", "board")]
kx, ky = fx0, -duct_r - 180 - 40
for i, (lab, cat) in enumerate(keys):
    f, e = CAT[cat]
    x = kx + (0, 70, 172, 250, 326)[i]
    ax.add_patch(Rectangle((x, ky), 10, 7, fc=f, ec=e, lw=1.2))
    ax.text(x + 14, ky + 3.5, lab, ha="left", va="center", fontsize=8, color="#424242")

ax.set_xlim(fx0 - 20, fx1 + 20)
ax.set_ylim(-duct_r - 180 - 55, duct_r + 180 + 72)
fig.tight_layout()
for ext in ("pdf", "png"):
    fig.savefig(os.path.join(HERE, f"electronics_placement.{ext}"), dpi=150, facecolor="white")
print("wrote electronics_placement.pdf / .png")
