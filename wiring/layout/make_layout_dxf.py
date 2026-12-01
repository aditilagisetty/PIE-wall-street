"""
Make car_layout.dxf: top-view electrical layout of the car, in real millimetres.

Import the DXF into your CAD as a sketch on the base plate (Onshape: Insert DXF
into a sketch; Fusion: Insert > Insert DXF; SolidWorks: open/insert as sketch),
then line up the two duct circles (layer FRAME_REF) with your model.

Every wire type is on its own layer so you can hide/show them:
    W_BATT   battery 22 V (red)         W_PHASE  ESC to motor phases (magenta)
    W_5V     5 V power (orange)          W_SIG    Teensy ESC signals (green)
    W_SERVO  servo leads from the PCA9685 servo driver U4 (yellow)
    W_I2C    I2C sensors (cyan)          W_UART   Teensy <-> Pi (purple)
    PARTS    parts with known sizes      PARTS_EST  parts with estimated sizes
    FRAME_REF ducts and frame outline traced from the CAD screenshot

Coordinates: origin = car center, +X = right, +Y = toward the REAR,
so the FRONT is -Y (matches the CAD screenshot with front at the bottom).

Scale: the screenshot has no dimensions. The duct inner ring (362 px) is set to
PROP_IN * 25.4 + TIP_GAP_MM. Change those two numbers and rerun if your props
or duct are a different size:
    pip install ezdxf
    python make_layout_dxf.py
"""

import math
import os

import ezdxf
from ezdxf.enums import TextEntityAlignment

PROP_IN = 10.5          # prop diameter, inches
TIP_GAP_MM = 8          # duct inner diameter = prop + this
RING_INNER_PX = 362     # measured in the CAD screenshot
CENTER_PX = (279.5, 455)

K = RING_INNER_PX / (PROP_IN * 25.4 + TIP_GAP_MM)   # px per mm


def mm(x_px, y_px):
    """Screenshot pixel -> car mm (origin at center, +Y toward the rear)."""
    return ((x_px - CENTER_PX[0]) / K, (CENTER_PX[1] - y_px) / K)


# id, name, center px, size mm (w, h) or diameter, size known?
PARTS = [
    ("BT1", "6S 4500mAh LiPo (under bracket)", (280, 455), (155, 48), False),
    ("S1", "Kill switch", (78, 452), (45, 45), False),
    ("U3", "LM2596 buck 5.1V", (158, 434), (43, 21), False),
    ("A1", "Teensy 4.0", (232, 455), (35.6, 17.8), True),
    ("IMU1", "ICM45686", (282, 455), (20, 20), False),
    ("A2", "Pi Zero 2 W", (405, 455), (65, 30), True),
    ("U1", "ESC1 80A", (488, 320), (32, 75), False),
    ("U2", "ESC2 80A", (80, 590), (32, 75), False),
    ("M1", "V3115 top", (300, 212), 37, False),
    ("M2", "V3115 bottom", (272, 690), 37, False),
    ("SV1", "Gimbal 1 servo", (58, 207), (20, 40), False),
    ("SV2", "Gimbal 2 servo", (502, 690), (20, 40), False),
    ("SV3", "Gimbal 1 axis 2", (280, 390), (40, 20), False),
    ("SV4", "Gimbal 2 axis 2", (280, 520), (40, 20), False),
    ("ST1", "Steer 1", (70, 770), (20, 40), False),
    ("ST2", "Steer 2", (490, 770), (20, 40), False),
    ("IR1", "VL53L1X", (75, 818), (13, 18), True),
    ("IR2", "VL53L1X", (485, 818), (13, 18), True),
    ("U4", "PCA9685 servo driver + C5/C6", (155, 505), (62.5, 25.4), True),
    ("J3", "I2C bus 0", (215, 482), (20, 15), False),
    ("J4", "I2C bus 1", (247, 482), (20, 15), False),
]

# layer, label, gauge, route in screenshot px
WIRES = [
    ("W_BATT", "Battery to S1 to J1 splitter", "10-12AWG", [(178, 470), (108, 470)]),
    ("W_BATT", "J1 OUT1 to ESC1", "12AWG", [(108, 418), (455, 418), (488, 370)]),
    ("W_BATT", "J1 OUT2 to ESC2", "12AWG", [(80, 478), (80, 541)]),
    ("W_BATT", "J1 OUT3 XT90 pigtail to U3", "20AWG", [(108, 440), (130, 438)]),
    ("W_PHASE", "ESC1 to M1 (x3)", "14-16AWG", [(488, 271), (472, 220), (325, 212)]),
    ("W_PHASE", "ESC2 to M2 (x3)", "14-16AWG", [(80, 639), (92, 690), (248, 690)]),
    ("W_5V", "U3 to Teensy VIN", "22AWG", [(186, 438), (208, 450)]),
    ("W_5V", "U3 to Pi 5V", "20-22AWG", [(186, 444), (196, 502), (384, 502), (384, 475)]),
    ("W_5V", "U3 to U4 header V+", "18AWG", [(166, 445), (128, 470), (128, 492)]),
    ("W_SERVO", "U4 ch0 to SV1 (servo lead)", "3-wire lead", [(140, 505), (88, 505), (88, 240), (68, 232)]),
    ("W_SERVO", "U4 ch1 to SV2 (servo lead)", "3-wire lead", [(170, 515), (470, 515), (470, 640), (496, 670)]),
    ("W_SERVO", "U4 ch2 to SV3 (servo lead)", "3-wire lead", [(150, 494), (196, 412), (254, 396)]),
    ("W_SERVO", "U4 ch3 to SV4 (servo lead)", "3-wire lead", [(160, 515), (254, 520)]),
    ("W_SERVO", "U4 ch4 to ST1 (servo lead)", "3-wire lead", [(140, 515), (50, 515), (50, 744), (62, 750)]),
    ("W_SERVO", "U4 ch5 to ST2 (servo lead)", "3-wire lead", [(180, 515), (516, 522), (516, 744), (498, 750)]),
    ("W_SIG", "T2 to ESC1", "24-26AWG", [(256, 449), (362, 424), (458, 424), (480, 370)]),
    ("W_SIG", "T3 to ESC2", "24-26AWG", [(208, 459), (112, 482), (72, 500), (72, 541)]),
    ("W_I2C", "Teensy 18/19 to J3 (bus 0)", "26AWG x4", [(225, 466), (220, 475)]),
    ("W_I2C", "Teensy 17/16 to J4 (bus 1)", "26AWG x4", [(235, 466), (252, 475)]),
    ("W_I2C", "J3 to IMU", "26AWG x4", [(225, 478), (282, 476), (282, 468)]),
    ("W_I2C", "J3 to U4 (servo driver)", "26AWG x4", [(205, 484), (192, 500)]),
    ("W_I2C", "J4 to IR1", "26AWG x5", [(240, 490), (240, 507), (46, 507), (46, 808), (68, 814)]),
    ("W_I2C", "J4 to IR2", "26AWG x5", [(257, 490), (257, 507), (521, 507), (521, 808), (492, 814)]),
    ("W_UART", "Teensy 7/8 (Serial2) to Pi", "26AWG x3", [(250, 447), (362, 447)]),
]

LAYERS = {  # name: AutoCAD color index
    "FRAME_REF": 8, "PARTS": 5, "PARTS_EST": 30, "TEXT": 7,
    "W_BATT": 1, "W_PHASE": 6, "W_5V": 40, "W_SIG": 3, "W_I2C": 4, "W_UART": 200, "W_SERVO": 2,
}


def main():
    doc = ezdxf.new("R2010", setup=True)
    doc.units = ezdxf.units.MM
    for name, color in LAYERS.items():
        doc.layers.add(name, color=color)
    doc.layers.get("PARTS_EST").dxf.linetype = "DASHED"
    msp = doc.modelspace()

    def text(s, xy, h=4, layer="TEXT", align=TextEntityAlignment.MIDDLE_CENTER):
        msp.add_text(s, height=h, dxfattribs={"layer": layer}).set_placement(xy, align=align)

    # Reference: ducts (inner diameter) and frame outline traced from the screenshot
    duct_r = (PROP_IN * 25.4 + TIP_GAP_MM) / 2
    for c in [(280, 218), (279, 692)]:
        msp.add_circle(mm(*c), duct_r, dxfattribs={"layer": "FRAME_REF"})
    frame = [mm(45, 88), mm(525, 88), mm(525, 822), mm(45, 822)]
    msp.add_lwpolyline(frame, close=True, dxfattribs={"layer": "FRAME_REF"})
    msp.add_lwpolyline([mm(200, 422), mm(355, 422), mm(355, 487), mm(200, 487)], close=True,
                       dxfattribs={"layer": "FRAME_REF"})
    text("FRONT", (0, mm(0, 822)[1] - 20), h=8)
    text(f"Scale from {PROP_IN} in prop + {TIP_GAP_MM} mm tip gap. Origin = car center, +Y = rear.",
         (mm(45, 0)[0], mm(0, 822)[1] - 40), h=4, align=TextEntityAlignment.MIDDLE_LEFT)

    # Parts
    for ref, name, c, size, known in PARTS:
        layer = "PARTS" if known else "PARTS_EST"
        x, y = mm(*c)
        if isinstance(size, (int, float)):
            msp.add_circle((x, y), size / 2, dxfattribs={"layer": layer})
            text_y = y - size / 2 - 4
        else:
            w, h = size
            msp.add_lwpolyline([(x - w / 2, y - h / 2), (x + w / 2, y - h / 2), (x + w / 2, y + h / 2),
                                (x - w / 2, y + h / 2)], close=True, dxfattribs={"layer": layer})
            text_y = y - h / 2 - 4
        text(ref, (x, y), h=4)
        text(name, (x, text_y), h=2.5)

    # Wires + length table
    rows = []
    for layer, label, gauge, pts in WIRES:
        pmm = [mm(*p) for p in pts]
        msp.add_lwpolyline(pmm, dxfattribs={"layer": layer})
        length = sum(math.dist(pmm[i - 1], pmm[i]) for i in range(1, len(pmm))) * 1.2
        rows.append((label, gauge, round(length / 10) * 10))

    # Wire table beside the car
    tx, ty = mm(525, 88)[0] + 30, mm(0, 88)[1]
    text("WIRE RUNS (route length + 20% slack)", (tx, ty), h=5, align=TextEntityAlignment.MIDDLE_LEFT)
    for i, (label, gauge, length) in enumerate(rows):
        y = ty - 10 - i * 7
        text(label, (tx, y), h=3.2, align=TextEntityAlignment.MIDDLE_LEFT)
        text(gauge, (tx + 70, y), h=3.2, align=TextEntityAlignment.MIDDLE_LEFT)
        text(f"{length} mm", (tx + 120, y), h=3.2, align=TextEntityAlignment.MIDDLE_RIGHT)

    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "car_layout.dxf")
    doc.saveas(out)
    print(f"wrote {out}  (scale {1 / K:.3f} mm/px, duct inner {2 * duct_r:.0f} mm)")
    for label, gauge, length in rows:
        print(f"  {label:28s} {gauge:10s} {length:5d} mm")


if __name__ == "__main__":
    main()
