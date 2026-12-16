"""
Software system architecture (data flow) for the Wall Street car:
laptop apps -> Pi Zero 2 W bridge -> Teensy 4.0 firmware. Two gimbal servos on
Teensy pins 4 / 5, no servo driver.

    python make_software_architecture.py          writes wallstreet_software_architecture.drawio
    python make_software_architecture.py --open   also opens it in diagrams.net (light mode)
                                                  (the diagram rides in the URL #fragment,
                                                  which the browser never sends to the server)
"""
import base64
import os
import sys
import urllib.parse
import webbrowser
import zlib
from xml.sax.saxutils import escape

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "wallstreet_software_architecture.drawio")
BG = "#ffffff"

# flow types: (color, width, dashed, legend text)
FLOW = {
    "link": ("#1565c0", 2, False, "Serial text protocol: commands down, telemetry up"),
    "wifi": ("#1565c0", 2, True,  "Network: SSH tunnel over Wi-Fi"),
    "call": ("#616161", 2, False, "In-program data / function calls"),
    "hw":   ("#ad1457", 3, False, "Hardware signals (PWM, I2C)"),
    "file": ("#8d6e63", 2, True,  "Saved data (CSV files, Teensy EEPROM)"),
}

# block colors per computer
LAPTOP = ("#dae8fc", "#6c8ebf")
PI = ("#d5e8d4", "#82b366")
TEENSY = ("#e1d5e7", "#9673a6")
STORE = ("#fff2cc", "#d6b656")
HW = ("#f5f5f5", "#666666")

cells = []
_id = [10]


def nid():
    _id[0] += 1
    return f"c{_id[0]}"


def q(s):
    return escape(s, {'"': "&quot;"})


def block(text, x, y, w, h, colors=LAPTOP, font=13, dashed=False):
    lines = text.split("\n")
    html = f"<b>{escape(lines[0])}</b>" + "".join(
        f"<br><font style='font-size:{font - 2}px'>{escape(l)}</font>" for l in lines[1:])
    i = nid()
    style = (f"rounded=1;whiteSpace=wrap;html=1;fillColor={colors[0]};strokeColor={colors[1]};fontColor=#1a1a1a;"
             f"fontSize={font};arcSize=8;" + ("dashed=1;" if dashed else ""))
    cells.append(f'<mxCell id="{i}" value="{q(html)}" style="{style}" vertex="1" parent="1">'
                 f'<mxGeometry x="{x}" y="{y}" width="{w}" height="{h}" as="geometry"/></mxCell>')
    return i


def container(title, x, y, w, h, fill, stroke):
    i = nid()
    style = (f"rounded=1;whiteSpace=wrap;html=1;fillColor={fill};strokeColor={stroke};strokeWidth=2;fontColor=#1a1a1a;"
             f"fontSize=14;fontStyle=1;align=left;verticalAlign=top;spacingLeft=12;spacingTop=4;arcSize=3;")
    cells.append(f'<mxCell id="{i}" value="{q(title)}" style="{style}" vertex="1" parent="1">'
                 f'<mxGeometry x="{x}" y="{y}" width="{w}" height="{h}" as="geometry"/></mxCell>')


def text(t, x, y, w, h, size=12, color="#212121", bold=False, align="left"):
    i = nid()
    style = (f"text;html=1;fontColor={color};fontSize={size};align={align};verticalAlign=top;"
             f"whiteSpace=wrap;" + ("fontStyle=1;" if bold else ""))
    cells.append(f'<mxCell id="{i}" value="{q(t)}" style="{style}" vertex="1" parent="1">'
                 f'<mxGeometry x="{x}" y="{y}" width="{w}" height="{h}" as="geometry"/></mxCell>')
    return i


def edge_style(kind, both=False, extra=""):
    c, w, dashed, _ = FLOW[kind]
    return (f"edgeStyle=orthogonalEdgeStyle;rounded=0;html=1;strokeColor={c};strokeWidth={w};fontColor={c};"
            f"fontSize=11;labelBackgroundColor={BG};endArrow=block;endFill=1;jumpStyle=arc;jumpSize=8;"
            + ("dashed=1;" if dashed else "") + ("startArrow=block;startFill=1;" if both else "startArrow=none;")
            + extra)


def flow(kind, src, dst, label="", both=False, exit=None, entry=None, pts=(), lx=None, ly=None):
    extra = ""
    if exit:
        extra += f"exitX={exit[0]};exitY={exit[1]};exitDx=0;exitDy=0;"
    if entry:
        extra += f"entryX={entry[0]};entryY={entry[1]};entryDx=0;entryDy=0;"
    i = nid()
    p = "".join(f'<mxPoint x="{x}" y="{y}"/>' for x, y in pts)
    geo = (f'<mxGeometry relative="1" as="geometry">'
           + (f'<mxPoint x="{lx or 0}" y="{ly or 0}" as="offset"/>' if lx or ly else "")
           + (f'<Array as="points">{p}</Array>' if p else "") + "</mxGeometry>")
    label = "<br>".join(escape(part) for part in label.split("\n"))
    cells.append(f'<mxCell id="{i}" value="{q(label)}" style="{edge_style(kind, both, extra)}" '
                 f'edge="1" parent="1" source="{src}" target="{dst}">{geo}</mxCell>')


def legend_line(kind, x, y):
    i = nid()
    cells.append(f'<mxCell id="{i}" value="" style="{edge_style(kind)}" edge="1" parent="1">'
                 f'<mxGeometry relative="1" as="geometry"><mxPoint x="{x}" y="{y}" as="sourcePoint"/>'
                 f'<mxPoint x="{x + 50}" y="{y}" as="targetPoint"/></mxGeometry></mxCell>')
    text(FLOW[kind][3], x + 60, y - 9, 340, 24, size=11)


# ------------------------------------------------------------------ title + containers
text("Wall Street: Software System Architecture (data flow)", 20, 2, 900, 40, size=22, bold=True)
text("Teensy 4.0 + Pi Zero 2 W build. Two gimbal servos driven straight from Teensy pins 4 / 5 (no servo driver).",
     20, 34, 1000, 24, size=12, color="#616161")

container("LAPTOP  (Python)", 20, 65, 1180, 295, "#f4f8fd", "#6c8ebf")
container("RASPBERRY PI ZERO 2 W  (Linux, on the car)", 320, 415, 640, 175, "#f3f9f0", "#82b366")
container("TEENSY 4.0  test_rig.ino     loop(): read serial -> watchdog -> ramp throttle -> write ESCs -> "
          "move gimbals -> update IMU -> telemetry (every 50 ms)", 20, 645, 1180, 340, "#fbf6fc", "#9673a6")

# ------------------------------------------------------------------ laptop
rig = block("rig_control.py  (manual GUI)\nkeys: arm, STOP, throttle, tilt\nsequences, live plots\n"
            "thrust / RPM / amps estimated from throttle", 40, 100, 260, 100, LAPTOP)
dash = block("VertiGo dashboard  (python -m vertigo)\nSimulate | Live controller |\nManual thrust | Servo playback\n"
             "Tk GUI, 5 / 10 / 20 Hz control loop", 340, 100, 270, 100, LAPTOP)
core = block("VertiGo model + controller\nanalytical two-contact model, simulator\nPD inverse dynamics +"
             " SLSQP allocation\n-> thrust (N) + gimbal angles", 650, 100, 270, 100, LAPTOP)
curve = block("thrust.py\nESC bench curve:\nthrust (N) <-> ESC pulse", 960, 100, 220, 70, LAPTOP)
tunnel = block("SSH tunnel  (run_control.sh / PiLink)\nlaptop 127.0.0.1:8765  ->  Pi 127.0.0.1:8765",
               340, 250, 270, 80, LAPTOP)
logs = block("CSV logs\ntest_rig/logs/run_*.csv\nlive_control.csv, trajectories", 960, 250, 220, 80, STORE)

# ------------------------------------------------------------------ pi
sshd = block("sshd\nkey login (BatchMode)\nonly way in to the bridge port", 340, 460, 230, 95, PI)
bridge = block("pi_bridge.py  (systemd service)\nTCP 127.0.0.1:8765 <-> /dev/serial0\none laptop at a time\n"
               "laptop drops -> sends x (STOP)\n!shutdown -> stop props, power off", 610, 450, 330, 120, PI)
text("Wi-Fi: OLIN-DEVICES (IP saved in LAST_IP.txt)\nor fallback hotspot WallStreetCar (10.42.0.1)",
     335, 560, 280, 30, size=10, color="#558b2f")

# ------------------------------------------------------------------ teensy
serial_io = block("Serial I/O  (Serial2 UART)\nreads command lines from the Pi\nparses one text line per command\n"
                  "replies + telemetry back to the Pi", 40, 700, 260, 100, TEENSY)
safety = block("Safety / arming\na = arm (throttle must be 0)\nx = STOP,  v = servo-only lock\n"
               "0.5 s no command -> disarm", 340, 700, 250, 100, TEENSY)
esc = block("Throttle ramp + ESC output\nramps to target (100 %/s max)\n50 Hz PWM, 1000-2000 us\n"
            "pins silent until armed", 630, 700, 250, 100, TEENSY)
gimbal = block("Gimbal control (Servo library)\nglides to target (120 deg/s)\n500-2500 us, gimbal 2 mirrored\n"
               "angles from saved zeros", 920, 700, 260, 100, TEENSY)
telem = block("Telemetry (20 Hz)\nT,ms,g1,g2,t1,t2,armed,steer,a21,a22,\npitch,roll,yaw,ax,ay,az\n"
              "(steer / axis-2 fields kept, unused)", 40, 850, 260, 100, TEENSY)
imu = block("IMU driver + attitude filter\nICM-45686 at 400 Hz\nquaternion: gyro + gravity\n"
            "pitch, roll, yaw, pitch rate, accel", 340, 850, 250, 100, TEENSY)
eeprom = block("EEPROM (survives power-off)\ngimbal zeros (z / Z)\nIMU level zero (i / u)", 630, 860, 250, 80, STORE)

# ------------------------------------------------------------------ hardware
hw_imu = block("ICM-45686 IMU", 340, 1035, 250, 50, HW)
hw_esc1 = block("ESC 1 -> motor 1", 630, 1035, 120, 50, HW, font=12)
hw_esc2 = block("ESC 2 -> motor 2", 760, 1035, 120, 50, HW, font=12)
hw_sv1 = block("Gimbal 1 servo", 920, 1035, 125, 50, HW, font=12)
hw_sv2 = block("Gimbal 2 servo", 1055, 1035, 125, 50, HW, font=12)

# ------------------------------------------------------------------ laptop flows
flow("call", rig, tunnel, "commands /\ntelemetry", both=True, exit=(0.5, 1), entry=(0, 0.5), pts=[(170, 290)])
flow("call", dash, core, "start / target angle,\nsettling time", both=True, exit=(1, 0.5), entry=(0, 0.5))
flow("call", core, curve, "thrust -> pulse", exit=(1, 0.35), entry=(0, 0.5))
flow("call", dash, tunnel, "PiLink: s / a / v / x lines,\nreads T lines", both=True, exit=(0.5, 1), entry=(0.5, 0))
flow("file", rig, logs, "log every run", exit=(0.85, 1), entry=(0.5, 0), pts=[(261, 225), (1070, 225)])
flow("file", core, logs, "save trajectory /\nlive control log", exit=(0.85, 1), entry=(0.2, 0),
     pts=[(880, 215), (1004, 215)])

# ------------------------------------------------------------------ link flows
flow("wifi", tunnel, sshd, "SSH over Wi-Fi\n(-L 8765:127.0.0.1:8765)", both=True, exit=(0.5, 1), entry=(0.5, 0))
flow("link", sshd, bridge, "TCP 127.0.0.1:8765\ntext lines", both=True, exit=(1, 0.5), entry=(0, 0.5))
flow("link", bridge, serial_io, "UART Serial2, 115200 baud, 3.3 V\nPi TXD -> Teensy 7, Teensy 8 -> Pi RXD",
     both=True, exit=(0.5, 1), entry=(0.75, 0), pts=[(775, 620), (235, 620)], lx=120, ly=0)

# ------------------------------------------------------------------ teensy flows
flow("call", serial_io, safety, "commands", exit=(1, 0.5), entry=(0, 0.5))
flow("call", safety, esc, "armed +\nthrottle target", exit=(1, 0.5), entry=(0, 0.5))
flow("call", serial_io, gimbal, "s: gimbal targets    z / Z: zeros", exit=(0.9, 0), entry=(0.5, 0),
     pts=[(274, 675), (1050, 675)])
flow("call", imu, telem, "attitude +\naccel", exit=(0, 0.5), entry=(1, 0.5))
flow("call", telem, serial_io, "T, line every 50 ms", exit=(0.5, 0), entry=(0.5, 1))
flow("file", gimbal, eeprom, "zeros", both=True, exit=(0.5, 1), entry=(1, 0.5), pts=[(1050, 900)])
flow("file", imu, eeprom, "level zero", both=True, exit=(1, 0.5), entry=(0, 0.5))

# ------------------------------------------------------------------ hardware flows
flow("hw", hw_imu, imu, "I2C Wire1, 400 kHz (pins 17 / 16)", exit=(0.5, 0), entry=(0.5, 1))
flow("hw", esc, hw_esc1, "PWM pin 2", exit=(0.24, 1), entry=(0.5, 0))
flow("hw", esc, hw_esc2, "PWM pin 3", exit=(0.76, 1), entry=(0.5, 0))
flow("hw", gimbal, hw_sv1, "PWM pin 4", exit=(0.25, 1), entry=(0.5, 0), lx=0, ly=-40)
flow("hw", gimbal, hw_sv2, "PWM pin 5", exit=(0.75, 1), entry=(0.5, 0), lx=0, ly=-40)

# ------------------------------------------------------------------ legend + protocol + safety
lx, ly = 1260, 65
cells.append(f'<mxCell id="legendbox" value="" style="rounded=1;fillColor=#fafafa;strokeColor=#9e9e9e;" '
             f'vertex="1" parent="1"><mxGeometry x="{lx - 15}" y="{ly}" width="420" height="300" as="geometry"/></mxCell>')
text("Legend", lx, ly + 8, 200, 24, size=14, bold=True)
for k, kind in enumerate(FLOW):
    legend_line(kind, lx, ly + 55 + 30 * k)
sw = [("Laptop program", LAPTOP), ("Pi program", PI), ("Teensy firmware module", TEENSY),
      ("Saved data", STORE), ("Hardware", HW)]
for k, (name, col) in enumerate(sw):
    x = lx + (k % 2) * 200
    y = ly + 215 + (k // 2) * 26
    cells.append(f'<mxCell id="{nid()}" value="" style="rounded=1;fillColor={col[0]};strokeColor={col[1]};" vertex="1" '
                 f'parent="1"><mxGeometry x="{x}" y="{y}" width="34" height="18" as="geometry"/></mxCell>')
    text(name, x + 42, y - 2, 150, 22, size=11)

px, py = 1245, 400
cells.append(f'<mxCell id="protobox" value="" style="rounded=1;fillColor=#f4f8fd;strokeColor=#6c8ebf;" '
             f'vertex="1" parent="1"><mxGeometry x="{px}" y="{py}" width="420" height="300" as="geometry"/></mxCell>')
text("Command protocol (one text line each)", px + 15, py + 8, 390, 24, size=14, bold=True)
text("s g1 g2 t1 t2 [steer a21 a22]   gimbal angles (deg), prop throttle (%)\n"
     "a   arm props (throttle must be 0)\n"
     "x   STOP (instant)\n"
     "v   servo-only lock until reboot\n"
     "z n deg  /  Z  /  z   set, save, print gimbal zeros\n"
     "b   scan the IMU I2C bus\n"
     "i / u   zero the IMU / back to true level\n"
     "!shutdown   handled by the Pi: stop, then power off\n\n"
     "Telemetry back, 20 Hz:\n"
     "T,ms,g1,g2,t1,t2,armed,steer,a21,a22,pitch,roll,yaw,ax,ay,az",
     px + 15, py + 38, 395, 255, size=11)

sx, sy = 1245, 725
cells.append(f'<mxCell id="safebox" value="" style="rounded=1;fillColor=#fdecea;strokeColor=#d32f2f;" '
             f'vertex="1" parent="1"><mxGeometry x="{sx}" y="{sy}" width="420" height="260" as="geometry"/></mxCell>')
text("Safety layers (outermost first)", sx + 15, sy + 8, 390, 24, size=14, bold=True, color="#b71c1c")
text("1. Laptop: Space / Esc = STOP; VertiGo aborts and disarms on a missed cycle, stale IMU, bad angle "
     "or failed optimizer\n"
     "2. Pi bridge: sends x the moment the laptop disconnects\n"
     "3. Teensy watchdog: disarms after 0.5 s with no command (Wi-Fi drop, crash, cable out)\n"
     "4. Teensy: ESC pins send no pulses until a; arm only at zero throttle; v locks out arming\n"
     "5. Hardware: kill switch S1 on the battery",
     sx + 15, sy + 38, 395, 215, size=11)

xml = (f'<mxfile host="app.diagrams.net"><diagram id="software" name="Software Architecture">'
       f'<mxGraphModel dx="1600" dy="1000" grid="1" gridSize="10" guides="1" tooltips="1" connect="1" arrows="1" '
       f'fold="1" page="1" pageScale="1" pageWidth="1700" pageHeight="1110" background="{BG}" adaptiveColors="none" '
       f'math="0" shadow="0"><root><mxCell id="0"/><mxCell id="1" parent="0"/>' + "".join(cells) +
       "</root></mxGraphModel></diagram></mxfile>")
open(OUT, "w", encoding="utf-8").write(xml)
print("wrote", OUT)

if "--open" in sys.argv:
    raw = urllib.parse.quote(xml, safe="-_.!~*'()")
    comp = zlib.compressobj(9, zlib.DEFLATED, -15)
    data = base64.b64encode(comp.compress(raw.encode()) + comp.flush()).decode()
    url = "https://app.diagrams.net/?dark=0&title=wallstreet_software_architecture.drawio#R" + urllib.parse.quote(data, safe="")
    webbrowser.open(url)
