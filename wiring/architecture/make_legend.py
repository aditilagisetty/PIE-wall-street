"""Legend for the simplified software diagram (blue blocks, red safety blocks, gray arrows,
dashed telemetry). Writes software_legend.drawio; --open opens it in diagrams.net (light mode).
Copy the group into the main diagram with Ctrl+C / Ctrl+V."""
import base64, os, sys, urllib.parse, webbrowser, zlib
from xml.sax.saxutils import escape

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "software_legend.drawio")
FONT = "fontFamily=Helvetica;fontColor=#1f2937;"
BLUE = "fillColor=#e8f0fe;strokeColor=#3b6fd8;"
RED = "fillColor=#fde8e8;strokeColor=#e03131;"
ZONE = "fillColor=#f8f9fb;strokeColor=#dde1e7;"
GRAY = "#4a5568"

cells, n = [], [100]
X0, Y0, W = 0, 0, 330


def nid():
    n[0] += 1
    return f"L{n[0]}"


def rect(x, y, w, h, style, value=""):
    cells.append(f'<mxCell id="{nid()}" value="{escape(value, {chr(34): "&quot;"})}" style="{style}" vertex="1" '
                 f'parent="grp"><mxGeometry x="{x}" y="{y}" width="{w}" height="{h}" as="geometry"/></mxCell>')


def label(x, y, t, size=12, bold=False):
    rect(x, y, W - x - 10, 24, f"text;html=1;align=left;verticalAlign=middle;whiteSpace=wrap;{FONT}fontSize={size};"
         + ("fontStyle=1;" if bold else ""), t)


def arrow(y, color, dashed=False):
    cells.append(f'<mxCell id="{nid()}" value="" style="html=1;endArrow=block;endFill=1;strokeWidth=1.5;'
                 f'strokeColor={color};' + ("dashed=1;" if dashed else "") + '" edge="1" parent="grp">'
                 f'<mxGeometry relative="1" as="geometry"><mxPoint x="18" y="{y}" as="sourcePoint"/>'
                 f'<mxPoint x="72" y="{y}" as="targetPoint"/></mxGeometry></mxCell>')


rows = [
    ("box", BLUE, "Component (software or hardware)"),
    ("box", RED, "Safety feature"),
    ("box", ZONE, "Where it runs (laptop, wireless link, robot)"),
    ("arrow", GRAY, "Commands / data flow"),
    ("arrow", "#e03131", "Safety action (can stop the robot)"),
    ("dash", GRAY, "Telemetry / feedback to the laptop"),
]
H = 52 + 36 * len(rows)
cells.append(f'<mxCell id="grp" value="" style="group" vertex="1" connectable="0" parent="1">'
             f'<mxGeometry x="40" y="40" width="{W}" height="{H}" as="geometry"/></mxCell>')
rect(0, 0, W, H, "rounded=1;arcSize=4;html=1;fillColor=#ffffff;strokeColor=#c7ccd4;")
label(18, 10, "Legend", 15, True)
for k, (kind, style, t) in enumerate(rows):
    y = 48 + 36 * k
    if kind == "box":
        rect(18, y, 54, 26, f"rounded=1;arcSize=12;html=1;strokeWidth=1.5;{style}")
    else:
        arrow(y + 13, style, kind == "dash")
    label(86, y + 1, t)

xml = ('<mxfile host="app.diagrams.net"><diagram id="legend" name="Legend"><mxGraphModel grid="1" gridSize="10" '
       'page="1" pageWidth="420" pageHeight="380" background="#ffffff" adaptiveColors="none"><root>'
       '<mxCell id="0"/><mxCell id="1" parent="0"/>' + "".join(cells) + "</root></mxGraphModel></diagram></mxfile>")
open(OUT, "w", encoding="utf-8").write(xml)
print("wrote", OUT)
if "--open" in sys.argv:
    c = zlib.compressobj(9, zlib.DEFLATED, -15)
    data = base64.b64encode(c.compress(urllib.parse.quote(xml, safe="-_.!~*'()").encode()) + c.flush()).decode()
    webbrowser.open("https://app.diagrams.net/?dark=0&title=software_legend.drawio#R" + urllib.parse.quote(data, safe=""))
