#!/usr/bin/env python3
"""Hardware wiring diagram: how the modules of the robot were connected on 2026-12-26/27.   python make_wiring.py -> ../wiring_diagram.svg / .png / .pdf
This is a drawing of connections between bought modules, not a schematic of an own circuit board.
Evidence for every line: ../../hardware/WIRING.md. Editable source: this script, or the SVG itself."""
from pathlib import Path

from svgkit import *

O = Path(__file__).resolve().parent.parent
W, H = 1920, 1450
RD, BK, SER, I2C, OLD, GPIO, MOT = "#c62f3b", "#2b2f36", PURPLE, GREEN, BLUE, GOLD, ORANGE
s = Svg(W, H, title="From NAND to Motion: hardware wiring", desc="Connections between the purchased modules of the robot")
s.text(60, 72, "Hardware wiring", 44, INK, 600)
s.text(60, 108, "Connections between the purchased modules, as built. Not a schematic of a circuit board of our own.", 22, DIM)
for i, (n, c) in enumerate((("Supply +", RD), ("Ground", BK), ("UART, 3.3 V", SER), ("I²C display, 3.3 V", OLD), ("I²C gyro, 3.3 V", I2C), ("GPIO relay signal", GPIO), ("Motor lines", MOT))):
    X, Y = 1130 + (i % 4) * 190, 58 + (i // 4) * 36
    s.raw(f'<rect x="{X}" y="{Y - 11}" width="30" height="7" rx="2" fill="{c}"/>')
    s.text(X + 40, Y, n, 17)


def module(x, y, w, h, head, sub, c=DIM):
    s.box(x, y, w, h, c, CARD, 14, 2.5)
    s.text(x + 22, y + 38, head, 25, INK, 600)
    s.text(x + 22, y + 64, sub, 17, DIM)


def pin(x, y, name, note="", side="r", c=INK, tbc=False):
    """a contact: dot on the edge of a module, name inside, note under it"""
    s.raw(f'<circle cx="{x}" cy="{y}" r="7" fill="{PAPER}" stroke="{c}" stroke-width="3"/>')
    d, a = (-18, "end") if side == "r" else (18, "start")
    s.text(x + d, y + 6 - (8 if note else 0), name, 18, INK, 600, a)
    if note:
        s.text(x + d, y + 17, note, 14, DIM, 400, a)


def wire(pts, c, lw=4):
    s.line(pts, c, lw, end=False)


def q(x, y, n):
    s.raw(f'<circle cx="{x}" cy="{y}" r="13" fill="{RED}"/>')
    s.text(x, y + 6, str(n), 16, "#fff", 600, "middle")


# ---- modules
module(60, 330, 470, 560, "EGo1 FPGA board", "XC7A35T, header J5, all signals 3.3 V", BLUE)
module(800, 330, 470, 860, "Romeo mini, ESP32-C3", "DFRobot DFR1063, motor driver on board", ORANGE)
module(1510, 330, 350, 270, "BMI160 gyro", "DFRobot Gravity, SEN0250", I2C)
module(1510, 660, 350, 250, "Relay module", "one channel, signal active high", GPIO)
module(60, 980, 470, 250, "OLED display", "0.96 in, SSD1312, I²C address 0x3C", OLD)
module(60, 150, 470, 120, "Power bank", "USB-C cable to the EGo1 (connector J6)", RD)
module(800, 150, 470, 120, "Battery holder with switch", "4 x AA in series", RD)
for x, n, t in ((1510, "Left motor M2", "through the relay"), (1700, "Right motor M1", "direct")):
    s.box(x, 1010, 160, 150, MOT, CARD, 14, 2.5)
    s.text(x + 80, 1112, n.rsplit(" ", 1)[0], 19, INK, 600, "middle")
    s.text(x + 80, 1136, n.rsplit(" ", 1)[1], 19, INK, 600, "middle")
# ---- supplies
wire([(295, 270), (295, 330)], RD)
s.tag(295, 308, "5 V, USB-C", RD, 15)
wire([(960, 270), (960, 330)], RD)
wire([(1110, 270), (1110, 330)], BK)
s.tag(960, 308, "VIN +", RD, 15)
s.tag(1110, 308, "VIN −", BK, 15)
q(1238, 178, 1)
q(498, 178, 2)
# ---- J5
J = {"J5-15": (440, "FPGA pin B11, transmit"), "J5-16": (500, "FPGA pin A11, receive"), "J5-33": (560, "ground"), "J5-17": (660, "FPGA pin E15, SCL"), "J5-18": (710, "FPGA pin E16, SDA"), "J5-34": (760, "ground"), "J5-36": (810, "3.3 V output")}
for n, (y, t) in J.items():
    pin(530, y, n, t, "r", {"J5-15": SER, "J5-16": SER, "J5-33": BK, "J5-34": BK, "J5-36": RD}.get(n, OLD))
R = {"GPIO20": (440, "UART receive", SER), "GPIO21": (500, "UART transmit", SER), "GND": (560, "", BK)}
for n, (y, t, c) in R.items():
    pin(800, y, n, t, "l", c)
s.line([(538, 440), (790, 440)], SER, 4)
s.line([(790, 500), (538, 500)], SER, 4)
wire([(537, 560), (793, 560)], BK)
s.tag(665, 446, " commands ", SER, 15)
s.tag(665, 506, "telemetry", SER, 15)
s.tag(665, 566, " common ground ", BK, 15)
# ---- OLED
for i, (n, c) in enumerate((("GND", BK), ("VCC", RD), ("SCL", OLD), ("SDA", OLD))):
    pin(530, 1080 + i * 40, n, "", "r", c)
OL = []
for (n, y2, x, c) in (("J5-17", 1160, 590, OLD), ("J5-18", 1200, 620, OLD), ("J5-34", 1080, 650, BK), ("J5-36", 1120, 680, RD)):
    y = J[n][0]
    OL.append(([(537, y), (x, y), (x, y2), (537, y2)], c))
s.bridged(OL)
# ---- Romeo right side: gyro
G = {"+": (430, "3.3 V", RD, 430, "3V3 at port 5"), "−": (470, "ground", BK, 470, "GND at port 5"), "D": (510, "SDA", I2C, 510, "GPIO5"), "C": (550, "SCL", I2C, 550, "GPIO6")}
for n, (y, t, c, y2, m) in G.items():
    pin(1510, y, f"{n}   {t}", "", "l", c)
    pin(1270, y2, m, "", "r", c)
    wire([(1277, y2), (1503, y)], c)
s.tag(1390, 402, "I²C, address 0x69", I2C, 15)
# ---- relay
L = {"S": (750, "signal", GPIO, "GPIO7", "high = closed"), "+": (795, "5 V", RD, "VCC at port 7", "5 V, see note"), "−": (840, "ground", BK, "GND at port 7", "")}
for n, (y, t, c, m, k) in L.items():
    pin(1510, y, f"{n}   {t}", "", "l", c)
    pin(1270, y, m, k, "r", c)
    wire([(1277, y), (1503, y)], c)
q(1390, 818, 3)
pin(1860, 750, "COM", "", "r", MOT)
pin(1860, 840, "NO", "", "r", MOT)
# ---- motors
T = {"M1 +": 950, "M1 −": 1000, "M2 −": 1080, "M2 +": 1130}
for n, y in T.items():
    pin(1270, y, n, "", "r", MOT)
s.raw(f'<circle cx="1510" cy="1080" r="7" fill="{PAPER}" stroke="{MOT}" stroke-width="3"/>')
s.bridged([([(1277, 950), (1750, 950), (1750, 1010)], MOT), ([(1277, 1000), (1470, 1000), (1470, 980), (1810, 980), (1810, 1010)], MOT), ([(1277, 1080), (1503, 1080)], MOT),
           ([(1277, 1130), (1340, 1130), (1340, 1215), (1902, 1215), (1902, 750), (1867, 750)], MOT), ([(1867, 840), (1880, 840), (1880, 926), (1590, 926), (1590, 1010)], MOT)])
q(1825, 795, 4)
# ---- rules
s.box(60, 1262, 1800, 170, FAINT, PAPER, 12, 2)
s.text(84, 1374, "GPIO5 (SDA) and GPIO6 (SCL) are the I²C pins chosen in the firmware of this project. The I²C connector of the Romeo mini uses GPIO8/9 and stays free.", 17, DIM)
s.text(84, 1400, "VCC of the digital ports (red pins) follows the Servo supply terminal if that is powered. No wire is visible there in the photos, so port 7 should supply 5 V. Not measured.", 17, DIM)
s.text(84, 1422, "A bow in a line means: the wires cross without a connection.", 15, DIM)
s.text(84, 1294, "Rules used", 18, INK, 600)
s.text(84, 1322, "The two supplies share only the ground wire J5-33. No 5 V contact of the Romeo is ever connected to the FPGA.", 17, DIM)
s.text(84, 1348, "Power on: EGo1, then battery. Power off: battery, then EGo1.", 17, DIM)
s.text(980, 1294, "Not recorded (red numbers)", 18, RED, 600)
s.text(980, 1322, "1  battery chemistry, voltage under load", 17, DIM)
s.text(1400, 1322, "2  power bank model", 17, DIM)
s.text(980, 1348, "3  relay module type, order of its + and − wires", 17, DIM)
s.text(1400, 1348, "4  contact names (from the function, not printed)", 17, DIM)
s.save(O / "wiring_diagram.svg")
render([(O / "wiring_diagram.svg", W, H, [(O / "wiring_diagram.png", 2)], O / "wiring_diagram.pdf")])
