#!/usr/bin/env python3
"""System architecture diagram.   python make_architecture.py -> ../system_architecture.svg / .png / .pdf
Editable source: this script, or the SVG itself (text stays text). Facts: ARCHITECTURE, spec/robot_link.json, firmware/romeo_bridge, motion/std."""
from pathlib import Path

from svgkit import *

O = Path(__file__).resolve().parent.parent
W, H = 1920, 1450
s = Svg(W, H, title="From NAND to Motion: system architecture", desc="Compile chain, FPGA computer, serial link, robot controller, motors and gyro feedback")
s.text(60, 72, "System architecture", 44, INK, 600)
s.text(60, 108, "One program from source text to wheel motion, and the feedback that closes the loop", 22, DIM)
# legend
x = 1010
for name, c in (("Compile time", GOLD), ("Inside the FPGA", BLUE), ("Serial link", PURPLE), ("Sensor feedback", GREEN), ("Motor drive", ORANGE), ("Independent safety", RED)):
    i = ("Compile time", "Inside the FPGA", "Serial link", "Sensor feedback", "Motor drive", "Independent safety").index(name)
    X, Y = 1130 + (i % 3) * 250, 58 + (i // 3) * 36
    s.raw(f'<rect x="{X}" y="{Y - 15}" width="30" height="16" rx="3" fill="{c}"/>')
    s.text(X + 42, Y, name, 19, INK)

# ---- 1 compile time
def zone(y, h, title, note, c, x=60, w=1800):
    s.box(x, y, w, h, c, CARD, 16, 2, "8 6")
    s.text(x + 24, y + 34, title, 22, c, 600)
    s.text(x + w - 24, y + 34, note, 18, DIM, 400, "end")

zone(140, 290, "1  On the PC, before the run", "own tool chain; Vivado is a tool of AMD", GOLD)
names = (("Motion Language", ("final_demo.mo", "+ motion library")), ("motionc", ("compiler", "syntax, types, VM code")), ("VM translator", ("VM commands", "to Hack assembly")), ("Optimiser, assembler", ("shares common code", "assembly to words")), ("Hack machine code", ("21,819 words", "of 16 bits")), ("Vivado", ("synthesis, routing", "FPGA configuration")))
for i, (n, l) in enumerate(names):
    X = 90 + i * 296
    s.node(X, 200, 260, 122, n, l, GOLD)
    if i:
        s.line([(X - 36, 261), (X - 4, 261)], GOLD)

s.node(1200, 350, 300, 66, "Verilog RTL + XDC", ("circuit, pins and clock",), GOLD, 19)
s.line([(1504, 383), (1626, 383), (1626, 326)], GOLD)
# ---- 2 FPGA (everything below is moved down by 84)
s.raw('<g transform="translate(0,84)">')
zone(400, 400, "2  FPGA board: EGo1, Artix-7 XC7A35T", "1,301 LUTs used; nominal 33 million instructions per second", BLUE, 60, 1530)
s.node(1330, 470, 230, 112, "Program ROM", ("32K x 16 bit", "block RAM"), BLUE)
s.node(940, 456, 300, 140, "Hack CPU", ("ALU, registers A and D, PC", "selects target headings", "and motor commands, every 20 ms"), BLUE, 24)
s.node(560, 470, 270, 112, "Memory map", ("one address space", "RAM, timer, devices"), BLUE)
s.node(1330, 650, 230, 112, "Data RAM", ("16K x 16 bit", "variables, stack"), BLUE)
s.node(150, 470, 290, 112, "Robot link", ("frames, CRC-8", "newest telemetry"), PURPLE)
s.node(560, 650, 270, 112, "OLED driver", ("I²C, text console", "status and results"), BLUE)
s.node(940, 650, 300, 112, "Switches, LEDs, digits", ("program selection", "step count, stop code"), BLUE)
s.node(1650, 650, 210, 112, "OLED display", ("SSD1312", "128 x 64"), DIM)
s.line([(1700, 242), (1700, 526), (1564, 526)], GOLD)
s.tag(1700, 382, "bitstream: circuit; machine code initialises the ROM", GOLD, 16)
s.line([(1326, 526), (1244, 526)], BLUE)
s.tag(1286, 512, "instr.", BLUE, 14, bg=CARD)
s.line([(936, 510), (834, 510)], BLUE)
s.line([(834, 545), (936, 545)], GREEN)
s.line([(695, 586), (695, 646)], BLUE, start=True)              # one bus with three branches
s.line([(695, 616), (1445, 616), (1445, 646)], BLUE)
s.line([(1090, 616), (1090, 646)], BLUE)
s.line([(556, 510), (444, 510)], BLUE)
s.line([(444, 545), (556, 545)], GREEN)
s.line([(695, 766), (695, 784), (1755, 784), (1755, 766)], BLUE)

# ---- 3 controller
zone(900, 220, "", "", ORANGE, 60, 1330)
s.text(244, 934, "3  Robot controller: Romeo mini, ESP32-C3", 22, ORANGE, 600)
s.text(690, 934, "estimates the heading, drives, can stop the motors by itself", 18, DIM)
s.node(100, 960, 240, 128, "Frame check", ("length, type, CRC-8", "sequence number"), PURPLE)
s.node(420, 960, 330, 128, "Independent safety", ("button authorises one run", "commands < 0.2 s old, gyro alive", "duty and 2 s motion limits"), RED, fill="#fdf3f3")
s.node(830, 960, 230, 128, "PWM, direction", ("1 kHz, both motors", "relay output"), ORANGE)
s.node(1120, 960, 240, 128, "Heading estimate", ("bias calibration", "integrates the rate"), GREEN)
s.line([(344, 1024), (416, 1024)], PURPLE)
s.line([(754, 1024), (826, 1024)], RED)
# link
s.line([(220, 586), (220, 956)], PURPLE)
s.text(236, 836, "UART, 115,200 baud", 16, PURPLE, 600)
s.text(236, 858, "commands, 10 bytes", 16, PURPLE, 600)
s.line([(1240, 956), (1240, 850), (420, 850), (420, 586)], GREEN)
s.text(830, 838, "telemetry every 20 ms: heading, rate, faults (13 bytes)", 16, GREEN, 600, "middle")

# ---- 4 physical
s.node(150, 1220, 260, 112, "Motor driver", ("two H-bridges", "on the controller board"), ORANGE)
s.node(490, 1220, 250, 112, "Relay", ("contact in the line of", "the left motor (M2)"), ORANGE)
s.node(820, 1220, 250, 112, "Two DC gear motors", ("right M1, left M2", "no wheel encoders"), ORANGE)
s.node(1150, 1220, 250, 112, "Robot on the floor", ("turns, rolls", "slips a little"), INK)
s.node(1490, 1220, 250, 112, "BMI160 gyro", ("rate of turn", "read every 10 ms"), GREEN)
s.line([(890, 1092), (890, 1142), (280, 1142), (280, 1216)], ORANGE)
s.text(300, 1164, "PWM and direction, M1 and M2", 15, ORANGE, 600)
s.line([(1000, 1092), (1000, 1178), (615, 1178), (615, 1216)], ORANGE, dash="8 5")
s.text(990, 1170, "GPIO7: relay coil (control, not motor current)", 15, ORANGE, 600, "end")
s.line([(414, 1276), (486, 1276)], ORANGE)
s.tag(450, 1262, "M2", ORANGE, 14)
s.line([(744, 1276), (816, 1276)], ORANGE)
s.tag(780, 1262, "M2", ORANGE, 14)
s.line([(280, 1336), (280, 1354), (945, 1354), (945, 1336)], ORANGE)
s.text(612, 1348, "M1, right motor: direct", 14, ORANGE, 600, "middle")
s.line([(1074, 1276), (1146, 1276)], ORANGE)
s.line([(1404, 1276), (1486, 1276)], GREEN)
s.line([(1615, 1216), (1615, 1024), (1364, 1024)], GREEN)
s.tag(1615, 1120, "I²C", GREEN, 16)
# observer
s.box(1460, 900, 400, 96, DIM, PAPER, 10, 2, "5 5")
s.text(1660, 934, "Phone camera, Romeo Vision", 19, INK, 600, "middle")
s.text(1660, 960, "measures the path afterwards;", 16, DIM, 400, "middle")
s.text(1660, 981, "not part of the control loop", 16, DIM, 400, "middle")
s.raw("</g>")
s.save(O / "system_architecture.svg")
render([(O / "system_architecture.svg", W, H, [(O / "system_architecture.png", 2)], O / "system_architecture.pdf")])
