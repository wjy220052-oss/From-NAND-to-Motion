#!/usr/bin/env python3
"""Generate language bindings from spec/robot_link.json.

  rtl/generated/ftnm_defs.vh                 Verilog localparams
  firmware/romeo_bridge/main/ftnm_link_defs.h  C defines (ESP32 + host tests)
  lib/Robot.jack                             Jack peripheral library
  docs/ROBOT_LINK_SPEC.md                    human-readable spec

Usage: python tools/gen_spec.py [--check]   (--check: fail if any output is stale)
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ftnm_spec as S  # noqa: E402

HDR = "GENERATED from spec/robot_link.json by tools/gen_spec.py - DO NOT EDIT"


def verilog():
    L = [f"// {HDR}", f"// spec version {S.SPEC['version']}"]
    for m in S.SPEC["mmio"]:
        L.append(f"localparam [14:0] A_{m['name']:<13} = 15'h{m['addr']:04X};  // {m['access']:2} {m['desc'][:70]}")
    for k, v in S.STATUS.items():
        L.append(f"localparam integer ST_{k} = {v};")
    for k, v in S.OPS.items():
        L.append(f"localparam [7:0] OP_{k} = 8'd{v};")
    for k, v in S.FLAGS.items():
        L.append(f"localparam integer FL_{k} = {v};")
    for k, v in S.FAULTS.items():
        L.append(f"localparam [7:0] FAULT_{k} = 8'd{v};")
    c, t = S.CMD, S.TEL
    L += [f"localparam [7:0] CMD_SYNC0 = 8'h{c['sync'][0]:02X};", f"localparam [7:0] CMD_SYNC1 = 8'h{c['sync'][1]:02X};",
          f"localparam [7:0] CMD_TYPE  = 8'h{c['type']:02X};", f"localparam integer CMD_LEN = {c['length']};",
          f"localparam [7:0] TEL_SYNC0 = 8'h{t['sync'][0]:02X};", f"localparam [7:0] TEL_SYNC1 = 8'h{t['sync'][1]:02X};",
          f"localparam [7:0] TEL_TYPE  = 8'h{t['type']:02X};", f"localparam integer TEL_LEN = {t['length']};",
          f"localparam [7:0] CRC_POLY  = 8'h{S.SPEC['crc']['poly']:02X};",
          f"localparam integer RX_FRESH_MS = {S.TIMING['rx_fresh']};",
          f"localparam integer HALF_FRAME_TIMEOUT_MS = {S.TIMING['half_frame_timeout']};",
          f"localparam integer UART_BAUD = {S.UART['baud']};"]
    return "\n".join(L) + "\n"


def c_header():
    L = [f"/* {HDR} */", "#ifndef FTNM_LINK_DEFS_H", "#define FTNM_LINK_DEFS_H", "",
         f'#define FTNM_SPEC_VERSION "{S.SPEC["version"]}"']
    for k, v in S.OPS.items():
        L.append(f"#define FTNM_OP_{k} {v}")
    for k, v in S.FLAGS.items():
        L.append(f"#define FTNM_FLAG_{k} (1u << {v})")
    for k, v in S.FAULTS.items():
        L.append(f"#define FTNM_FAULT_{k} {v}")
    for k, v in S.REASONS.items():
        L.append(f"#define FTNM_SR_{k} {v}  /* Hack program stop reason */")
    c, t = S.CMD, S.TEL
    L += [f"#define FTNM_CMD_SYNC0 0x{c['sync'][0]:02X}", f"#define FTNM_CMD_SYNC1 0x{c['sync'][1]:02X}",
          f"#define FTNM_CMD_TYPE 0x{c['type']:02X}", f"#define FTNM_CMD_LEN {c['length']}",
          f"#define FTNM_TEL_SYNC0 0x{t['sync'][0]:02X}", f"#define FTNM_TEL_SYNC1 0x{t['sync'][1]:02X}",
          f"#define FTNM_TEL_TYPE 0x{t['type']:02X}", f"#define FTNM_TEL_LEN {t['length']}",
          f"#define FTNM_CRC_POLY 0x{S.SPEC['crc']['poly']:02X}",
          f"#define FTNM_UART_BAUD {S.UART['baud']}"]
    for k, v in S.TIMING.items():
        L.append(f"#define FTNM_{k.upper()}_MS {v}")
    L += [f"#define FTNM_DUTY_MAX {S.LIMITS['duty_max']}",
          f"#define FTNM_YAW_ABS_MAX {S.LIMITS['yaw_abs_max_0p1deg']}", "", "#endif"]
    return "\n".join(L) + "\n"


def jack():
    A, st, fl, op = S.ADDR, S.STATUS, S.FLAGS, S.OPS
    ready = (1 << fl["IMU_VALID"]) | (1 << fl["CAL_OK"])
    m1e = "-speed" if S.ROBOT["turn_ccw_m1_sign"] < 0 else "speed"
    m2e = "-speed" if S.ROBOT["turn_ccw_m2_sign"] < 0 else "speed"
    f1e = "-speed" if S.ROBOT.get("forward_m1_sign", 1) < 0 else "speed"
    f2e = "-speed" if S.ROBOT.get("forward_m2_sign", 1) < 0 else "speed"
    return f"""// {HDR}
// Robot peripheral library for Jack programs on the FPGA Hack computer.
// Every motion decision stays in the calling Jack program; this class only
// moves values between Jack and the memory-mapped link registers.
class Robot {{
    // ---- commands (each call sends one frame) ----
    function void command(int op, int m1, int m2) {{
        while (Memory.peek({A['ROBOT_STATUS']}) & {1 << st['TX_BUSY']}) {{ }}   // wait TX idle
        do Memory.poke({A['ROBOT_OP']}, op);
        do Memory.poke({A['ROBOT_M1']}, m1);
        do Memory.poke({A['ROBOT_M2']}, m2);
        do Memory.poke({A['ROBOT_SEND']}, 1);
        return;
    }}
    function void stop() {{ do Robot.command({op['STOP']}, 0, 0); return; }}
    function void drive(int m1, int m2) {{ do Robot.command({op['DRIVE']}, m1, m2); return; }}
    // turn in place: speed > 0 = CCW (positive yaw), speed < 0 = CW. Wheel signs from spec.robot
    function void turn(int speed) {{ do Robot.command({op['DRIVE']}, {m1e}, {m2e}); return; }}
    // straight: speed > 0 = forward, < 0 = backward (open loop, no encoders). Signs from spec.robot
    function void forward(int speed) {{ do Robot.command({op['DRIVE']}, {f1e}, {f2e}); return; }}
    function void zero() {{ do Robot.command({op['ZERO']}, 0, 0); return; }}
    function void arm() {{ do Robot.command({op['ARM']}, 0, 0); return; }}
    function void clearFault() {{ do Robot.command({op['CLEAR_FAULT']}, 0, 0); return; }}
    function int lastSeq() {{ return Memory.peek({A['ROBOT_SEND']}); }}

    // ---- telemetry: refresh() takes an atomic snapshot of the newest frame ----
    function void refresh() {{ do Memory.poke({A['ROBOT_SNAP']}, 1); return; }}
    function int status() {{ return Memory.peek({A['ROBOT_STATUS']}); }}
    function boolean fresh() {{ return (Memory.peek({A['ROBOT_STATUS']}) & {1 << st['RX_FRESH']}) = {1 << st['RX_FRESH']}; }}
    function boolean hasNew() {{ return (Memory.peek({A['ROBOT_STATUS']}) & {1 << st['RX_NEW']}) = {1 << st['RX_NEW']}; }}
    function int flags() {{ return Memory.peek({A['ROBOT_FLAGS']}) & 255; }}
    function int fault() {{ return (Memory.peek({A['ROBOT_FLAGS']}) & 32512) / 256; }}  // bits 8..14
    function boolean armed() {{ return (Memory.peek({A['ROBOT_FLAGS']}) & {1 << fl['ARMED']}) = {1 << fl['ARMED']}; }}
    // sensor usable: link fresh, IMU valid, calibrated, no latched fault
    function boolean ready() {{
        if (~Robot.fresh()) {{ return false; }}
        if (~((Memory.peek({A['ROBOT_FLAGS']}) & {ready}) = {ready})) {{ return false; }}
        return (Memory.peek({A['ROBOT_FLAGS']}) & {(1 << fl['FAULT_LATCHED']) | 0x7F00}) = 0;
    }}
    function int yaw() {{ return Memory.peek({A['ROBOT_YAW']}); }}      // 0.1 degree
    function int gz() {{ return Memory.peek({A['ROBOT_GZ']}); }}        // 0.1 degree/s
    function int sample() {{ return Memory.peek({A['ROBOT_SAMPLE']}); }}
    function int ack() {{ return Memory.peek({A['ROBOT_ACK']}); }}
    function int age() {{ return Memory.peek({A['ROBOT_AGE']}); }}       // ms
}}
"""


def markdown():
    L = [f"# Robot link & MMIO specification (v{S.SPEC['version']})", "",
         f"> {HDR}. Status: {S.SPEC['status']}", "",
         "## Memory-mapped registers (Hack data addresses)", "",
         "| name | addr (dec) | addr (hex) | access | meaning |", "|---|---|---|---|---|"]
    for m in S.SPEC["mmio"]:
        L.append(f"| `{m['name']}` | {m['addr']} | 0x{m['addr']:04X} | {m['access']} | {m['desc']} |")
    L += ["", "Addresses 0x6006–0x600F and 0x601E–0x7FFF read 0, writes ignored. Reads never have side effects.", "",
          "## ROBOT_STATUS bits", "", "| bit | name | meaning |", "|---|---|---|"]
    for k, v in S.STATUS.items():
        L.append(f"| {v} | {k} | {S.SPEC['status_bits_desc'][k]} |")
    L += ["", "## Command ops", "", "| op | name |", "|---|---|"] + [f"| {v} | {k} |" for k, v in S.OPS.items()]
    L += ["", "## ESP flag bits (ROBOT_FLAGS low byte)", "", "| bit | name |", "|---|---|"] + \
         [f"| {v} | {k} |" for k, v in S.FLAGS.items()]
    L += ["", "## Fault codes (ROBOT_FLAGS high byte)", "", "| code | name |", "|---|---|"] + \
         [f"| {v} | {k} |" for k, v in S.FAULTS.items()]
    L += ["", "## Hack program stop reasons (turn program `reason` variable, LED[3:0])", "", "| code | name |", "|---|---|"] + \
         [f"| {v} | {k} |" for k, v in S.REASONS.items()]
    L += ["", "## Frames (little-endian, two's complement)", "",
          f"- command, FPGA→ESP, {S.CMD['length']} bytes: `{S.CMD['layout']}`",
          f"- telemetry, ESP→FPGA, {S.TEL['length']} bytes: `{S.TEL['layout']}`",
          f"- CRC: {S.SPEC['crc']['name']} poly 0x{S.SPEC['crc']['poly']:02X}, init 0, no reflection; CRC('123456789') = 0x{S.SPEC['crc']['check_123456789']:02X}",
          f"- UART {S.UART['baud']} {S.UART['format']}, idle high", "",
          "## Timing (ms)", "", "| item | value |", "|---|---|"] + [f"| {k} | {v} |" for k, v in S.TIMING.items()]
    L += ["", "## Responsibilities", "",
          "- **Hack program (FPGA)**: chooses target, direction and duty, compares yaw with the target, decides normal STOP.",
          "- **Link RTL**: serialises commands, validates telemetry (sync, type, CRC, framing, half-frame timeout), atomic snapshot, freshness/age. No control logic, never re-sends commands on its own.",
          "- **ESP32 bridge**: BMI160 sampling, bias calibration, yaw integration, PWM/DIR/relay, independent safety (lease timeout, IMU stale, max motion time, local stop). It never decides a normal stop angle.",
          "", f"Motor sign convention (H05 E-20261219-11: M1 right, M2 left): turn CCW = M1 {S.ROBOT['turn_ccw_m1_sign']:+d}, M2 {S.ROBOT['turn_ccw_m2_sign']:+d}.", ""]
    return "\n".join(L)


OUTPUTS = {
    "rtl/generated/ftnm_defs.vh": verilog,
    "firmware/romeo_bridge/main/ftnm_link_defs.h": c_header,
    "lib/Robot.jack": jack,
    "docs/ROBOT_LINK_SPEC.md": markdown,
}


def main():
    check = "--check" in sys.argv
    stale = []
    for rel, fn in OUTPUTS.items():
        path = os.path.join(S.ROOT, rel)
        text = fn()
        old = open(path, encoding="utf-8").read() if os.path.exists(path) else None
        if old != text:
            stale.append(rel)
            if not check:
                os.makedirs(os.path.dirname(path), exist_ok=True)
                with open(path, "w", encoding="utf-8", newline="\n") as f:
                    f.write(text)
    if check and stale:
        sys.exit("stale generated files: " + ", ".join(stale))
    print(("checked" if check else "generated") + ": " + (", ".join(stale) if stale else "all up to date"))


if __name__ == "__main__":
    main()
