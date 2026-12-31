#!/usr/bin/env python3
"""Generate motion/std/Robot.mo (Motion Language robot-link library) from spec/robot_link.json.

  python tools/gen_motion_std.py           # write
  python tools/gen_motion_std.py --check   # exit 1 if the file is out of date
Separate from tools/gen_spec.py so the V1.0 generated files stay untouched.
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ftnm_spec as S  # noqa: E402

OUT = os.path.join(S.ROOT, "motion", "std", "Robot.mo")


def robot_mo():
    A, st, fl, op = S.ADDR, S.STATUS, S.FLAGS, S.OPS
    sgn = lambda k: "-speed" if S.ROBOT.get(k, 1) < 0 else "speed"   # noqa: E731
    ready = (1 << fl["IMU_VALID"]) | (1 << fl["CAL_OK"])
    L = ["// GENERATED from spec/robot_link.json by tools/gen_motion_std.py - DO NOT EDIT",
         "// Robot: FPGA <-> Romeo link registers for Motion Language programs.",
         "// Only moves values between the program and the memory-mapped link; every motion",
         "// decision stays in the calling Motion program (see std/Move.mo).", ""]
    for m in S.SPEC["mmio"]:
        if m["name"].startswith("ROBOT_"):
            L.append(f"const {m['name'][6:]} = {m['addr']};")
    L.append("")
    L += [f"const OP_{k} = {v};" for k, v in op.items()]
    L += [f"const REASON_{k} = {v};" for k, v in S.REASONS.items()]
    L += [f"const FAULT_{k} = {v};" for k, v in S.FAULTS.items()]
    L += [f"const SAMPLE_TIMEOUT_MS = {S.SPEC['hack_sample_timeout_ms']};",
          f"const TELEMETRY_PERIOD_MS = {S.TIMING['telemetry_period']};", ""]
    L.append(f"""// ---- commands: each call sends one frame (waits while the transmitter is busy)
fn command(op: int, m1: int, m2: int) {{
    while (peek(STATUS) & {1 << st['TX_BUSY']} != 0) {{
    }}
    poke(OP, op);
    poke(M1, m1);
    poke(M2, m2);
    poke(SEND, 1);
}}

fn stop() {{
    command(OP_STOP, 0, 0);
}}

fn drive(m1: int, m2: int) {{
    command(OP_DRIVE, m1, m2);
}}

// turn in place: speed > 0 = CCW (positive yaw), < 0 = CW; wheel signs from spec "robot"
fn turn(speed: int) {{
    command(OP_DRIVE, {sgn('turn_ccw_m1_sign')}, {sgn('turn_ccw_m2_sign')});
}}

// straight: speed > 0 = forward, < 0 = backward (open loop, no wheel encoders)
fn forward(speed: int) {{
    command(OP_DRIVE, {sgn('forward_m1_sign')}, {sgn('forward_m2_sign')});
}}

fn zero() {{
    command(OP_ZERO, 0, 0);
}}

fn arm() {{
    command(OP_ARM, 0, 0);
}}

fn clearFault() {{
    command(OP_CLEAR_FAULT, 0, 0);
}}

// ---- telemetry: refresh() copies the newest valid frame into the snapshot registers
fn refresh() {{
    poke(SNAP, 1);
}}

fn status() -> int {{
    return peek(STATUS);
}}

fn fresh() -> bool {{
    return peek(STATUS) & {1 << st['RX_FRESH']} != 0;
}}

fn everReceived() -> bool {{
    return peek(STATUS) & {1 << st['RX_EVER']} != 0;
}}

fn flags() -> int {{
    return peek(FLAGS) & 255;
}}

// ESP fault code (bits 8..14 of FLAGS)
fn fault() -> int {{
    var f = peek(FLAGS) & 0x7F00;   // / 256 by subtraction: at most 8 rounds for the defined codes, and
    var n = 0;                      // the Math library (2,700 ROM words) is not needed
    while (f > 0) {{
        f = f - 256;
        n = n + 1;
    }}
    return n;
}}

fn armed() -> bool {{
    return peek(FLAGS) & {1 << fl['ARMED']} != 0;
}}

fn imuValid() -> bool {{
    return peek(FLAGS) & {1 << fl['IMU_VALID']} != 0;
}}

fn calibrated() -> bool {{
    return peek(FLAGS) & {1 << fl['CAL_OK']} != 0;
}}

// motor output state as REPORTED by the ESP (not a measurement of wheel motion)
fn motorActive() -> bool {{
    return peek(FLAGS) & {1 << fl['MOTOR_ACTIVE']} != 0;
}}

// sensor usable: link fresh, IMU valid, calibrated, no latched fault
fn ready() -> bool {{
    if (not fresh()) {{
        return false;
    }}
    if (peek(FLAGS) & {ready} != {ready}) {{
        return false;
    }}
    return peek(FLAGS) & {(1 << fl['FAULT_LATCHED']) | 0x7F00} == 0;
}}

fn yaw() -> int {{
    return peek(YAW);           // 0.1 degree, CCW positive
}}

fn gz() -> int {{
    return peek(GZ);            // 0.1 degree/s
}}

fn sample() -> int {{
    return peek(SAMPLE);
}}

fn ack() -> int {{
    return peek(ACK);
}}

fn age() -> int {{
    return peek(AGE);           // ms since the newest valid frame (32767 = never)
}}

fn rxOk() -> int {{
    return peek(RXOK);
}}

fn rxBad() -> int {{
    return peek(RXBAD);
}}
""")
    return "\n".join(L)


def main():
    text = robot_mo()
    if "--check" in sys.argv:
        cur = open(OUT, encoding="utf-8").read() if os.path.exists(OUT) else ""
        if cur != text:
            sys.exit("motion/std/Robot.mo is out of date: run python tools/gen_motion_std.py")
        print("RESULT: PASS (motion/std/Robot.mo up to date)")
        return
    with open(OUT, "w", encoding="utf-8", newline="\n") as f:
        f.write(text)
    print("wrote", os.path.relpath(OUT, S.ROOT))


if __name__ == "__main__":
    main()
