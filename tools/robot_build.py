#!/usr/bin/env python3
"""Assemble a robot program with spec symbols + turn parameters.

  python tools/robot_build.py --target 90 --speed 100 [--lead 0] [-o out.hack]

The target angle, direction, speed etc. become assembler constants in
programs/robot/turn.asm, so a different target = a different Hack program,
with the ESP32 firmware unchanged.
"""
import argparse
import hashlib
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ftnm_spec as S  # noqa: E402
import hackasm  # noqa: E402

TURN_ASM = os.path.join(S.ROOT, "programs", "robot", "turn.asm")


DEFAULT_SEQUENCE = "T+90,P1000,T0,P1000,T-90,P1000,T0,P1000,F800,P800,B800"
SEQ_BASE = 1024
OPCODES = {"T": 1, "P": 2, "F": 3, "B": 4}


def parse_sequence(text):
    """'T+90,P1000,F800' -> [(1, 900), (2, 1000), (3, 800), (0, 0)]  (T in degrees, P/F/B in ms)."""
    steps = []
    for item in text.replace(" ", "").split(","):
        op, val = item[0].upper(), item[1:]
        if op not in OPCODES:
            raise ValueError(f"bad step {item!r}")
        v = int(round(float(val) * 10)) if op == "T" else int(val)
        if op == "T" and abs(v) > 3600:
            raise ValueError("turn target must be within +/-360 deg")
        if op in "FB" and not 0 < v <= 1500:
            raise ValueError("straight moves limited to 1..1500 ms (ESP max continuous motion is 2 s)")
        if op == "P" and not 0 < v <= 10000:
            raise ValueError("pause 1..10000 ms")
        steps.append((OPCODES[op], v))
    return steps + [(0, 0)]


def sequence_init_asm(steps, base=SEQ_BASE):
    out = []
    for i, (op, arg) in enumerate(steps):
        for j, v in enumerate((op, arg)):
            out += [f"    @{abs(v)}", "    D=-A" if v < 0 else "    D=A", f"    @{base + 2 * i + j}", "    M=D"]
    return "\n".join(out)


def turn_params(target_deg, speed, lead_deg=0.0, period_ms=None, limit_ms=4000, param_from_sw=0, stage_ms=400,
                fspeed=90, sequence=None):
    """speed 0 = observation mode (DRIVE 0/0 keeps the protocol alive, wheels never driven;
    the robot is turned by hand, the Hack program still decides STOP)."""
    t = int(round(target_deg * 10))
    if not 0 <= speed <= S.LIMITS["duty_max"]:
        raise ValueError("speed out of range")
    if t == 0 or abs(t) > 3000:
        raise ValueError("target must be non-zero and within +/-300 deg")
    return {
        "TARGET_ABS": abs(t), "DIR_CW": 1 if t < 0 else 0, "SPEED": speed,
        "LEAD": int(round(lead_deg * 10)),
        "PERIOD_MS": period_ms or S.TIMING["telemetry_period"], "LIMIT_MS": limit_ms,
        "M1_CCW_NEG": 1 if S.ROBOT["turn_ccw_m1_sign"] < 0 else 0,
        "M2_CCW_NEG": 1 if S.ROBOT["turn_ccw_m2_sign"] < 0 else 0,
        "PARAM_FROM_SW": 1 if param_from_sw else 0,
        "STAGE_MS": stage_ms,
        "FSPEED": fspeed, "SEQ_BASE": SEQ_BASE,
        "M1_FWD_NEG": 1 if S.ROBOT.get("forward_m1_sign", 1) < 0 else 0,
        "M2_FWD_NEG": 1 if S.ROBOT.get("forward_m2_sign", 1) < 0 else 0,
    }


def assemble(path, params, sequence=None):
    syms = S.asm_symbols()
    syms.update(params)
    with open(path, encoding="utf-8") as f:
        text = f.read()
    if "//@@SEQUENCE_INIT@@" in text:
        text = text.replace("//@@SEQUENCE_INIT@@", sequence_init_asm(parse_sequence(sequence or DEFAULT_SEQUENCE)))
    return hackasm.assemble(text, extra_symbols=syms)


def build_turn(target_deg, speed, lead_deg=0.0, **kw):
    words, symtab = assemble(TURN_ASM, turn_params(target_deg, speed, lead_deg, **kw))
    return words, symtab


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--target", type=float, required=True, help="degrees, CCW positive")
    ap.add_argument("--speed", type=int, default=100)
    ap.add_argument("--lead", type=float, default=0.0)
    ap.add_argument("--limit-ms", type=int, default=4000)
    ap.add_argument("--param-from-sw", action="store_true")
    ap.add_argument("--stage-ms", type=int, default=400)
    ap.add_argument("--program", default="turn", help="programs/robot/<name>.asm (default turn)")
    ap.add_argument("--sequence", help=f"demo_sequence steps, default {DEFAULT_SEQUENCE!r}")
    ap.add_argument("--fspeed", type=int, default=90, help="straight-move duty for demo_sequence")
    ap.add_argument("-o", "--out")
    a = ap.parse_args()
    params = turn_params(a.target, a.speed, a.lead, limit_ms=a.limit_ms, param_from_sw=a.param_from_sw,
                         stage_ms=a.stage_ms, fspeed=a.fspeed)
    words, _ = assemble(os.path.join(S.ROOT, "programs", "robot", a.program + ".asm"), params, a.sequence)
    out = a.out or os.path.join(S.ROOT, "build", "robot", f"turn_{a.target:+g}_s{a.speed}.hack")
    os.makedirs(os.path.dirname(out), exist_ok=True)
    text = "\n".join(words) + "\n"
    with open(out, "w", newline="\n") as f:
        f.write(text)
    print(f"{out}: {len(words)} words, sha256 {hashlib.sha256(text.encode()).hexdigest()[:16]}")


if __name__ == "__main__":
    main()
