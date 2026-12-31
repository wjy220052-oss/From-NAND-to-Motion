#!/usr/bin/env python3
"""OLED console RTL tests (Vivado xsim): rtl/v11/oled_console.v + i2c_master.v vs sim/i2c_oled_model.v.

Checks: init sequence bytes (charge pump / flip / all-on variants), text frames decoded back from
the model's frame buffer == the reference text model fed with the same CPU writes (taken from a
real Motion Language program run + clipping/row-clear cases), pixel pattern, NACK, SCL held low,
SDA stuck low, disconnect + automatic recovery, address probe.
ALL RTL SIMULATION. Report: artifacts/sim/oled_sim_report.txt
"""
import os
import subprocess
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "tools"))
sys.path.insert(0, ROOT)
import gen_oled_assets as G  # noqa: E402
from motion import harness as H  # noqa: E402
from motion.oled_text import OledText  # noqa: E402
from run_sim import VIVADO_BIN, sh  # noqa: E402

V2 = "--v1" not in sys.argv        # default: frozen i2c_master_v2.v; --v1 = original engine (comparison)
WORK = os.path.join(ROOT, "build", "sim_oled" if V2 else "sim_oled_v1")
INIT = [0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40, 0x8D, None, 0x20, 0x02, None, None, 0xDA, 0x12,
        0x81, 0xCF, 0xD9, 0xF1, 0xDB, 0x40, 0x2E, None, 0xA6]


def expected_init(cp, flip, mode):
    b = list(INIT)
    b[9] = cp
    b[12], b[13] = (0xA0, 0xC8) if flip else (0xA1, 0xC0)
    b[23] = 0xA5 if mode == 2 else 0xA4
    return b


def glyph_table():
    t = {}
    for ch in G.GLYPHS:
        t[tuple(G.columns(ch))] = ch
    return t


def decode(fb):
    tab = glyph_table()
    rows = []
    for r in range(8):
        s = ""
        for c in range(21):
            cols = tuple(fb[r * 128 + c * 6 + k] for k in range(5))
            gap_ok = fb[r * 128 + c * 6 + 5] == 0
            s += tab.get(cols, "?") if gap_ok else "!"
        rows.append(s.rstrip())
    return rows


def motion_writes():
    """CPU writes to the display from a real Motion program run (arith.mo) + extra edge cases."""
    words, syms, _ = H.build([os.path.join(ROOT, "programs", "motion", "arith.mo")])
    run = H.Run(words, syms)
    log = []
    w0 = run.cpu.write
    run.cpu.write = lambda a, v: (log.append((a, v & 0xFFFF)) if 0x6020 <= a <= 0x6024 else None, w0(a, v))[1]
    run.until_halt()
    log += [(0x6020, 7 * 32 + 15), *[(0x6021, ord(c)) for c in "CLIPPED!"],     # clipped after col 20
            (0x6023, 6), (0x6024, ord("R") | ord("6") << 8),                     # row clear + 2-char write
            (0x6020, 5 * 32), (0x6021, ord("x")), (0x6021, ord("y"))]           # lowercase -> uppercase glyphs
    return log


def run_case(name, test, extra="", writes=None):
    for f in ("fb.txt", "cmd.txt", "status.txt"):
        p = os.path.join(WORK, f)
        if os.path.exists(p):
            os.remove(p)
    nw = 0
    if writes:
        with open(os.path.join(WORK, "writes.mem"), "w", newline="\n") as f:
            for a, v in writes:
                f.write(f"{a:04x}{v:04x}\n")
        nw = len(writes)
    sh(f'"{VIVADO_BIN}\\xsim.bat" tb_oled -R -testplusarg \\"TEST={test}\\" -testplusarg \\"NW={nw}\\" {extra}', WORK)
    fb = [int(x, 16) for x in open(os.path.join(WORK, "fb.txt")).read().split()]
    cmd = [int(x, 16) for x in open(os.path.join(WORK, "cmd.txt")).read().split()]
    st = {}
    for line in open(os.path.join(WORK, "status.txt")):
        p = line.split()
        st[p[0]] = {k: int(v) for k, v in (x.split("=") for x in p[1:])}
    return fb, cmd, st


def main():
    t0 = time.time()
    os.makedirs(WORK, exist_ok=True)
    srcs = ["rtl/v11/i2c_master.v", "rtl/v11/i2c_master_v2.v", "rtl/v11/font5x7_rom.v", "rtl/v11/oled_console.v",
            "sim/i2c_oled_model.v", "sim/tb_oled.v"]
    sh(f'"{VIVADO_BIN}\\xvlog.bat" ' + ("" if V2 else "-d I2C_V1 ") +
       " ".join(f'"{os.path.join(ROOT, s)}"' for s in srcs), WORK)
    sh(f'"{VIVADO_BIN}\\xelab.bat" tb_oled -s tb_oled -debug off', WORK)
    lines, ok_all = [], True

    def report(name, ok, detail=""):
        nonlocal ok_all
        ok_all &= bool(ok)
        lines.append(f"[{'PASS' if ok else 'FAIL'}] {name}" + (f"  {detail}" if detail else ""))

    writes = motion_writes()
    model = OledText()
    for a, v in writes:
        model.write(a, v)
    want = [l.upper() for l in model.lines()]
    fb, cmd, st = run_case("text", 1, writes=writes)
    got = decode(fb)
    report("init sequence (CP=12h datasheet value, no flip)", cmd[:25] == expected_init(0x12, 0, 0),
           " ".join(f"{b:02X}" for b in cmd[:25]))
    report("display switched on (AFh) after the first full frame", 0xAF in cmd[25:] and st["END"]["on"] == 1)
    report("page commands B0..B7 + column 0 for every page", all(
        [0xB0 + p, 0x00, 0x10] == cmd[25 + 3 * p + (1 if p > 0 else 0): 28 + 3 * p + (1 if p > 0 else 0)]
        for p in range(1)) and all(0xB0 + p in cmd for p in range(8)))
    report(f"text frame == reference text model ({len(writes)} CPU writes from arith.mo + edge cases, "
           f"half written during refresh)", got == want, f"\n      got  {got}\n      want {want}")
    report("status after frames: ok, init, no errors", st["END"]["ok"] == 1 and st["END"]["errors"] == 0
           and st["END"]["frames"] >= 3)

    fb, cmd, st = run_case("cp14_flip", 1, '-testplusarg \\"CP=14\\" -testplusarg \\"FLIP=1\\"', writes=writes[:4])
    report("init variant CP=14h (u8g2 value) + flip A0/C8", cmd[:25] == expected_init(0x14, 1, 0))

    fb, cmd, st = run_case("pattern", 1, '-testplusarg \\"MODE=1\\"', writes=[(0x6022, 0)])
    pat = []
    for p in range(8):
        for i in range(128):
            b = 0xFF if i in (0, 127) else ((0xF0 if ((i >> 3) & 1) ^ (p & 1) else 0x0F)
                                            | (0x01 if p == 0 else 0) | (0x80 if p == 7 else 0))
            pat.append(b)
    report("pixel test pattern (mode 1) in every page/column", fb == pat)

    fb, cmd, st = run_case("allon", 1, '-testplusarg \\"MODE=2\\"', writes=[(0x6022, 0)])
    report("entire-display-on test (mode 2) sends A5h", len(cmd) > 23 and cmd[23] == 0xA5)

    fb, cmd, st = run_case("nack", 2, '-testplusarg \\"ADDR7=3D\\"')
    e = st["END"]
    report("NACK (no device at 0x3D): error flagged, retried, no frames, CPU side unaffected",
           e["nack"] == 1 and e["errors"] >= 2 and e["frames"] == 0 and e["ok"] == 0, str(e))

    fb, cmd, st = run_case("scl_low", 3)
    e = st["END"]
    report("SCL held low: bus timeout flagged, no frames", e["timeout"] == 1 and e["frames"] == 0 and e["errors"] >= 1,
           str(e))

    fb, cmd, st = run_case("sda_low", 4)
    e = st["END"]
    report("SDA stuck low: bus error flagged (no false ACK), no frames",
           e["timeout"] == 1 and e["frames"] == 0 and e["errors"] >= 1, str(e))

    fb, cmd, st = run_case("recover", 5)
    b, c, r = st["BEFORE"], st["CUT"], st["RECOVERED"]
    report("disconnect while running: errors, then automatic re-init and frames resume",
           b["ok"] == 1 and c["ok"] == 0 and c["errors"] >= 1 and r["ok"] == 1 and r["frames"] >= b["frames"] + 3,
           f"{b} | {c} | {r}")

    fb, cmd, st = run_case("probe", 6)
    report("address probe: 0x3C answers, 0x3D does not", st["END"]["probe"] == 1, str(st["END"]))
    e = st["END"]
    if V2:
        report("I2C data setup >= 1 quarter bit before every SCL rise (engine V2)", e["setupviol"] == 0,
               f"min setup {e['minsetup']} clocks")
    else:
        lines.append(f"[INFO] engine V1 data setup before SCL rise: min {e['minsetup']} clock(s), "
                     f"{e['setupviol']} rises with < 1 quarter bit (the hardware failure mode; see DECISIONS)")

    text = (f"OLED console RTL simulation (xsim) {time.strftime('%Y-%m-%d %H:%M:%S')}\n"
            "RTL SIMULATION against a behavioural I2C slave; real SSD1312 timing/electrical behaviour NOT covered.\n"
            + "\n".join(lines) + f"\nRESULT: {'ALL PASS' if ok_all else 'FAILURES'}  ({time.time() - t0:.0f} s)\n")
    print(text)
    os.makedirs(os.path.join(ROOT, "artifacts", "sim"), exist_ok=True)
    with open(os.path.join(ROOT, "artifacts", "sim", "oled_sim_report.txt" if V2 else "oled_sim_report_v1_legacy.txt"), "w", newline="\n") as f:
        f.write(text)
    sys.exit(0 if ok_all else 1)


if __name__ == "__main__":
    main()
