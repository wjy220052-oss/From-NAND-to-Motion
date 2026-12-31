#!/usr/bin/env python3
"""RTL simulation regression for the Hack computer (Vivado xsim).

For every programs/t*.asm and a set of random fuzz programs:
  1. assemble -> padded rom.mem
  2. run sim/tb_hack.v in xsim (+N commits, optionally with random stalls)
  3. run tools/hackemu.py reference model for the same N instructions
  4. require the two per-instruction traces to be identical
  5. check '// EXPECT' lines (hand-derived values) against the RTL final state

Usage: python tools/run_sim.py [--fuzz N] [--keep]
Exit code 0 only if every check passes. Summary -> artifacts/sim/sim_report.txt
"""
import argparse
import os
import random
import re
import shutil
import subprocess
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "tools"))
import hackasm  # noqa: E402
import hackemu  # noqa: E402

VIVADO_BIN = os.environ.get("VIVADO_BIN", r"D:\Xilinx\2026.1\Vivado\bin")
SIMDIR = os.path.join(ROOT, "build", "sim")
RTL_FILES = ["rtl/hack_alu.v", "rtl/hack_cpu.v", "rtl/uart_tx.v", "rtl/uart_rx.v", "rtl/robot_link.v",
             "rtl/hack_memory.v", "rtl/hack_computer.v"]
REG_NAMES = {"LED": "led", "SEG": "seg"}


def sh(cmd, cwd):
    r = subprocess.run(cmd, cwd=cwd, shell=True, capture_output=True, text=True)
    if r.returncode != 0:
        print(r.stdout[-4000:], r.stderr[-4000:])
        raise SystemExit(f"command failed: {cmd}")
    return r.stdout


def write_rom(words, path):
    if len(words) > 32768:
        raise SystemExit("program too large")
    with open(path, "w", newline="\n") as f:
        for w in words:
            assert len(w) == 16 and set(w) <= {"0", "1"}
            f.write(w + "\n")
        f.write(("0" * 16 + "\n") * (32768 - len(words)))


def compile_rtl():
    os.makedirs(SIMDIR, exist_ok=True)
    srcs = " ".join(f'"{os.path.join(ROOT, p)}"' for p in
                    RTL_FILES + ["sim/tb_hack.v"])
    sh(f'"{VIVADO_BIN}\\xvlog.bat" -i "{os.path.join(ROOT, "rtl")}" {srcs}', SIMDIR)
    sh(f'"{VIVADO_BIN}\\xelab.bat" tb_hack -s tb_snap -debug off', SIMDIR)


def run_rtl(words, n, stall, ram_init=None):
    """ram_init: optional dict {address: value} preloaded into RAM16K."""
    write_rom(words, os.path.join(SIMDIR, "rom.mem"))
    extra = ""
    if ram_init:
        img = [0] * 16384
        for k, v in ram_init.items():
            img[k] = v & 0xFFFF
        with open(os.path.join(SIMDIR, "ram_init.mem"), "w", newline="\n") as f:
            f.write("".join(f"{v:04x}\n" for v in img))
        extra = " -testplusarg RAMINIT"
    for f in ("trace.txt", "final.txt"):
        p = os.path.join(SIMDIR, f)
        if os.path.exists(p):
            os.remove(p)
    sh(f'"{VIVADO_BIN}\\xsim.bat" tb_snap -R -testplusarg \"N={n}\" -testplusarg \"STALL={stall}\"{extra}', SIMDIR)
    with open(os.path.join(SIMDIR, "trace.txt")) as f:
        trace = [l.strip() for l in f if l.strip()]
    final = {}
    with open(os.path.join(SIMDIR, "final.txt")) as f:
        for l in f:
            p = l.split()
            if p[0] == "RAM":
                final[("RAM", int(p[1]))] = int(p[2], 16)
            else:
                final[(p[0], None)] = int(p[1], 16)
    return trace, final


def run_ref(words, n, ram_init=None):
    h = hackemu.Hack([int(w, 2) for w in words], sw=0x1234)
    for k, v in (ram_init or {}).items():
        h.ram[k] = v & 0xFFFF
    return [h.step() for _ in range(n)], h


def parse_meta(text):
    n = int(re.search(r"//\s*RUN\s+(\d+)", text).group(1))
    exp = []
    for m in re.finditer(r"//\s*EXPECT\s+(RAM\[(\d+)\]|LED|SEG)\s*=\s*(-?(?:0x[0-9a-fA-F]+|\d+))", text):
        key = ("RAM", int(m.group(2))) if m.group(2) else (m.group(1), None)
        exp.append((key, int(m.group(3), 0) & 0xFFFF, m.group(0)))
    return n, exp


def compare(name, rtl, ref, log):
    if rtl == ref:
        return True
    for i, (a, b) in enumerate(zip(rtl, ref)):
        if a != b:
            log.append(f"  {name}: first mismatch at commit {i}\n    rtl {a}\n    ref {b}")
            return False
    log.append(f"  {name}: length differs rtl={len(rtl)} ref={len(ref)}")
    return False


def fuzz_program(seed, length=256):
    rnd = random.Random(seed)
    out = []
    # 0x6010-0x601F (robot link) is excluded: its TX_BUSY timing is cycle-accurate,
    # not instruction-accurate; it has its own testbenches (sim/tb_robot_link.v).
    addrs = list(range(0, 40)) + [0x4000, 0x4001, 0x5FFF, 0x6000, 0x6001, 0x6002,
                                  0x6003, 0x6004, 0x6005, 0x6006, 0x6020, 0x7FFF]
    for _ in range(length):
        r = rnd.random()
        if r < 0.35:
            v = rnd.choice(addrs) if rnd.random() < 0.6 else rnd.randrange(0, 32768)
            if rnd.random() < 0.3:
                v = rnd.randrange(0, length)          # plausible jump target
            out.append(format(v, "016b"))
        else:
            acomp = rnd.randrange(0, 128)               # all 128 a+comp combinations
            dest = rnd.randrange(0, 8)
            jump = rnd.randrange(0, 8) if rnd.random() < 0.15 else 0
            out.append("111" + format(acomp, "07b") + format(dest, "03b") + format(jump, "03b"))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--fuzz", type=int, default=8, help="number of random programs")
    ap.add_argument("--fuzz-n", type=int, default=3000, help="commits per fuzz program")
    a = ap.parse_args()

    t0 = time.time()
    log, ok_all = [], True
    print("compiling RTL with xvlog/xelab ...")
    compile_rtl()

    # golden encoding check for the assembler (course Add.hack machine code)
    golden_add = ["0000000000000010", "1110110000010000", "0000000000000011",
                  "1110000010010000", "0000000000000000", "1110001100001000"]
    with open(os.path.join(ROOT, "programs", "t01_add.asm")) as f:
        w, _ = hackasm.assemble(f.read())
    g = w == golden_add
    ok_all &= g
    log.append(f"[{'PASS' if g else 'FAIL'}] assembler: t01_add.asm == course Add.hack encoding")

    progs = sorted(p for p in os.listdir(os.path.join(ROOT, "programs")) if re.match(r"t\d+_.*\.asm$", p))
    for p in progs:
        with open(os.path.join(ROOT, "programs", p), encoding="utf-8") as f:
            text = f.read()
        words, _ = hackasm.assemble(text)
        n, exp = parse_meta(text)
        for stall in (0, 1):
            rtl, final = run_rtl(words, n, stall)
            ref, h = run_ref(words, n)
            ok = compare(f"{p} stall={stall}", rtl, ref, log)
            bad = []
            for key, val, src in exp:
                got = final[key]
                refv = h.ram[key[1]] if key[0] == "RAM" else getattr(h, REG_NAMES[key[0]])
                if got != val or refv != val:
                    bad.append(f"{src.strip()} -> rtl={got:#06x} ref={refv:#06x}")
            ok = ok and not bad
            ok_all &= ok
            log.append(f"[{'PASS' if ok else 'FAIL'}] {p} stall={stall}: {n} commits, "
                       f"trace {'==' if rtl == ref else '!='} reference, {len(exp) - len(bad)}/{len(exp)} EXPECT")
            log.extend("    " + b for b in bad)

    for s in range(a.fuzz):
        # regenerate deterministically until the program never touches the link window
        sub = 0
        while True:
            words = fuzz_program(1000 + s + 100000 * sub)
            _, hh = run_ref(words, a.fuzz_n)
            if not hh.touched_link:
                break
            sub += 1
        stall = s % 2
        rtl, _ = run_rtl(words, a.fuzz_n, stall)
        ref, _ = run_ref(words, a.fuzz_n)
        ok = compare(f"fuzz seed={1000 + s}", rtl, ref, log)
        ok_all &= ok
        log.append(f"[{'PASS' if ok else 'FAIL'}] fuzz seed={1000 + s} stall={stall}: "
                   f"{a.fuzz_n} commits, trace {'==' if ok else '!='} reference")

    summary = (f"Hack RTL simulation regression (Vivado xsim) {time.strftime('%Y-%m-%d %H:%M:%S')}\n"
               + "\n".join(log) + f"\nRESULT: {'ALL PASS' if ok_all else 'FAILURES'}"
               + f"  ({time.time() - t0:.0f} s)\n")
    print(summary)
    os.makedirs(os.path.join(ROOT, "artifacts", "sim"), exist_ok=True)
    with open(os.path.join(ROOT, "artifacts", "sim", "sim_report.txt"), "w", newline="\n") as f:
        f.write(summary)
    sys.exit(0 if ok_all else 1)


if __name__ == "__main__":
    main()
