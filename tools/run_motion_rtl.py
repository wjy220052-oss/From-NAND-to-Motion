#!/usr/bin/env python3
"""Motion Language machine code on the RTL CPU (Vivado xsim, sim/tb_hack.v).

For every programs/motion/*.mo with EXPECT-SCREEN lines:
  motionc -> VM -> user's VM translator -> hackasm  ->  rom.mem
  run to Sys.init$HALT on the reference model to get the instruction count N,
  run N commits on the RTL, require the per-instruction traces to be identical,
  rebuild the OLED text from the RTL trace's memory writes and check EXPECT-SCREEN / EXPECT-SEG.
ALL RESULTS ARE RTL SIMULATION. Report: artifacts/sim/motion_rtl_report.txt
"""
import glob
import os
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "tools"))
sys.path.insert(0, ROOT)
import run_sim  # noqa: E402
from motion import harness as H  # noqa: E402
from motion.oled_text import OledText  # noqa: E402


def main():
    t0 = time.time()
    run_sim.compile_rtl()
    lines, ok_all = [], True
    for path in sorted(glob.glob(os.path.join(ROOT, "programs", "motion", "*.mo"))):
        scr, seg = H.expectations(path)
        if not scr:
            continue
        name = os.path.basename(path)
        words, syms, _ = H.build([path])
        ref_run = H.Run(words, syms).until_halt()
        n = ref_run.cpu.steps
        rtl, final = run_sim.run_rtl(words, n, stall=0)
        ref, _ = run_sim.run_ref(words, n)
        same = rtl == ref
        oled = OledText()
        for t in rtl:
            pc, ir, we, addr, wdata = t.split()[:5]
            if we == "1":
                oled.write(int(addr, 16), int(wdata, 16))
        got = oled.lines()
        bad = [f"row {k}: {got[k]!r} != {v!r}" for k, v in scr.items() if got[k] != v]
        if seg is not None and final[("SEG", None)] != seg:
            bad.append(f"SEG {final[('SEG', None)]:#06x} != {seg:#06x}")
        ok = same and not bad
        ok_all &= ok
        lines.append(f"[{'PASS' if ok else 'FAIL'}] {name}: {len(words)} ROM words, {n} instructions on RTL, "
                     f"trace {'==' if same else '!='} reference model, OLED text from RTL writes "
                     f"{'as expected' if not bad else 'WRONG'}")
        lines += ["    " + b for b in bad]
    text = (f"Motion Language programs on the RTL Hack CPU (xsim) {time.strftime('%Y-%m-%d %H:%M:%S')}\n"
            "RTL SIMULATION. Screen text reconstructed from the CPU's memory writes to 0x6020-0x6024.\n"
            + "\n".join(lines) + f"\nRESULT: {'ALL PASS' if ok_all else 'FAILURES'}  ({time.time() - t0:.0f} s)\n")
    print(text)
    os.makedirs(os.path.join(ROOT, "artifacts", "sim"), exist_ok=True)
    with open(os.path.join(ROOT, "artifacts", "sim", "motion_rtl_report.txt"), "w", newline="\n") as f:
        f.write(text)
    sys.exit(0 if ok_all else 1)


if __name__ == "__main__":
    main()
