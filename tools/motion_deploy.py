#!/usr/bin/env python3
"""One command for the M4 loop: Motion source -> compile -> simulate -> bitstream -> (optional) JTAG load.

  python tools/motion_deploy.py programs/motion/robot_demo.mo                 # source as it is on disk
  python tools/motion_deploy.py programs/motion/robot_demo.mo --set ANGLE=450 # variant, source file untouched
  ... --load                                                                  # also program the FPGA (volatile)

Steps (stops at the first failure, nothing is loaded after a failed step):
  1. tools/motion_build.py --trace            (motionc -> VM -> user's VM translator -> Hack)
  2. closed-loop simulation of the SAME program against the virtual Romeo (tools/closed_loop.py);
     must pass the 'demo' (robot_demo) or 'reached' (turn) expectation          [SIMULATION ONLY]
  3. tools/build_bit.py --top ego1_top_v11 (~5 min Vivado); --flash-image adds the SPI image
  4. --load: scripts/program_fpga.tcl          (SRAM only, never the configuration flash)
Prints the sha256 of source / machine code / bitstream so the video and the experiment record can show
that the behaviour change comes from the edited source. Wrapper only: no compiler or RTL logic here.
"""
import argparse
import hashlib
import os
import re
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "tools"))
VIVADO_BIN = os.environ.get("VIVADO_BIN", r"D:\Xilinx\2026.1\Vivado\bin")


def sha(p):
    with open(p, "rb") as f:
        return hashlib.sha256(f.read()).hexdigest()


def step(title, cmd):
    print(f"\n=== {title}\n$ {' '.join(cmd)}", flush=True)
    r = subprocess.run(cmd, cwd=ROOT)
    if r.returncode:
        sys.exit(f"STOPPED: {title} failed (exit {r.returncode}); nothing was loaded")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("source", help="programs/motion/<name>.mo")
    ap.add_argument("--set", action="append", default=[], metavar="CONST=VALUE",
                    help="build a variant with this top-level const changed (copy in build/motion_edit)")
    ap.add_argument("--name", help="bitstream name (default v11_motion_<name>[_<const><value>])")
    ap.add_argument("--load", action="store_true", help="program the FPGA over JTAG after a successful build")
    ap.add_argument("--top", default="ego1_top_v11", choices=["ego1_top_v11", "ego1_top_v11log"],
                    help="ego1_top_v11 = hardware-proven main line (default); ego1_top_v11log adds the optional telemetry mirror")
    ap.add_argument("--flash-image", action="store_true",
                    help="also write the SPI image (.mcs/.bin) of exactly this bitstream; never writes the flash")
    ap.add_argument("--no-sim", action="store_true", help="skip the closed-loop simulation gate")
    a = ap.parse_args()

    src = os.path.abspath(a.source)
    base = os.path.splitext(os.path.basename(src))[0]
    text = open(src, encoding="utf-8").read()
    suffix = ""
    for kv in a.set:
        k, v = kv.split("=")
        text, n = re.subn(rf"(?m)^const {k} = [^;]+;", f"const {k} = {v};", text)
        if n != 1:
            sys.exit(f"const {k} not found exactly once in {a.source}")
        suffix += f"_{k.lower()}{v}"
    if a.set:
        src = os.path.join(ROOT, "build", "motion_edit", f"{base}.mo")
        os.makedirs(os.path.dirname(src), exist_ok=True)
        with open(src, "w", encoding="utf-8", newline="\n") as f:
            f.write(text)
    name = a.name or f"v11_motion_{base}{suffix}"
    consts = dict(re.findall(r"(?m)^const (\w+) = ([^;]+);", text))
    print(f"program {base}  ->  bitstream {name}")
    print("constants: " + ", ".join(f"{k}={v}" for k, v in consts.items()))
    print(f"source sha256 {sha(src)}  {os.path.relpath(src, ROOT)}")

    out = os.path.join(ROOT, "build", "motion", name)
    step("1/4 compile (Motion Language chain)",
         [sys.executable, "tools/motion_build.py", src, "--trace", "--name", base, "--out", out])
    hack = os.path.join(out, base + ".hack")
    print(f"machine code sha256 {sha(hack)}")

    if not a.no_sim and base in ("final_demo", "final_demo2"):
        step("2/4 closed-loop simulation, one case (all cases: tools/test_final_demo.py)", [sys.executable, "tools/test_final_demo.py", "--program", base, "--only", "^N$"])
    elif not a.no_sim:
        import closed_loop as cl
        prog = "motion:" + base + "".join(f"@{kv}" for kv in a.set[:1])
        if len(a.set) > 1:
            sys.exit("simulation gate supports one --set; use --no-sim for more")
        expect = "demo" if "Move.finish" in text and "turnTo(0)" in text else "reached"
        target = int(consts.get("TARGET", "10")) / 10 if expect == "reached" else 1
        speed = int(consts.get("SPEED", consts.get("TURN_SPEED", "120")))
        print(f"\n=== 2/4 closed-loop simulation (virtual Romeo, SIMULATED), expectation '{expect}'", flush=True)
        if os.path.normcase(os.path.dirname(os.path.abspath(a.source))) != \
                os.path.normcase(os.path.join(ROOT, "programs", "motion")):
            print("  (program outside programs/motion: simulation skipped)")
        else:
            lead = int(consts.get("LEAD", "0")) / 10
            kw = {}
            if base == "floor_test":                      # parameters come from the switches: test 90 deg at 160
                target, speed, kw = 90, 160, {"sw": 0b11100110}
            if base == "floor_cal":                       # four turns with fine correction; checks the result screen too
                kw = dict(cl._cal(0b01001100, stick=110, lag=10, scatter=0.2))
                target, speed, expect = kw.pop("target"), kw.pop("speed"), "cal_in"
                kw.pop("program"), kw.pop("max_s")
            s = cl.run(f"deploy_{name}", target, speed, lead, program=prog, max_s=45.0, write=False, **kw)
            ok = cl.evaluate(expect, s)
            print(f"  reason={s['hack_reason']} esp_fault={s['esp_fault']} yaw_seen={s['yaw_seen']} "
                  f"steps={s.get('steps_done')} expectation '{expect}' -> {'PASS' if ok else 'FAIL'}")
            if not ok:
                sys.exit("STOPPED: simulation gate failed; nothing was built or loaded")

    step("3/4 bitstream (Vivado, ~5 min)",
         [sys.executable, "tools/build_bit.py", hack, "--name", name, "--top", a.top]
         + (["--flash-image"] if a.flash_image else []))
    bit = os.path.join(ROOT, "artifacts", "bitstreams", name, "ego1_hack.bit")
    print(f"bitstream sha256 {sha(bit)}  {os.path.relpath(bit, ROOT)}")

    if a.load:
        step("4/4 JTAG load (volatile, flash untouched)",
             [os.path.join(VIVADO_BIN, "vivado.bat"), "-mode", "batch", "-nojournal", "-nolog",
              "-source", "scripts/program_fpga.tcl", "-tclargs", bit])
    else:
        print("\n4/4 not loaded (add --load, or: python tools/session.py --bit", name, "--load ...)")
    print("\nDONE", name)


if __name__ == "__main__":
    main()
