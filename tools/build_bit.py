#!/usr/bin/env python3
"""Assemble a Hack program and build an EGo1 bitstream with it in ROM.

Usage: python tools/build_bit.py programs/t07_board_demo.asm [--name demo]
Outputs: artifacts/bitstreams/<name>/  (ego1_hack.bit, program .asm/.hack,
         Vivado reports, MANIFEST.txt with SHA-256 of every input/output)
The bitstream is for volatile JTAG programming; this script never touches the
board or its configuration flash.
"""
import argparse
import hashlib
import os
import shutil
import subprocess
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "tools"))
import hackasm  # noqa: E402
from run_sim import write_rom  # noqa: E402

VIVADO_BIN = os.environ.get("VIVADO_BIN", r"D:\Xilinx\2026.1\Vivado\bin")
RTL = ["rtl/hack_alu.v", "rtl/hack_cpu.v", "rtl/uart_tx.v", "rtl/uart_rx.v", "rtl/robot_link.v",
       "rtl/generated/ftnm_defs.vh", "rtl/hack_memory.v", "rtl/hack_computer.v",
       "board/debounce.v", "board/seg7_scan.v", "board/ego1_top.v", "board/ego1_tops.v", "board/ego1.xdc", "board/ego1_link.xdc",
       "scripts/build_ego1.tcl", "spec/robot_link.json"]
RTL_V11 = ["rtl/v11/i2c_master.v", "rtl/v11/i2c_master_v2.v", "rtl/v11/font5x7_rom.v", "rtl/v11/oled_console.v", "board/ego1_tops_v11.v",
           "board/oled_test_top.v", "board/oled_test_text.vh", "board/oled_diag_top.v", "board/i2c_scan_top.v", "board/pin_static_top.v", "board/i2c_min_top.v", "board/ego1_top_v11log.v", "board/ego1_pclog.xdc", "board/flash_regs_top.v", "board/flash_regs.xdc", "board/ego1_oled.xdc", "scripts/build_ego1_v11.tcl",
           "spec/oled_mmio.json"]
V11_TOPS = ("ego1_top_v11", "oled_test_top", "oled_diag_top", "i2c_scan_top", "pin_static_top", "i2c_min_top", "ego1_top_v11log", "flash_regs_top")


def sha(path):
    with open(path, "rb") as f:
        return hashlib.sha256(f.read()).hexdigest()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("asm")
    ap.add_argument("--name")
    ap.add_argument("--top", default="ego1_top", choices=["ego1_top", "ego1_top_link", *V11_TOPS])
    ap.add_argument("--oled-addr", default="3C", choices=["3C", "3D"], help="V1.1: OLED I2C address (hex)")
    ap.add_argument("--oled-cp", default="12", choices=["12", "14"], help="V1.1: SSD1312 charge pump byte (hex)")
    ap.add_argument("--oled-flip", default="0", choices=["0", "1"], help="V1.1: display orientation")
    ap.add_argument("--oled-drive", default="16", choices=["4", "8", "12", "16"],
                    help="V1.1: DRIVE (mA) of the open-drain OLED SCL/SDA pins (XDC: 16, frozen)")
    ap.add_argument("--oled-qdiv", type=int, help="V1.1 oled_test_top: I2C quarter-bit clocks (250 = 100 kHz, 2500 = 10 kHz)")
    ap.add_argument("--i2c-v1", action="store_true", help="V1.1 oled_test_top: ORIGINAL engine (diagnostics only)")
    ap.add_argument("--no-bitstream", action="store_true")
    ap.add_argument("--flash-image", action="store_true",
                    help="compressed bitstream + SPI flash image (.mcs/.bin) for standalone boot; never writes the flash")
    a = ap.parse_args()
    name = a.name or os.path.splitext(os.path.basename(a.asm))[0]
    work = os.path.join(ROOT, "build", "bit", name)
    out = os.path.join(ROOT, "artifacts", "bitstreams", name)
    os.makedirs(work, exist_ok=True)
    os.makedirs(out, exist_ok=True)

    hack = os.path.join(out, name + ".hack")
    if a.asm == "none":                     # OLED standalone test: no Hack program
        words, src_asm = [], ""
    elif a.asm.endswith(".hack"):           # prebuilt program, e.g. from jack_build.py / motion_build.py
        with open(a.asm) as f:
            words = [l.strip() for l in f if l.strip()]
        src_asm = a.asm[:-5] + ".asm"
    else:
        with open(a.asm, encoding="utf-8") as f:
            words, _ = hackasm.assemble(f.read())
        src_asm = a.asm
    with open(hack, "w", newline="\n") as f:
        f.write("\n".join(words) + "\n")
    if os.path.exists(src_asm):
        shutil.copy(src_asm, os.path.join(out, name + ".asm"))
    # V1.1: Motion Language build -> keep the whole chain as evidence (sources, VM, report, trace)
    mreport = os.path.join(os.path.dirname(os.path.abspath(a.asm)), "build_report.txt")
    if a.asm.endswith(".hack") and os.path.exists(mreport):
        ev = os.path.join(out, "motion_chain")
        shutil.rmtree(ev, ignore_errors=True)
        os.makedirs(ev)
        shutil.copy(mreport, ev)
        bdir = os.path.dirname(os.path.abspath(a.asm))
        shutil.copytree(os.path.join(bdir, "vm"), os.path.join(ev, "vm"))
        for f in os.listdir(bdir):
            if f.endswith(".trace.json"):
                shutil.copy(os.path.join(bdir, f), ev)
        for line in open(mreport):
            if line.startswith("source sha256"):
                rel = line.split()[-1]
                srcp = os.path.join(ROOT, "motion", rel) if rel.startswith("std/") else os.path.join(ROOT, rel)
                if os.path.exists(srcp):
                    dst = os.path.join(ev, "src", rel)
                    os.makedirs(os.path.dirname(dst), exist_ok=True)
                    shutil.copy(srcp, dst)
    rom = os.path.join(work, "rom.mem")
    write_rom(words, rom)
    print(f"{name}: {len(words)} instructions")

    t0 = time.time()
    opt = " nobit" if a.no_bitstream else " flash" if a.flash_image else ""
    if a.top in V11_TOPS:
        tcl = os.path.join(ROOT, "scripts", "build_ego1_v11.tcl")
        cmd = (f'"{VIVADO_BIN}\\vivado.bat" -mode batch -nojournal -log vivado.log -source "{tcl}" -tclargs '
               f'"{ROOT}" "{rom}" "{work}" {a.top} {a.oled_addr} {a.oled_cp} {a.oled_flip}{opt}')
    else:
        tcl = os.path.join(ROOT, "scripts", "build_ego1.tcl")
        cmd = (f'"{VIVADO_BIN}\\vivado.bat" -mode batch -nojournal -log vivado.log '
               f'-source "{tcl}" -tclargs "{ROOT}" "{rom}" "{work}" {a.top}' + opt)
    env = dict(os.environ)
    if a.top in V11_TOPS and a.oled_drive != "16":
        env["FTNM_OLED_DRIVE"] = a.oled_drive
    if a.oled_qdiv:
        env["FTNM_OLED_QDIV"] = str(a.oled_qdiv)
    if a.i2c_v1:
        env["FTNM_I2C_V2"] = "0"
    r = subprocess.run(cmd, cwd=work, shell=True, env=env)
    shutil.copy(os.path.join(work, "vivado.log"), os.path.join(out, "vivado.log.txt"))
    bit = os.path.join(work, "ego1_hack.bit")
    if os.path.exists(bit) and a.no_bitstream:
        os.remove(bit)
    if r.returncode != 0 or (not a.no_bitstream and not os.path.exists(bit)):
        sys.exit(f"Vivado build FAILED (see {work}\\vivado.log)")
    for f in (["ego1_hack.bit"] if not a.no_bitstream else []) + ["utilization.rpt", "utilization_hier.rpt", "timing_summary.rpt",
              "drc.rpt", "methodology.rpt", "io.rpt", "ram_utilization.rpt",
              "post_synth_utilization.rpt", "summary.txt"] + \
            (["ego1_hack_flash.mcs", "ego1_hack_flash.bin", "ego1_hack_flash.prm"] if a.flash_image else []):
        if os.path.exists(os.path.join(work, f)):
            shutil.copy(os.path.join(work, f), os.path.join(out, f))

    lines = [f"build {name}  {time.strftime('%Y-%m-%d %H:%M:%S')}  ({time.time() - t0:.0f} s)",
             f"program words {len(words)}", ""]
    with open(os.path.join(work, "summary.txt")) as f:
        lines += [l.strip() for l in f]
    lines.append("")
    git = subprocess.run("git rev-parse --short HEAD", cwd=ROOT, shell=True,
                         capture_output=True, text=True).stdout.strip() or "(no commit)"
    dirty = subprocess.run("git status --porcelain rtl board scripts motion programs", cwd=ROOT, shell=True,
                           capture_output=True, text=True).stdout.strip()
    lines.append(f"git {git}{' +uncommitted changes' if dirty else ''}")
    for p in RTL + (RTL_V11 if a.top in V11_TOPS else []):
        lines.append(f"{sha(os.path.join(ROOT, p))}  {p}")
    lines.append(f"{sha(hack)}  {name}.hack")
    lines.insert(2, f"top {a.top}{'  (no bitstream: evaluation only)' if a.no_bitstream else ''}"
                    + (f"  OLED addr=0x{a.oled_addr} cp=0x{a.oled_cp} flip={a.oled_flip}" if a.top in V11_TOPS else ""))
    if not a.no_bitstream:
        lines.append(f"{sha(os.path.join(out, 'ego1_hack.bit'))}  ego1_hack.bit")
    if a.flash_image:
        lines.append(f"{sha(os.path.join(out, 'ego1_hack_flash.mcs'))}  ego1_hack_flash.mcs  (SPI flash image, NOT written)")
    with open(os.path.join(out, "MANIFEST.txt"), "w", newline="\n") as f:
        f.write("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
