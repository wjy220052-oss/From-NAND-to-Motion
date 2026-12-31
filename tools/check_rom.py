#!/usr/bin/env python3
"""Prove that the program ROM of a routed design holds exactly the .hack file.   python tools/check_rom.py <bitstream name>
Reads build/bit/<name>/routed.dcp with Vivado (no hardware), rebuilds all 32768 words from the 16 one-bit RAMB36E1 (cell ..._0_<bit>) and
compares them with artifacts/bitstreams/<name>/<name>.hack; words after the program must be 0."""
import os
import re
import subprocess
import sys
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
VIV = os.environ.get("VIVADO_BAT", r"D:\Xilinx\2026.1\Vivado\bin\vivado.bat")
name = sys.argv[1]
w = os.path.join(ROOT, "build", "bit", name)
out = os.path.join(w, "rom_dump.txt")
r = subprocess.run([VIV, "-mode", "batch", "-nojournal", "-nolog", "-notrace", "-source", os.path.join(ROOT, "scripts", "rom_dump.tcl"),
                    "-tclargs", os.path.join(w, "routed.dcp"), out], cwd=w, capture_output=True, text=True)
if r.returncode:
    sys.exit(r.stdout[-1500:] + r.stderr)
bits, cur = {}, None
for line in open(out):
    k, v = line.split(None, 1)
    if k == "CELL":
        m = re.search(r"rom_q_reg_0_(\d+)\b", v)
        if not m or "READ_WIDTH_A=1 " not in v:
            sys.exit("unexpected ROM layout: " + v)
        cur = bits.setdefault(int(m[1]), [])
    else:
        cur.append(int(re.sub(r"256'h", "", v.strip()), 16))
assert sorted(bits) == list(range(16)) and all(len(x) == 128 for x in bits.values()), "ROM cells missing"
rom = [sum((bits[b][a >> 8] >> (a & 255) & 1) << b for b in range(16)) for a in range(32768)]
hack = [int(x, 2) for x in open(os.path.join(ROOT, "artifacts", "bitstreams", name, name + ".hack")).read().split()]
bad = [a for a in range(32768) if rom[a] != (hack[a] if a < len(hack) else 0)]
print(f"{name}: {len(hack)} program words, {32768 - len(hack)} zero words, mismatches {len(bad)}" + (f", first at {bad[0]}" if bad else ""))
print("RESULT:", "PASS" if not bad else "FAIL")
sys.exit(1 if bad else 0)
