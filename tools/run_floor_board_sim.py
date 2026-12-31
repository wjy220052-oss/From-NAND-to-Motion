#!/usr/bin/env python3
"""Board-level RTL simulation (sim/tb_floor_board.v) of floor_cal: real top, real ROM, real UART frames and clocks.  SIMULATION.
  python tools/run_floor_board_sim.py <file.hack>        (slow: about 10 minutes for 2.5 s of board time)
Setting: one left turn of 90 deg, T = 140 ms, correction off. The scripted Romeo turns at 100 deg/s while it is driven and stops at once, so the motors
must be switched off 14 deg plus the age of the telemetry before the target: final yaw 74..80 deg.
  ... <final_demo.hack> --demo      one straight leg of 600 ms instead. The script turns the robot 2 deg per telemetry frame towards the slower wheel, so
the heading hold must keep the yaw near 0; both duties at most 160, relay phase with duty 1, two STOP frames, END COMPLETE (about 15 minutes)."""
import os
import re
import shutil
import subprocess
import sys
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "tools"))
from run_sim import RTL_FILES, VIVADO_BIN, sh, write_rom  # noqa: E402
EXTRA = ["rtl/v11/i2c_master.v", "rtl/v11/i2c_master_v2.v", "rtl/v11/font5x7_rom.v", "rtl/v11/oled_console.v", "board/debounce.v",
         "board/seg7_scan.v", "board/ego1_top.v", "board/ego1_tops_v11.v", "board/ego1_top_v11log.v", "sim/tb_floor_board.v"]
DEMO = "--demo" in sys.argv
W = [os.path.join(ROOT, "build", "sim_fbdemo" if DEMO else "sim_fb0")]
for w in W:
    shutil.rmtree(w, ignore_errors=True)
os.makedirs(W[0])
write_rom([l.strip() for l in open(sys.argv[1]) if l.strip()], os.path.join(W[0], "rom.mem"))
sh(f'"{VIVADO_BIN}\\xvlog.bat" -i "{ROOT}/rtl" -i "{ROOT}/board" ' + " ".join(f'"{ROOT}/{f}"' for f in RTL_FILES + EXTRA), W[0])
sh(f'"{VIVADO_BIN}\\xelab.bat" tb_floor_board -s tb_fb -debug off', W[0])
cmd = f'"{VIVADO_BIN}\\xsim.bat" tb_fb -R -testplusarg \\"SW={2 if DEMO else 66}\\" -testplusarg \\"THR=2000\\" -testplusarg \\"TMAX={5000 if DEMO else 2600}\\"'
out = subprocess.run(cmd, cwd=W[0], shell=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True).stdout
m = re.search(r"RESULT .*", out)
r = dict(re.findall(r"(\w+)=(-?\w+)", m[0])) if m else {}
print("complete run:", m[0] if m else out[-300:])
ok = ((r.get("arms"), r.get("zeros"), r.get("stops"), r.get("other"), r.get("m1"), r.get("m2")) == ("1", "1", "2", "0", "160", "-160")
      and 740 <= int(r.get("yaw", 0)) <= 800 and r.get("led", "")[:1] == "4")
if DEMO:
    ok = ((r.get("arms"), r.get("zeros"), r.get("stops"), r.get("other"), r.get("led"), r.get("mirror_err")) == ("1", "1", "2", "0", "4001", "0")
          and abs(int(r.get("yaw", 999))) <= 60 and 0 < int(r.get("m1", 0)) <= 160 and 0 < int(r.get("m2", 0)) <= 160)
print("RESULT:", "PASS" if ok else "FAIL")
sys.exit(0 if ok else 1)
