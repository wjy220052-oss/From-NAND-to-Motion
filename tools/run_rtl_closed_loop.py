#!/usr/bin/env python3
"""RTL closed loop in xsim: real hack_computer + robot_link RTL running the
assembled turn program, against the behavioural Romeo in sim/tb_closed_loop.v.
ALL DATA SIMULATED. Report: artifacts/sim/rtl_closed_loop_report.txt,
logs: artifacts/sim/rtl_closed_loop/<case>/{cl_events.csv, cl_yaw.csv}.
Usage: python tools/run_rtl_closed_loop.py
"""
import csv
import os
import re
import shutil
import sys
from concurrent.futures import ThreadPoolExecutor

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "tools"))
import ftnm_spec as S  # noqa: E402
from closed_loop import load_program  # noqa: E402
from run_sim import VIVADO_BIN, RTL_FILES, sh, write_rom  # noqa: E402

WORK = os.path.join(ROOT, "build", "sim_cl")
# name, target, speed, program (None = programs/robot/turn.asm), halt_ms, max_ms, expectation
CASES = [("rtl_turn_p90_s100", 90, 100, None, 0, 9000, "reached"),
         ("rtl_turn_n45_s100", -45, 100, None, 0, 9000, "reached"),
         ("rtl_turn_p30_s130", 30, 130, None, 0, 9000, "reached"),
         ("rtl_jack_turn_p45_s100", 45, 100, "jack:RobotTurn", 0, 9000, "reached"),
         ("rtl_cpu_paused_midturn", 90, 100, None, 1500, 3000, "paused"),
         # final demos: whole sequence as machine code on the RTL CPU (one ARM, many moves)
         ("rtl_demo_sequence_asm", 1, 120, "asm:demo_sequence", 0, 30000, "demo"),
         ("rtl_demo_jack_motion", 1, 120, "jack:RobotDemo", 0, 30000, "demo"),
         # V1.1: the Motion Language demo (motionc -> VM -> user's translator) on the RTL CPU
         ("rtl_demo_motion_language", 1, 120, "motion:robot_demo", 0, 30000, "demo"),
         ("rtl_turn_motion_language", 90, 120, "motion:turn", 0, 9000, "reached")]
OPN = {v: k for k, v in S.OPS.items()}
RSN = {v: k for k, v in S.REASONS.items()}


def main():
    os.makedirs(WORK, exist_ok=True)
    srcs = " ".join(f'"{os.path.join(ROOT, p)}"' for p in RTL_FILES + ["sim/tb_closed_loop.v"])
    sh(f'"{VIVADO_BIN}\\xvlog.bat" -i "{os.path.join(ROOT, "rtl")}" {srcs}', WORK)
    sh(f'"{VIVADO_BIN}\\xelab.bat" tb_closed_loop -s tb_cl -debug off', WORK)
    lines, ok_all = [], True
    # programs are built one after another (shared build folder), the simulations run in parallel, each in its own directory
    jobs = []
    pool = ThreadPoolExecutor(len(CASES))
    for name, target, speed, program, halt_ms, max_ms, expect in CASES:
        words, sym, _ = load_program(target, speed, 8.0 if expect == "demo" else 0.0, program)
        if program and program.startswith("motion:"):
            sym["yawstop"] = sym["yawfinal"]          # Move.1: yaw read by the program after finish()
        if sym.get("yawstop") is None:
            sym["yawstop"] = sym["reason"]
        w = f"{WORK}_{name}"
        shutil.rmtree(w, ignore_errors=True)
        shutil.copytree(WORK, w)
        write_rom(words, os.path.join(w, "rom.mem"))
        jobs.append((name, target, halt_ms, expect, w, pool.submit(sh, f'"{VIVADO_BIN}\\xsim.bat" tb_cl -R -testplusarg \\"REASON={sym["reason"]}\\" '
                 f'-testplusarg \\"YAWSTOP={sym["yawstop"]}\\" -testplusarg \\"MAXMS={max_ms}\\" '
                 f'-testplusarg \\"HALTMS={halt_ms}\\"' f' -testplusarg \\"CCWS1={S.ROBOT["turn_ccw_m1_sign"]}\\" -testplusarg \\"CCWS2={S.ROBOT["turn_ccw_m2_sign"]}\\"', w)))
    for name, target, halt_ms, expect, w, job in jobs:
        out = job.result()
        m = re.search(r"RESULT reason=(\d+) yawstop=(-?\d+) led=(\w+) seg=(-?\d+) final_true_mdeg=(-?\d+) "
                      r"armed=(\d+) fault=(\d+) t_ms=(\d+)", out)
        dst = os.path.join(ROOT, "artifacts", "sim", "rtl_closed_loop", name)
        os.makedirs(dst, exist_ok=True)
        for f in ("cl_events.csv", "cl_yaw.csv"):
            shutil.copy(os.path.join(w, f), dst)
        if not m:
            lines.append(f"[FAIL] {name}: no RESULT line")
            ok_all = False
            continue
        reason, yawstop, final = int(m.group(1)), int(m.group(2)) / 10, int(m.group(5)) / 1000
        with open(os.path.join(dst, "cl_events.csv")) as f:
            ev = list(csv.DictReader(f))
        ops = [OPN.get(int(e["op"]), e["op"]) for e in ev]
        drives = ops.count("DRIVE")
        first_stop = ops.index("STOP") if "STOP" in ops else None
        drive_after = first_stop is not None and "DRIVE" in ops[first_stop:]
        progress = yawstop if target > 0 else -yawstop
        lastcmd = int(re.search(r"LASTCMD t_ms=(\d+)", out).group(1))
        if expect == "demo":
            arms = ops.count("ARM")
            ok = (RSN.get(reason) == "TARGET_REACHED" and int(m.group(7)) == 0 and ops[-1] == "STOP"
                  and any(int(e["op"]) == S.OPS["DRIVE"] and int(e["m1"]) > 0 and int(e["m2"]) > 0 for e in ev)
                  and any(int(e["op"]) == S.OPS["DRIVE"] and int(e["m1"]) < 0 and int(e["m2"]) < 0 for e in ev))
        elif expect == "reached":
            ok = (RSN.get(reason) == "TARGET_REACHED" and progress >= abs(target) and drives >= 3
                  and not drive_after and int(m.group(7)) == 0)
        else:   # CPU paused at halt_ms: no new frame after it, robot lease stops the motors
            ok = (lastcmd <= halt_ms + 2 and int(m.group(7)) == S.FAULTS["COMM_TIMEOUT"] and drives >= 3)
        ok_all &= ok
        lines.append(f"[{'PASS' if ok else 'FAIL'}] {name}: reason={RSN.get(reason, reason)} "
                     f"hack_yaw_at_stop={yawstop:+.1f} final_true(SIM)={final:+.2f} drives={drives} "
                     f"drive_after_stop={drive_after} frames={len(ev)} last_frame_ms={lastcmd} "
                     f"robot_model_fault={m.group(7)} t_ms={m.group(8)}")
    text = ("RTL closed loop (xsim): hack_computer RTL + robot_link RTL + turn.hack vs behavioural Romeo in TB\n"
            "ALL VALUES SIMULATED; UART at 16 clocks/bit, 1 ms = 5000 clocks (time-compressed)\n"
            + "\n".join(lines) + f"\nRESULT: {'ALL PASS' if ok_all else 'FAILURES'}\n")
    print(text)
    os.makedirs(os.path.join(ROOT, "artifacts", "sim"), exist_ok=True)
    with open(os.path.join(ROOT, "artifacts", "sim", "rtl_closed_loop_report.txt"), "w", newline="\n") as f:
        f.write(text)
    sys.exit(0 if ok_all else 1)


if __name__ == "__main__":
    main()
