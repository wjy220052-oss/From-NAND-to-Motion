#!/usr/bin/env python3
"""Closed-loop SIMULATION of programs/motion/final_demo.mo: real machine code, link model, real firmware core, two-wheel plant (assumed values).
  python tools/test_final_demo.py [--only REGEX] [--program final_demo2]      about 2 minutes, 12 processes
Checked: path flown by the simulated axle, result screen == records == simulated truth, limits (duty, time, rest, reversal), every protection."""
import math
import os
import re
import sys
from concurrent.futures import ProcessPoolExecutor
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, "tools"), ROOT]
import closed_loop as cl  # noqa: E402
from motion import harness  # noqa: E402,F401  (built once per process)

PROGRAM = sys.argv[sys.argv.index("--program") + 1] if "--program" in sys.argv else "final_demo"
FIXED = PROGRAM != "final_demo"              # final_demo2: switches read at the authorisation, OFF COURSE names the wheel
HOLD_OFF, DUTY135 = 8, 128
N, Q, S, V, M = range(5)
STEPS = {N: "FRFLF", Q: "FRFRFRFR", S: "F", V: "RL", M: "FRRFLLF"}
TARGET = {N: (0, -1350, -1350, 0, 0), Q: (0, -900, -900, -1800, -1800, -2700, -2700, -3600), S: (0,), V: (-1350, 0),
          M: (0, -900, -1350, -1350, -450, 0, 0)}
RIGHT12, LEFT12 = dict(right=1.06, left=0.94), dict(right=0.94, left=1.06)
ROUGH = dict(stick=110, lag=20, scatter=0.2, bump=8.0)


def L(k):
    return k << 4


CASES = [
    # name, switches, wheel plant, faults, expectation
    ("N", N | L(4), {}, {}, "path"),
    ("N_right_stronger", N | L(4), RIGHT12, {}, "path"),
    ("N_left_stronger_dry", N | L(4), {**LEFT12, "law": "dry"}, {}, "path"),
    ("N_rough", N | L(4), {**ROUGH, **RIGHT12}, {}, "path"),
    ("N_shortest", N, LEFT12, {}, "path"),
    ("N_longest_duty135", N | L(7) | DUTY135, {**ROUGH, **LEFT12}, {}, "path"),
    ("N_with_45", M | L(4), RIGHT12, {}, "path"),
    ("square", Q | L(4), {}, {}, "path"),
    ("square_left_stronger", Q | L(4), LEFT12, {}, "path"),
    ("square_longest_rough", Q | L(7), {**ROUGH, **RIGHT12, "law": "dry"}, {}, "path"),
    ("leg", S | L(4), RIGHT12, {}, "path"),
    ("leg_no_hold_equal_wheels", S | L(4) | HOLD_OFF, dict(bump=0.0, scatter=0.0), {}, "path"),
    ("leg_no_hold_drifts", S | L(4) | HOLD_OFF, RIGHT12, {}, "drift"),
    ("turn135", V, {}, {}, "path"),
    ("turn135_rough", V, ROUGH, {}, "path"),
    ("turn135_dry_weak", V, {**ROUGH, "law": "dry", "wss": 260.0}, {}, "path"),
    ("switch_101", 5, {}, {}, "idle"),
    ("switch_111", 7 | L(7), {}, {}, "idle"),
    ("no_boot", N, {}, {"auth_presses_ms": [60000]}, "waits"),
    # protections in every phase of a leg, a blocked wheel, a robot that does not move at all
    ("cut_relay_phase", N | L(4), {}, {"cut_after_prime_ms": 60}, "fault"),
    ("cut_kick", N | L(4), {}, {"cut_after_drive_ms": 50}, "fault"),
    ("cut_cruise", N | L(4), {}, {"cut_after_cruise_ms": 200}, "fault"),
    ("boot_relay_phase", N | L(4), {}, {"boot_after_prime_ms": 60}, "fault"),
    ("boot_cruise", N | L(4), {}, {"boot_after_cruise_ms": 200}, "fault"),
    ("imu_fails_in_leg", N | L(4), {}, {"imu_fail_at_ms": 6200}, "fault"),
    ("frozen_in_leg", N | L(4), {}, {"freeze_telemetry_at_ms": 6200}, "frozen"),
    ("cpu_stops_in_leg", N | L(4), {}, {"cpu_halt_at_ms": 6200}, "halt"),
    ("s4_in_leg", N | L(4), {}, {"s4_at_ms": 6200}, "s4"),
    ("esp_reset_in_leg", N | L(4), {}, {"esp_reset_at_ms": 6200}, "reset"),
    ("left_wheel_blocked", S | L(7), dict(left=0.0), {}, "off_course"),
    ("right_wheel_blocked", S | L(7), dict(right=0.0), {}, "off_course"),
    # one wheel fails after the first leg (loose wire, seen on the floor on 2026-12-26): the turn is finished by the other wheel, the next leg stops
    ("left_dead_from_first_turn", N | L(4), dict(fail=(1, 2, 999, 1e9, 0.0)), {}, "off_course"),
    ("right_dead_from_first_turn", M | L(4), dict(fail=(0, 2, 999, 1e9, 0.0)), {}, "off_course"),
    ("square_right_dead_third_leg", Q | L(4), dict(fail=(0, 5, 999, 1e9, 0.0)), {}, "off_course"),
    ("right_late_200ms", M | L(4), dict(fail=(0, 1, 999, 200, 0.0), bump=2.0), {}, "stall"),
    # switches moved between S4 and BOOT: from the square to the N with 90 + 45, and to a setting without a program
    ("switches_moved_before_boot", Q | L(4), {}, {"switches_at_ms": [[1500, M | L(2)]], "expect_sw": M | L(2)}, "path"),
    ("switches_moved_to_none", Q | L(4), {}, {"switches_at_ms": [[1500, 6]]}, "idle_late"),
    ("switches_moved_in_run", S | L(4), {}, {"switches_at_ms": [[6000, Q]]}, "path"),
    # a second run without power-off: S4 clears PC, LEDs and the 7-segment display, not the RAM. final_demo stops at once after a square: see the audit
    ("again_after_square", Q | L(4), {}, {"again": N | L(4)}, "again"),
    ("again_square_after_square", Q | L(4), {}, {"again": Q | L(4)}, "again"),
    ("again_after_stop_in_leg_3", N | L(4), dict(fail=(0, 3, 3, 1e9, 0.0)), {"again": N | L(4)}, "again"),
    ("no_wheel_turns", V, dict(dead=159.9, wss=0.0), {}, "fault"),
]


def go(case):
    name, sw, wheels, faults, exp = case
    if exp == "again":
        faults = {"s4_at_ms": 21000, "auth_presses_ms": [2300, 23500], "switches_at_ms": [[20500, faults["again"]]]}
    s = cl.run(name, 1, 160, 0, sw=sw, program="motion:" + PROGRAM, plant={"wheels": {**dict(lag=10, scatter=0.15, bump=4.0), **wheels}}, faults=faults,
               max_s=42.0 if exp == "again" else 9.0 if exp in ("idle", "waits", "idle_late") else 14.0 if exp in ("s4", "halt", "reset") else 45.0, instr_us=0.03, skip_idle=True, write=False,
               after_ms=38000 if exp == "again" else 5600 if faults.get("expect_sw", sw) & 7 in (Q, M) else 1500)
    return name, s


def s16(v):
    return v - 65536 if v & 0x8000 else v


def runs(path):
    """Longest time with a motor on, in ms (samples every 10 ms)."""
    best = now = 0
    for p in path:
        now = now + 10 if p[4] or p[5] else 0
        best = max(best, now)
    return best


def legs(path):
    """Displacement of the axle in every driven leg (both wheels forward) up to the next turn: (length m, course deg)."""
    out, start, last = [], None, None
    for i, p in enumerate(path):
        fwd, turn = p[4] > 1 and p[5] > 1, p[4] * p[5] < -1
        if fwd and start is None:
            start = p
        if start and (turn or i == len(path) - 1):
            dx, dy = last[1] - start[1], last[2] - start[2]
            out.append((math.hypot(dx, dy), math.degrees(math.atan2(-dx, dy))))
            start = None
        last = p
    return out


def show(rec, i):
    """The row that record i must give on the display."""
    kind, target, yaw, ms, mark, extra = rec
    sec, tail = ms // 100, f"{extra // 10}.{extra % 10}" if kind == ord("F") else str(extra)
    return f"{i + 1}{chr(kind)}{'-' if target < 0 else '+'}{abs(target) // 10}>{yaw / 10:+.1f} {sec // 10}.{sec % 10}{chr(mark)}{tail}"


def judge(case, s):
    """-> (ok, text)"""
    name, sw, wheels, faults, exp = case
    sw = faults.get("expect_sw", sw)                                       # the setting that must run
    pick, k = sw & 7, sw >> 4 & 7
    ms, dia, duty = 600 + 60 * k, 848 + 85 * k, 135 if sw & 128 else 120
    cmds = s["commands"]
    drives = [c for c in cmds if c[0] == "DRIVE"]
    scr = [x.rstrip() for x in s["oled_screen_end"]]
    bad = []

    def need(what, ok):
        if not ok:
            bad.append(what)
    need("motors off at the end", s["motors_off_at_end"])
    need("duty limit", all(abs(m) <= 160 for c in drives for m in c[1:]))
    need("reversal of a turning wheel", s["rate_at_reversal"] <= 12.0)
    need("continuous motion below 1.9 s", runs(s["path"]) <= 1900 or exp == "fault")
    last_stop = max((i for i, c in enumerate(cmds) if c[0] == "STOP"), default=None)
    if exp not in ("s4", "halt", "waits", "idle", "reset", "idle_late", "again"):
        first = next(i for i, c in enumerate(cmds) if c[0] == "STOP")
        need("nothing driven after STOP", last_stop is not None and not any(c[0] == "DRIVE" for c in cmds[first:]))
    text = ""
    if exp in ("path", "drift"):
        kinds, targets = STEPS[pick], TARGET[pick]
        need("complete without fault", s["hack_reason"] == "TARGET_REACHED" and s["esp_fault"] == "NONE" and scr[7] == "END COMPLETE")
        rec = [[s16(v) for v in s["ram"][8 * i:8 * i + 6]] for i in range(len(kinds))]
        need("records", "".join(chr(r[0]) for r in rec) == kinds and tuple(r[1] for r in rec) == targets and s["steps_done"] == len(kinds))
        rows = [show(r, i) for i, r in enumerate(rec)]
        want = rows[:5] if len(rows) <= 5 else rows[5:]                 # the simulation ends while the second page is shown
        need("result rows", [x for x in scr[2:7] if x] == want and all(len(r) <= 21 for r in rows))
        need("header", re.fullmatch(rf"{'NQSVM'[pick]}[{'-' if sw & 8 else '+'}]D{duty} {ms}/{dia} T\d+", scr[0]) is not None and scr[1] == ("PHASE DONE       FD2" if FIXED else "PHASE DONE"))
        for r in rec:
            if r[0] != ord("F"):            # 'N' = five pulses used up: allowed only for the very sticky plants, the next leg corrects the heading
                need("turn inside its tolerance", chr(r[4]) == "=" and abs(r[2] - r[1]) <= 28 or
                     wheels.get("stick") and chr(r[4]) == "N" and abs(r[2] - r[1]) <= 60)
            if exp == "path" and r[0] == ord("F"):
                need("heading after a leg within 6 deg", abs(r[2] - r[1]) <= 60)
        need("final heading shown == simulated", abs(rec[-1][2] / 10 - s["true_yaw_final_deg"]) <= 1.0)
        total = sum(r[3] for r in rec) / 1000
        need("run shorter than the 30 s session", total + 1.7 <= 28)
        g = legs(s["path"])
        need("number of legs", len(g) == kinds.count("F"))
        x, y = s["path"][-1][1:3]
        if pick in (N, M) and g:
            err = math.hypot(x - g[1][0] * math.sin(math.radians(45)), y - (g[0][0] + g[2][0] - g[1][0] * math.cos(math.radians(45))))
            # the turn itself moves the axle by 1-2 cm here (right wheel starts first); in the videos of 2026-12-26 it moved 6-14 mm per turn
            need("end of the N within 6 cm", err <= 0.06)
            text = f"legs {'/'.join(f'{100 * a:.0f}' for a, _ in g)} cm, courses {'/'.join(f'{b:+.0f}' for _, b in g)}, off the ideal end {100 * err:.1f} cm, "
        elif pick == Q:
            need("square closes within 5 cm", math.hypot(x, y) <= 0.05)
            text = f"side {100 * sum(a for a, _ in g) / 4:.0f} cm, start-end {100 * math.hypot(x, y):.1f} cm, "
        elif pick == S and g:
            text = f"{100 * g[0][0]:.0f} cm, {100 * x:+.1f} cm sideways, "
            if exp == "drift":
                need("drift is visible without hold", abs(rec[0][2]) > 80)
        text += "turns " + " ".join(f"{r[2] / 10:+.1f}{chr(r[4])}{r[5]}" for r in rec if r[0] != ord("F")) + f", {total:.1f} s, longest motor time {runs(s['path'])} ms"
    elif exp == "idle":
        need("no program: never armed", not s["motors_ever_on"] and not cmds and scr[0] == "NO PROGRAM: SW2-0")
    elif exp == "idle_late":
        need("no program: authorised, disarmed at once, never driven", not s["motors_ever_on"] and not drives and s["steps_done"] == 0 and scr[0] == "NO PROGRAM: SW2-0"
             and [c[0] for c in cmds[-2:]] == ["STOP", "STOP"])
    elif exp == "again":
        second = faults["again"] & 7
        p = [q for q in s["path"] if q[0] > 21000]
        kinds = "".join(chr(s["ram"][8 * i]) for i in range(len(STEPS[second])))
        need("the second run is complete", s["hack_reason"] == "TARGET_REACHED" and scr[7] == "END COMPLETE" and s["led"] == 0x4001)
        need("records of the second run start at step 1", kinds == STEPS[second] and tuple(s16(s["ram"][8 * i + 1]) for i in range(len(kinds))) == TARGET[second])
        text = f"second run: motors on {10 * sum(1 for q in p if abs(q[4]) > 1 or abs(q[5]) > 1)} ms, " + "".join(kinds)
    elif exp == "stall":
        need("a short stall does not stop the run", s["hack_reason"] == "TARGET_REACHED" and s["esp_fault"] == "NONE")
        text = "largest heading error per leg " + " ".join(f"{s['ram'][8 * i + 5] / 10:.1f}" for i in range(7) if s["ram"][8 * i] == ord("F")) + " deg"
    elif exp == "waits":
        need("waits for BOOT", not s["motors_ever_on"] and not drives and s["seg"] == 0x0A10)
    elif exp == "fault":
        need("fault shown", s["esp_fault"] != "NONE" and s["hack_reason"] in ("ESP_FAULT", "LINK_STALE", "SENSOR_INVALID") and scr[7].startswith("STOP: ")
             and scr[1] == "PHASE STOPPED: FAULT")
        text = f"{s['esp_fault']}, {scr[7]}"
    elif exp == "frozen":
        need("frozen sensor stops", s["hack_reason"] == "SAMPLE_FROZEN" and scr[7] == "STOP: IMU FROZEN")
    elif exp == "halt":
        need("ESP stops by itself", s["esp_fault"] == "COMM_TIMEOUT")
    elif exp == "s4":
        need("new BOOT needed", s["drives_after_s4"] == 0 and s["seg"] == 0x0A10)
    elif exp == "reset":
        need("no motion after ESP reset", not s["moved_after_esp_reset"])
    elif exp == "off_course":
        side = "L" if "left" in name else "R"
        need("off course stops", s["led"] & 0xFF == 8 and scr[7] == "STOP: OFF COURSE" + (f" {side}?" if FIXED else "") and s["hack_reason"] == "?")
        done = {"left_dead_from_first_turn": 2, "right_dead_from_first_turn": 3, "square_right_dead_third_leg": None}.get(name, 0)
        need("stops in the first leg with the dead wheel", done is None or s["steps_done"] == done)
        kinds = "".join(chr(s["ram"][8 * i]) for i in range(s["steps_done"]))
        need("the finished steps are on the display", all(x[:2] == f"{i + 1 if len(kinds) <= 5 else i + 6}{k}" for i, (x, k) in enumerate(zip(scr[2:7], kinds[:5]))))
        text = f"{scr[7]} after {kinds or 'no'} finished steps"
    return not bad, text + ("  FAILED: " + ", ".join(bad) if bad else "")


def main():
    only = sys.argv[sys.argv.index("--only") + 1] if "--only" in sys.argv else "."
    cases = [c for c in CASES if re.search(only, c[0]) and (FIXED or not c[0].startswith(("switches_moved_", "again_")))]    # final_demo has these two defects: see the audit
    ok = True
    lines = ["Closed-loop SIMULATION of " + PROGRAM + " (machine code + link model + real firmware core + two-wheel plant).",
             "ALL VALUES SIMULATED: wheel speed from the user's videos, wheel difference and disturbances are assumptions."]
    with ProcessPoolExecutor(12) as ex:
        for c, (name, s) in zip(cases, ex.map(go, cases)):
            good, text = judge(c, s)
            ok &= good
            lines.append(f"[{'PASS' if good else 'FAIL'}] {name:26s} {c[4]:10s} {text}")
            print(lines[-1], flush=True)
    lines.append(f"RESULT: {'ALL PASS' if ok else 'FAILURES'} ({len(cases)} cases)")
    print(lines[-1])
    if only == ".":
        os.makedirs(os.path.join(ROOT, "artifacts", "sim"), exist_ok=True)
        with open(os.path.join(ROOT, "artifacts", "sim", PROGRAM + "_report.txt"), "w", encoding="utf-8", newline="\n") as f:
            f.write("\n".join(lines) + "\n")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
