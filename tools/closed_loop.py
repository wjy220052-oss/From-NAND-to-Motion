#!/usr/bin/env python3
"""Closed-loop SIMULATION: Hack machine code (reference CPU model) + link model
+ virtual Romeo (real firmware core via DLL + simple plant).  ALL DATA SIMULATED.

  python tools/closed_loop.py --suite            # run the scenario suite + checks
  python tools/closed_loop.py --target 90 --speed 100 --name my_run

Time base: each Hack instruction advances simulated time by --instr-us
(default 2 us, i.e. the CPU is modelled ~66x slower than the real 33 MIPS FPGA
to keep Python fast; the program is time-driven by TICK so behaviour is the same).
Outputs per run in artifacts/sim/closed_loop/<name>/:
  trace.csv     10 ms samples: time, target, true yaw (sim), firmware yaw estimate,
                Hack snapshot yaw, last command, applied PWM, relay, flags, fault, reason, pc
  events.jsonl  every command frame (with Hack PC + instruction count) and every
                telemetry frame accepted by the FPGA link
  summary.json  outcome + checks
"""
import argparse
import csv
import heapq
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ftnm_spec as S  # noqa: E402
import hackemu  # noqa: E402
from link_model import LinkModel, BYTE_US  # noqa: E402
from robot_build import build_turn  # noqa: E402
from virtual_romeo import VirtualRomeo  # noqa: E402

OUT = os.path.join(S.ROOT, "artifacts", "sim", "closed_loop")
OPN = {v: k for k, v in S.OPS.items()}
RSN = {v: k for k, v in S.REASONS.items()}
FLT = {v: k for k, v in S.FAULTS.items()}


def s16(v):
    return v - 0x10000 if v & 0x8000 else v


def load_program(target, speed, lead, program, **kw):
    """Return (words, addr dict, done(cpu) predicate)."""
    if program is None:
        words, sym = build_turn(target, speed, lead, **kw)
        addrs = {k: sym[k] for k in ("reason", "yawstop", "yawfinal", "nsent")}
        halt = sym["HALT"]
        return words, addrs, (lambda c: c.PC == halt)
    if program.startswith("jack:"):                       # Jack program built by tools/jack_build.py
        import subprocess
        import hackasm
        prog = program[5:]
        r = subprocess.run([sys.executable, os.path.join(S.ROOT, "tools", "jack_build.py"),
                            os.path.join(S.ROOT, "programs", "jack", prog)], capture_output=True, text=True)
        if r.returncode:
            raise RuntimeError(r.stdout + r.stderr)
        with open(os.path.join(S.ROOT, "build", "jack", prog, prog + ".asm")) as f:
            words, sym = hackasm.assemble(f.read(), max_rom=32768)
        if "Motion.0" in sym and "Main.0" not in sym:     # programs using lib/Motion.jack
            addrs = {"reason": sym["Motion.0"], "yawfinal": sym["Motion.1"], "nsent": sym["Motion.2"],
                     "stepsdone": sym["Motion.3"], "yawstop": None}
        else:
            addrs = {"reason": sym["Main.0"], "yawstop": sym["Main.1"], "yawfinal": sym["Main.2"], "nsent": sym["Main.3"]}
        return words, addrs, (lambda c: c.led & 16384)
    if program.startswith("motion:"):                     # Motion Language program (V1.1, tools/motion_build.py)
        sys.path.insert(0, S.ROOT)
        from motion import harness
        name, _, edit = program[7:].partition("@")          # motion:robot_demo@ANGLE=450 edits a const
        path = os.path.join(S.ROOT, "programs", "motion", name + ".mo")
        if edit:
            import re
            text = open(path, encoding="utf-8").read()
            for one in edit.split(","):                    # e.g. @ANGLE=450,PREDICT=80
                k, v = one.split("=")
                text, n = re.subn(rf"(?m)^const {k} = [^;]+;", f"const {k} = {v};", text)
                if n != 1:
                    raise ValueError(f"const {k} not found in {path}")
            path = os.path.join(S.ROOT, "build", "motion_edit", f"{name}.mo")
            os.makedirs(os.path.dirname(path), exist_ok=True)
            with open(path, "w", newline="\n") as f:
                f.write(text)
        words, sym, _ = harness.build([path])
        addrs = {"reason": sym.get("Move.0"), "yawfinal": sym.get("Move.1"), "nsent": sym.get("Move.2"),
                 "stepsdone": sym.get("Move.3"), "yawstop": None}
        return words, addrs, (lambda c: c.led & 16384)
    if program.startswith("asm:"):                        # any robot program, e.g. asm:h05_wheel_test
        import robot_build
        path = os.path.join(S.ROOT, "programs", "robot", program[4:] + ".asm")
        seq = kw.pop("sequence", None)
        params = robot_build.turn_params(target or 1, speed, lead, **kw)
        words, sym = robot_build.assemble(path, params, seq)
        addrs = {k: sym.get(k) for k in ("reason", "yawstop", "yawfinal", "nsent", "stepsdone")}
        halt = sym.get("HALT", -1)
        return words, addrs, (lambda c: c.PC == halt)
    raise ValueError(program)


def run(name, target, speed, lead=0.0, instr_us=2.0, max_s=14.0, faults=None, plant=None,
        auth_at_ms=2300, write=True, program=None, sw=0, build_kw=None, skip_idle=False, after_ms=None):
    faults = faults or {}
    words, sym, done_fn = load_program(target, speed, lead, program, **(build_kw or {}))
    cpu = hackemu.Hack([int(w, 2) for w in words], sw=sw)
    oled = None
    if program and program.startswith("motion:"):         # V1.1: capture the OLED text console
        from motion.oled_text import OledText
        oled = OledText()
        _w = cpu.write
        cpu.write = lambda addr, v: oled.write(addr, v) or _w(addr, v)

    def rd(addrs, k):
        return cpu.ram[addrs[k]] if addrs.get(k) is not None else 0
    romeo = VirtualRomeo(**(plant or {}))
    now_us = [0.0]
    ev = []                       # (t_us, seq, kind, data)
    cnt = [0]

    def push(t, kind, data=None):
        cnt[0] += 1
        heapq.heappush(ev, (t, cnt[0], kind, data))

    lat = faults.get("latency_ms", 0) * 1000
    cut = faults.get("cut_link_at_ms")
    events, rows, path = [], [], []
    lastcmd = {"seq": 0, "op": None, "m1": 0, "m2": 0}

    def link_up(t):
        return (cut is None or t < cut * 1000) and t >= faults.get("link_from_ms", 0) * 1000

    seen_phase = set()

    def on_tx(frame, t_done):
        nonlocal cut
        d = S.decode_command(frame)
        if d["op"] == S.OPS["DRIVE"] and d["m1"]:         # faults relative to the first drive / first braking frame
            phase = "prime" if abs(d["m1"]) == 1 else "drive" if abs(d["m1"]) == 160 else "cruise"
            if phase not in seen_phase:
                seen_phase.add(phase)
                if f"cut_after_{phase}_ms" in faults:
                    cut = t_done / 1000 + faults[f"cut_after_{phase}_ms"]
                if f"boot_after_{phase}_ms" in faults:
                    push(t_done + faults[f"boot_after_{phase}_ms"] * 1000, "btn", True)
                    push(t_done + faults[f"boot_after_{phase}_ms"] * 1000 + 100_000, "btn", False)
        lastcmd.update(d)
        events.append({"t_ms": round(t_done / 1000, 3), "kind": "cmd_tx", "seq": d["seq"], "op": OPN[d["op"]],
                       "m1": d["m1"], "m2": d["m2"], "hack_pc": cpu.PC, "instr": cpu.steps})
        if link_up(t_done):
            push(t_done + lat, "to_romeo", frame)

    link = LinkModel(lambda: now_us[0], on_tx)
    cpu.link = link
    tick_addr = hackemu.IO_TICK
    polled = [-1, 0, 0]
    orig_read = cpu.read

    def read(addr):                 # TICK from simulated time
        if addr == tick_addr:
            ms = int(now_us[0] // 1000)
            if skip_idle:                       # the program polls the clock in a waiting loop: go to the next millisecond at once
                gap = cpu.steps - polled[1]     # a loop: the same number of instructions between three readings in one millisecond
                if ms == polled[0] and gap == polled[2] and gap < 5000:
                    ms += 1
                    now_us[0] = ms * 1000.0
                polled[:] = [ms, cpu.steps, gap]
            return ms & 0xFFFF
        return orig_read(addr)
    cpu.read = read

    for k, period in (("physics", 1000), ("imu", 10000), ("tick", 5000), ("telemetry", 20000), ("log", 10000)):
        push(period, k, period)
    for a in ([] if faults.get("auto_auth") else faults.get("auth_presses_ms", [auth_at_ms])):  # long BOOT presses
        push(a * 1000, "btn", True)
        push((a + 1200) * 1000, "btn", False)
    if "imu_fail_at_ms" in faults:
        push(faults["imu_fail_at_ms"] * 1000, "imu_fail", None)
    if "button_stop_at_ms" in faults:
        push(faults["button_stop_at_ms"] * 1000, "btn", True)
        push((faults["button_stop_at_ms"] + 100) * 1000, "btn", False)
    for t_ms, value in faults.get("switches_at_ms", []):                                        # the operator moves the switches
        push(t_ms * 1000, "sw", value)
    halt_at = faults.get("cpu_halt_at_ms")
    s4_at = faults.get("s4_at_ms")
    corrupt = faults.get("corrupt_every")     # corrupt every Nth telemetry frame
    tel_n = 0
    frozen_frame = [None]
    op_free = [0]
    moved_after_reset = [False]
    if "esp_reset_at_ms" in faults:
        push(faults["esp_reset_at_ms"] * 1000, "esp_reset", None)
    done_at = None
    halt_pc = [-1, -1]
    max_us = max_s * 1e6
    motors_ever = False
    rev = [0, 0.0, 0]                    # last drive direction, largest true rate at a change of direction, number of changes

    while now_us[0] < max_us:
        t = now_us[0]
        while ev and ev[0][0] <= t:
            te, _, kind, data = heapq.heappop(ev)
            if kind == "physics":
                w_before = abs(romeo.w)
                ws = [(p.w, s) for p, s in zip(romeo.wheels.wheel, romeo.wheels.sign)] if romeo.wheels is not None else []
                romeo.physics(data / 1e6)
                m1, m2, _ = romeo.outputs()
                motors_ever |= (m1 != 0 or m2 != 0)
                for m, (w, sign) in zip((m1, m2), ws):     # two-wheel plant: speed of the wheel itself when its direction changes
                    if abs(m) > 1 and m * sign < 0:
                        rev[1], rev[2] = max(rev[1], w), rev[2] + 1
                if abs(m1) > 1 and not ws:
                    if rev[0] * m1 < 0:
                        rev[1], rev[2] = max(rev[1], w_before), rev[2] + 1
                    rev[0] = m1
                if (m1 or m2) and "esp_reset_at_ms" in faults and te > faults["esp_reset_at_ms"] * 1000:
                    moved_after_reset[0] = True
                push(te + data, kind, data)
            elif kind == "imu":
                romeo.imu_sample(te)
                push(te + data, kind, data)
            elif kind == "tick":
                romeo.tick(te)
                push(te + data, kind, data)
            elif kind == "telemetry":
                frame = romeo.telemetry()
                tel_n += 1
                fz = faults.get("freeze_telemetry_at_ms")
                if fz is not None:
                    if te < fz * 1000:
                        frozen_frame[0] = frame
                    elif frozen_frame[0] is not None:
                        frame = frozen_frame[0]          # ESP keeps repeating one old frame
                yo = faults.get("yaw_override")
                if yo and te >= yo[0] * 1000:
                    d = S.decode_telemetry(frame)
                    frame = S.encode_telemetry(d["ack"], d["flags"], yo[1], d["gz"], d["sample"], d["fault"])
                for t_ms, fl, ft in faults.get("flags_override", []):     # real flag/fault combinations from the logs
                    if te >= t_ms * 1000:
                        d = S.decode_telemetry(frame)
                        frame = S.encode_telemetry(d["ack"], fl, d["yaw"], d["gz"], d["sample"], ft)
                if corrupt and tel_n % corrupt == 0:
                    frame = frame[:7] + bytes([frame[7] ^ 0x40]) + frame[8:]
                t_arr = te + len(frame) * BYTE_US + lat
                if link_up(te):
                    push(t_arr, "to_fpga", frame)
                push(te + data, kind, data)
            elif kind == "to_fpga":
                before = link.good
                link.rx_bytes(frame_bytes := data, te)
                if link.good != before:
                    d = link.latest
                    events.append({"t_ms": round(te / 1000, 3), "kind": "tel_rx", "yaw": d["yaw"], "gz": d["gz"],
                                   "flags": d["flags"], "fault": FLT.get(d["fault"], d["fault"]),
                                   "ack": d["ack"], "sample": d["sample"]})
                else:
                    events.append({"t_ms": round(te / 1000, 3), "kind": "tel_rejected", "bytes": frame_bytes.hex()})
            elif kind == "to_romeo":
                romeo.rx(data, te)
            elif kind == "btn":
                romeo.button(data, te)
            elif kind == "sw":
                cpu.sw = data
            elif kind == "imu_fail":
                romeo.imu_ok = False
            elif kind == "esp_reset":                # ESP32 reboot: firmware state re-initialised
                romeo.lib.bridge_init(romeo.buf, romeo.cfg, int(te))
                events.append({"t_ms": round(te / 1000, 3), "kind": "esp_reset"})
            elif kind == "log":
                if faults.get("auto_auth") and te >= op_free[0] and (cpu.seg & 0xFF00) in (0x0A00, 0x0E00):
                    push(te + 300_000, "btn", True)           # operator reacts after 0.3 s
                    push(te + 1_500_000, "btn", False)        # holds 1.2 s
                    op_free[0] = te + 3_000_000
                m1, m2, rel = romeo.outputs()
                rows.append([round(te / 1000, 1), target, round(romeo.yaw_true, 3), romeo.yaw_est(),
                             s16(link.snap["yaw"]) / 10, OPN.get(lastcmd["op"], ""), lastcmd["m1"], lastcmd["m2"],
                             m1, m2, int(rel), romeo.flags(), FLT.get(romeo.fault(), romeo.fault()),
                             RSN.get(rd(sym, "reason"), "?"), cpu.PC])
                if romeo.wheels is not None:
                    path.append((round(te / 1000), round(romeo.wheels.x, 5), round(romeo.wheels.y, 5), round(romeo.yaw_true, 2), m1, m2))
                push(te + data, kind, data)
        if halt_at is not None and t >= halt_at * 1000:
            now_us[0] = max(now_us[0] + instr_us, ev[0][0]) if skip_idle else now_us[0] + instr_us
            continue
        if s4_at is not None and t >= s4_at * 1000:          # S4: CPU reset (PC, LED, SEG); the ESP32 keeps its state
            cpu.PC, cpu.led, cpu.seg, s4_at = 0, 0, 0, None
            events.append({"t_ms": round(t / 1000, 3), "kind": "s4_reset"})
        if skip_idle and cpu.PC == halt_pc[0]:      # endless loop '@HALT, 0;JMP' after the program: go to the next event
            now_us[0] = max(now_us[0], ev[0][0])
        halt_pc[:] = [halt_pc[1], cpu.PC]
        cpu.step()
        now_us[0] += instr_us
        if done_at is None and done_fn(cpu):
            done_at = now_us[0]
            max_us = min(max_us, done_at + (after_ms * 1000 if after_ms else 700_000 if program == "motion:floor_cal" else 200_000))   # floor_cal writes its result screen after that

    reason = RSN.get(rd(sym, "reason"), "?")
    m1, m2, rel = romeo.outputs()
    summary = {
        "name": name, "SIMULATED": True, "program": program or "programs/robot/turn.asm", "target_deg": target, "speed": speed, "lead_deg": lead,
        "faults": faults, "plant": plant or "default", "instr_us": instr_us,
        "hack_reason": reason, "hack_done": done_at is not None,
        "hack_yaw_at_stop_deg": s16(rd(sym, "yawstop")) / 10,
        "hack_yaw_final_deg": s16(rd(sym, "yawfinal")) / 10,
        "true_yaw_final_deg": round(romeo.yaw_true, 2), "fw_yaw_final_deg": romeo.yaw_est(),
        "esp_fault": FLT.get(romeo.fault(), romeo.fault()), "motors_ever_on": motors_ever,
        "motors_off_at_end": (m1, m2, rel) == (0, 0, False),
        "moved_after_esp_reset": moved_after_reset[0],
        "frames_sent": rd(sym, "nsent"),
        "steps_done": rd(sym, "stepsdone"), "sw": sw, "rate_at_reversal": round(rev[1], 2), "reversals": rev[2],
        "led": cpu.led, "seg": cpu.seg, "link_good": link.good, "link_bad": link.bad,
        "instructions": cpu.steps, "sim_end_ms": round(now_us[0] / 1000, 1),
    }
    if path:
        summary["path"] = path
    summary["ram"] = cpu.ram[8192:8192 + 64]             # step records of programs/motion/final_demo.mo
    if oled is not None:
        summary["oled_screen_end"] = oled.lines()
    summary["checks"] = decision_checks(events, summary, target, lead)
    summary["yaw_seen"] = [round(max((e["yaw"] for e in events if e["kind"] == "tel_rx"), default=0) / 10, 1),
                           round(min((e["yaw"] for e in events if e["kind"] == "tel_rx"), default=0) / 10, 1)]
    s4 = next((i for i, e in enumerate(events) if e["kind"] == "s4_reset"), None)
    summary["drives_after_s4"] = 0 if s4 is None else sum(1 for e in events[s4:] if e["kind"] == "cmd_tx" and e["op"] == "DRIVE" and e["m1"])
    summary["commands"] = [(e["op"], e["m1"], e["m2"]) for e in events if e["kind"] == "cmd_tx"]
    if write:
        d = os.path.join(OUT, name)
        os.makedirs(d, exist_ok=True)
        with open(os.path.join(d, "trace.csv"), "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t_ms", "target_deg", "yaw_true_deg_SIM", "yaw_fw_est_deg", "yaw_hack_snapshot_deg",
                        "last_cmd_op", "cmd_m1", "cmd_m2", "pwm_m1", "pwm_m2", "relay", "esp_flags",
                        "esp_fault", "hack_reason", "hack_pc"])
            w.writerows(rows)
        with open(os.path.join(d, "events.jsonl"), "w", newline="\n") as f:
            for e in events:
                f.write(json.dumps(e) + "\n")
        with open(os.path.join(d, "summary.json"), "w", newline="\n") as f:
            json.dump({k: v for k, v in summary.items() if k not in ("ram", "path")}, f, indent=2)
    return summary


def decision_checks(events, sm, target, lead):
    """Evidence that the Hack program, not the ESP, made the normal decisions."""
    thr = abs(target) - lead
    sign = 1 if target > 0 else -1
    drives = [e for e in events if e["kind"] == "cmd_tx" and e["op"] == "DRIVE"]
    stops = [e for e in events if e["kind"] == "cmd_tx" and e["op"] == "STOP"]
    tels = [e for e in events if e["kind"] == "tel_rx"]
    c = {"n_drive": len(drives), "n_stop": len(stops)}
    if drives and stops:
        first_stop = stops[0]["t_ms"]
        # last yaw the program could have seen before each DRIVE must be below the threshold
        seen = [e for e in tels if e["t_ms"] <= first_stop]
        c["drive_after_first_stop"] = any(d["t_ms"] > first_stop for d in drives)
        c["max_seen_progress_before_stop_deg"] = round(max((sign * e["yaw"] / 10 for e in seen), default=0), 1)
        c["stop_seen_progress_reached"] = c["max_seen_progress_before_stop_deg"] >= thr
        c["drive_m1_sign"] = 1 if drives[0]["m1"] > 0 else -1
        c["drive_m2_sign"] = 1 if drives[0]["m2"] > 0 else -1
    return c


FITTED = {"fit": {"lag": 10, "scatter": 0.2}}
SHAKEN = {"hand_rate_dps": 30.0, "hand_start_s": 0.5, "hand_stop_s": 1.5}


def _cal(sw, law="viscous", **kw):
    """floor_cal (cal4) case. Coasting fitted to the hardware runs of 2026-12-25; stiction, backlash (lag) and scatter are assumptions."""
    fit = {"law": law, **{k: kw.pop(k) for k in ("stick", "lag", "scatter", "jump", "dead", "wss", "coast") if k in kw}}
    d = dict(target=90, speed=160, sw=sw, program="motion:floor_cal", plant={"fit": fit}, max_s=30.0, instr_us=0.03, skip_idle=True)
    d.update(kw)
    return d


def cal_screen(s):
    """floor_cal's result screen: (header dict, [row dicts]) or None."""
    import re
    r = [x.strip() for x in s["oled_screen_end"]]
    h = re.fullmatch(r"CAL4 X(\d+) T(\d+)>(\d+)", r[0])
    k = re.fullmatch(r"B(-?\d+) M(\d+) K(\d+)", r[6])
    if not h or not k or r[1] != "PHASE DONE" or r[7] != "END COMPLETE":
        return None
    head = dict(X=int(h[1]), T0=int(h[2]), T1=int(h[3]), B=int(k[1]), M=int(k[2]), K=int(k[3]))
    if s["sw"] & 3 == 3:
        rows = [re.fullmatch(r"P(\d+) D(\d+)B([+-]\d+\.\d)S([+-]\d+\.\d)", x) for x in r[2:6]]
        return (head, [tuple(float(x) for x in m.groups()) for m in rows]) if all(rows) else None
    rows = [re.fullmatch(r"([LR])(45|90)([+-]\d+\.\d)>([+-]\d+\.\d) (\d)([=\-NOTS])(\d\.\d?)", x) for x in r[2:6] if x]
    if not all(rows):
        return None
    return head, [dict(target=int(m[2]) * (1 if m[1] == "L" else -1), coarse=float(m[3]), got=float(m[4]), n=int(m[5]), end=m[6], s=float(m[7]))
                  for m in rows]


def eval_cal(s, exp):
    """exp: cal = structure only; cal_in = every turn inside the tolerance; cal_end:X = some turn ends with mark X; cal_probe; cal_fault"""
    sw = s["sw"]
    cruise = (160, 135, 120, 110)[sw >> 5 & 3]
    drives = [c for c in s["commands"] if c[0] == "DRIVE"]
    both = [c for c in drives if c[2] or not c[1]]
    probe = sw & 3 == 3
    if (any(c[1] != -c[2] for c in both) or not s["motors_off_at_end"] or s["rate_at_reversal"] > 2.0
            or any(abs(c[1]) not in ({0, 1, 160, cruise} if not probe else {0, 1, 100, 120, 140, 160}) for c in drives)
            or (len(both) != len(drives) and not probe and sw & 24 < 16)):
        return False
    if exp == "cal_fault":                                   # motors off, reason shown, nothing after the first STOP
        return (s["esp_fault"] != "NONE" and s["hack_reason"] in ("ESP_FAULT", "LINK_STALE") and s["oled_screen_end"][7].startswith("STOP: ")
                and s["oled_screen_end"][1].strip() == "PHASE STOPPED: FAULT" and not s["checks"].get("drive_after_first_stop"))
    v = cal_screen(s)
    if v is None or s["hack_reason"] != "TARGET_REACHED" or s["esp_fault"] != "NONE":
        return False
    h, rows = v
    if probe:
        want = [(60, d) for d in (100, 120, 140, 160)] if sw & 8 else [(n, 160) for n in (10, 20, 30, 40)]
        return [r[:2] for r in rows] == want and all(r[2] >= -0.5 and r[3] <= 0.5 for r in rows) and rows[3][2] > 1.0
    t0 = (110 if sw & 128 else 140) + (15 if sw & 1024 else 0) - (20 if sw & 2048 else 0)
    want = {0: [90, -90, 45, -45], 1: [45, -45, 45, -45], 2: [90]}[sw & 3]
    tol = [2.7 if abs(r["target"]) == 90 else 2.0 for r in rows]
    err = [abs(r["got"] - r["target"]) for r in rows]
    trim = sw & 24
    ok = ([r["target"] for r in rows] == want and (h["X"], h["T0"]) == (sw & 255, t0) and 40 <= h["T1"] <= 190
          and abs(sum(r["got"] for r in rows) - s["fw_yaw_final_deg"]) <= 1.0 and (sw & 4 or h["T1"] == t0)
          and h["M"] <= 1900 and all(r["n"] <= 5 and r["s"] <= 6.0 for r in rows)
          and all((r["end"] == "=") == (e <= t + 0.05) for r, e, t in zip(rows, err, tol) if r["end"] in "=-")
          and (trim or all(r["n"] == 0 and abs(r["coarse"] - r["got"]) <= 0.3 for r in rows)))
    if exp == "cal_in":
        ok = ok and all(r["end"] == "=" for r in rows)
    if exp.startswith("cal_end:"):
        ok = ok and any(r["end"] == exp[8:] for r in rows)
    return bool(ok)


SUITE = [
    # name, kwargs, expectation
    ("turn_p30_s100", dict(target=30, speed=100), "reached"),
    ("turn_p45_s100", dict(target=45, speed=100), "reached"),
    ("turn_p90_s100", dict(target=90, speed=100), "reached"),
    ("turn_n45_s100", dict(target=-45, speed=100), "reached"),
    ("turn_n90_s100", dict(target=-90, speed=100), "reached"),
    ("turn_p45_s70", dict(target=45, speed=70), "reached"),
    ("turn_p90_s140", dict(target=90, speed=140), "reached"),
    ("turn_p90_s140_lead8", dict(target=90, speed=140, lead=8.0), "reached"),
    ("turn_p90_latency15ms", dict(target=90, speed=100, faults={"latency_ms": 15}), "reached"),
    ("turn_p90_crc_every5", dict(target=90, speed=100, faults={"corrupt_every": 5}), "reached"),
    ("fault_link_cut", dict(target=90, speed=100, faults={"cut_link_at_ms": 4300}), "link_cut"),
    ("fault_imu_fail", dict(target=90, speed=100, faults={"imu_fail_at_ms": 4300}), "imu_fail"),
    ("fault_cpu_halt", dict(target=90, speed=100, faults={"cpu_halt_at_ms": 4300}), "cpu_halt"),
    ("fault_button_stop", dict(target=90, speed=100, faults={"button_stop_at_ms": 4300}), "esp_fault"),
    ("fault_max_motion", dict(target=280, speed=60), "esp_fault"),
    ("no_local_auth", dict(target=90, speed=100, auth_at_ms=60000, max_s=7.0), "never_moves"),
    ("jack_turn_p45_s100", dict(target=45, speed=100, program="jack:RobotTurn"), "reached"),
    # operating boundary kept on purpose (first seen 2026-12-16 as a "failure"): duty 70 turns
    # ~27 deg/s in this model, so 90 deg needs ~3.3 s > ESP max motion 2 s -> expected safety cut-off
    ("bound_p90_s70_time_limit", dict(target=90, speed=70), "time_limit"),
    ("fault_frozen_telemetry", dict(target=90, speed=100, faults={"freeze_telemetry_at_ms": 4300}), "frozen"),
    ("fault_esp_reset", dict(target=90, speed=100, faults={"esp_reset_at_ms": 4300}), "esp_reset"),
    ("fault_yaw_extreme_negative", dict(target=90, speed=100, faults={"yaw_override": (4300, -32000)}), "not_reached"),
    # switches: SW[3:0]=6 -> 90 deg, SW[4]=1 -> CW, SW[7:5]=101 -> speed 50+10+40=100
    ("sw_params_n90_s100", dict(target=30, speed=60, sw=0b10110110, build_kw={"param_from_sw": 1}), "reached_sw"),
    # observation mode (H04): speed 0, robot turned by hand at 30 deg/s, Hack decides STOP
    ("observe_hand_p45", dict(target=45, speed=0, build_kw={"limit_ms": 20000}, max_s=12.0,
                              plant={"hand_rate_dps": 30.0, "hand_start_s": 5.0, "hand_stop_s": 8.0}), "observe"),
    # H03 link check: only STOP frames, never motion; telemetry visible on LEDs
    ("h03_link_check", dict(target=1, speed=0, program="asm:h03_link_check", max_s=4.0), "h03"),
    # H05 wheel test: 6 stages, one BOOT authorisation each
    ("h05_wheel_test", dict(target=1, speed=90, program="asm:h05_wheel_test", max_s=30.0,
                            build_kw={"stage_ms": 400},
                            faults={"auto_auth": True}), "h05"),
    # H05b lifted safety-stop session (2026-12-19): same program, 1.5 s stages (< 2 s ESP motion limit)
    ("h05b_safety_stop_1500ms", dict(target=1, speed=90, program="asm:h05_wheel_test", max_s=45.0,
                                    build_kw={"stage_ms": 1500}, faults={"auto_auth": True}), "h05"),
    # FINAL DEMO (asm): one BOOT authorisation, no switches, turn + pause + straight moves
    ("demo_sequence_default", dict(target=1, speed=120, lead=8.0, program="asm:demo_sequence", max_s=40.0,
                                   build_kw={"fspeed": 90}), "demo"),
    # link cut while turning (ESP lease fault) and while pausing (no motion -> no ESP fault)
    ("demo_sequence_cut_turning", dict(target=1, speed=120, lead=8.0, program="asm:demo_sequence", max_s=25.0,
                                       faults={"cut_link_at_ms": 4300}), "demo_fault"),
    ("demo_sequence_cut_pausing", dict(target=1, speed=120, lead=8.0, program="asm:demo_sequence", max_s=25.0,
                                       faults={"cut_link_at_ms": 6500}), "demo_fault"),
    # boundary kept on purpose: duty 100, no lead -> 99 deg return turn needs > 2 s continuous motion
    ("demo_sequence_bound_slow", dict(target=1, speed=100, program="asm:demo_sequence", max_s=25.0), "time_limit"),
    # FINAL DEMO in Jack (lib/Motion.jack): same sequence, one authorisation
    ("jack_demo_default", dict(target=1, speed=120, program="jack:RobotDemo", max_s=45.0), "demo"),
    ("jack_fault_frozen", dict(target=45, speed=100, program="jack:RobotTurn",
                               faults={"freeze_telemetry_at_ms": 4300}), "frozen"),
    # ---- V1.1: Motion Language programs (motionc -> VM -> user's VM translator -> Hack)
    # floor acceptance program (switch-selected; duty 160 = 111, the range proven on the floor in B002-B004)
    ("motion_floor_p30_s160", dict(target=30, speed=160, sw=0b11100010, program="motion:floor_test"), "reached"),
    ("motion_floor_p45_s160", dict(target=45, speed=160, sw=0b11100011, program="motion:floor_test"), "reached"),
    ("motion_floor_n90_s160", dict(target=-90, speed=160, sw=0b11110110, program="motion:floor_test"), "reached"),
    # floor_cal (cal4). SW[7] T 140/110, [6:5] cruise 160/135/120/110, [4:3] correction off/both/right wheel, [2] learn, [1:0] turns
    ("cal_base_full", _cal(0b00000000), "cal"),
    ("cal_base_c135_dry", _cal(0b10100000, "dry"), "cal"),
    ("cal_base_learn", _cal(0b01000100), "cal"),
    ("cal_both", _cal(0b01001100, stick=110, lag=10, scatter=0.2), "cal_in"),
    ("cal_both_full_dry", _cal(0b00001100, "dry", stick=110, lag=10, scatter=0.2), "cal_in"),
    ("cal_both_c135_lag30", _cal(0b00101100, stick=130, lag=30, scatter=0.2), "cal_in"),
    ("cal_both_nolearn", _cal(0b11001000 | 0b1000 << 8, lag=10, scatter=0.3), "cal_in"),         # T 90: far too short, all by correction
    ("cal_one", _cal(0b01010100, stick=110, lag=10, scatter=0.2), "cal_in"),
    ("cal_one_dry", _cal(0b01010100, "dry", stick=110, lag=10, scatter=0.2), "cal_in"),
    ("cal_one_45", _cal(0b01110101 | 0b0100 << 8, lag=20, scatter=0.3), "cal_in"),
    ("cal_single", _cal(0b01001010, lag=10), "cal_in"),
    ("cal_dip_other", _cal(0b01001010 | 0b11110011 << 8, lag=10), "cal_in"),
    ("cal_base20_lag30", _cal(0b01001100 | 0b10000 << 8, "dry", lag=30, scatter=0.2), "cal_in"),   # DIP4: first pulse 20 ms longer
    # exits without success: pulses never strong enough, stick-slip larger than the tolerance band
    ("cal_never_moves", _cal(0b10001000 | 0b1000 << 8, lag=95), "cal_end:N"),
    ("cal_stick_slip", _cal(0b10001000, jump=14.0), "cal_end:O"),
    ("cal_budget", _cal(0b11101000 | 0b1000 << 8, wss=80, lag=60, dead=60), "cal_end:T"),
    ("cal_probe_length", _cal(0b01000011, lag=10), "cal_probe"),
    ("cal_probe_duty", _cal(0b01001011, stick=110, lag=10), "cal_probe"),
    # protections in every phase
    ("cal_cut_driving", _cal(0b01001000, faults={"cut_after_drive_ms": 150}), "cal_fault"),
    ("cal_boot_driving", _cal(0b01001000, faults={"boot_after_drive_ms": 150}), "cal_fault"),
    ("cal_cut_cruise", _cal(0b01001000, faults={"cut_after_cruise_ms": 60}), "cal_fault"),
    ("cal_boot_cruise", _cal(0b01001000, faults={"boot_after_cruise_ms": 40}), "cal_fault"),
    ("cal_cut_prime", _cal(0b11001000 | 0b1000 << 8, faults={"cut_after_prime_ms": 40}), "cal_fault"),
    ("cal_boot_prime", _cal(0b11001000 | 0b1000 << 8, faults={"boot_after_prime_ms": 60}), "cal_fault"),
    ("cal_boot_pulse", _cal(0b11001000 | 0b1000 << 8, faults={"boot_after_prime_ms": 122}), "cal_fault"),
    ("cal_stalled", _cal(0b01001000, dead=159.9, wss=0.0), "cal_fault"),
    # start-up states seen on hardware (flags, fault): 0x43/0x03 usable; 0x41/0x01 calibrating; 0x61/0x21 fault 3; 0x63 fault 6
    ("start_flags_43", dict(target=30, speed=160, sw=226, program="motion:floor_test", max_s=3.0,
                            faults={"flags_override": [(0, 0x43, 0)]}), "wait_boot"),
    ("start_flags_03", dict(target=30, speed=160, sw=226, program="motion:floor_test", max_s=3.0,
                            faults={"flags_override": [(0, 0x03, 0)]}), "wait_boot"),
    ("start_flags_41_calibrating", dict(target=30, speed=160, sw=226, program="motion:floor_test", max_s=3.0,
                                        faults={"link_from_ms": 300, "flags_override": [(0, 0x41, 0)]}), "wait_sensor"),
    ("start_flags_40_no_imu", dict(target=30, speed=160, sw=226, program="motion:floor_test", max_s=3.0,
                                   faults={"flags_override": [(0, 0x40, 0)]}), "wait_sensor"),
    ("start_flags_61_cal_rejected", dict(target=30, speed=160, sw=226, program="motion:floor_test", max_s=3.0,
                                         faults={"link_from_ms": 300, "flags_override": [(0, 0x61, 3)]}), "wait_fault3"),
    ("start_flags_63_fault6", dict(target=30, speed=160, sw=226, program="motion:floor_test", max_s=3.0,
                                   faults={"flags_override": [(0, 0x63, 6)]}), "wait_fault6"),
    ("start_flags_63_fault4_not_cleared", dict(target=30, speed=160, sw=226, program="motion:floor_test", max_s=3.0,
                                               faults={"flags_override": [(0, 0x63, 4)]}), "wait_fault4"),
    # hardware 2026-12-25: robot moved during the 2 s calibration -> fault 3; one BOOT clears + recalibrates, a second one arms
    ("start_cal_rejected_no_boot", dict(target=30, speed=160, sw=226, program="motion:floor_test", max_s=8.0, auth_at_ms=60000,
                                        plant=SHAKEN, faults={"link_from_ms": 300}), "wait_fault3"),
    ("start_cal_rejected_one_boot", dict(target=30, speed=160, sw=226, program="motion:floor_test", max_s=12.0, auth_at_ms=4000,
                                         plant=SHAKEN, faults={"link_from_ms": 300}), "wait_boot"),
    ("start_cal_rejected_two_boot", dict(target=30, speed=160, sw=226, program="motion:floor_test", max_s=20.0, plant=SHAKEN,
                                         faults={"link_from_ms": 300, "auth_presses_ms": [4000, 10000]}), "reached"),
    # S4 in a pause of an authorised run: the restarted program must not move without a new BOOT press
    ("s4_in_pause_needs_new_boot", dict(target=1, speed=120, lead=8.0, program="motion:robot_demo", max_s=12.0,
                                        faults={"s4_at_ms": 5400}), "s4_safe"),
    # motors powered but the robot does not turn (duty below the breakaway duty; hardware E-20261221-03):
    # the ESP must cut the motors after 2 s and the Hack program must report the ESP fault
    ("motion_floor_stalled", dict(target=90, speed=100, sw=0b00100110, program="motion:floor_test",
                                  plant={"deadband": 170}), "time_limit"),
    ("motion_turn_p90", dict(target=90, speed=120, lead=8.0, program="motion:turn"), "reached"),
    ("motion_demo_default", dict(target=1, speed=160, program="motion:robot_demo", max_s=45.0, plant=FITTED, instr_us=0.03, skip_idle=True), "demo"),
    # same program with ONE constant edited (ANGLE 900 -> 450) and rebuilt: the turns must change
    ("motion_demo_angle450", dict(target=1, speed=120, program="motion:robot_demo@ANGLE=450", max_s=45.0, plant=FITTED, instr_us=0.03, skip_idle=True),   # PREDICT fitted to THIS plant
     "demo_small"),
    ("motion_demo_cut_turning", dict(target=1, speed=120, program="motion:robot_demo", max_s=25.0,
                                     faults={"cut_link_at_ms": 4300}), "demo_fault"),
    ("motion_fault_frozen", dict(target=90, speed=120, program="motion:turn",
                                 faults={"freeze_telemetry_at_ms": 4300}), "frozen"),
    ("motion_fault_button_stop", dict(target=90, speed=120, program="motion:turn",
                                      faults={"button_stop_at_ms": 4300}), "esp_fault"),
    ("motion_observe_hand", dict(target=90, speed=0, program="motion:angle_observe", max_s=10.0,
                                 plant={"hand_rate_dps": 30.0, "hand_start_s": 4.0, "hand_stop_s": 7.0}),
     "motion_observe"),
]


def evaluate(exp, s):
    c = s["checks"]
    ok_end = s["motors_off_at_end"]
    if exp == "reached":
        return (s["hack_reason"] == "TARGET_REACHED" and s["esp_fault"] == "NONE" and ok_end
                and c.get("stop_seen_progress_reached") and not c.get("drive_after_first_stop")
                and c["n_drive"] >= 3)
    if exp in ("wait_boot", "wait_sensor", "wait_fault3", "wait_fault4", "wait_fault6"):
        ops = {c[0] for c in s["commands"]}
        scr = s["oled_screen_end"]
        want = {"wait_boot": (0x0A10, "PHASE WAIT BOOT AUTH", "LINK OK IMU OK"), "wait_sensor": (0x0A00, "PHASE WAIT SENSOR", None),
                "wait_fault3": (0x0E03, "PHASE ESP FAULT 3", "CAL REJECTED: MOVED?"),
                "wait_fault4": (0x0E04, "PHASE ESP FAULT 4", ""), "wait_fault6": (0x0E06, "PHASE ESP FAULT 6", "")}[exp]
        allowed = {"wait_boot": {"ARM", "CLEAR_FAULT"}, "wait_sensor": set(), "wait_fault4": set()}.get(exp, {"CLEAR_FAULT"})
        return (not s["motors_ever_on"] and ops <= allowed and (exp != "wait_boot" or "ARM" in ops) and s["seg"] == want[0]
                and scr[1].strip() == want[1] and (want[2] is None or scr[5].strip() == want[2])
                and scr[5].strip() in ("LINK OK IMU OK", "LINK OK IMU CAL...", "LINK OK IMU BAD", "CAL REJECTED: MOVED?", ""))
    if exp == "s4_safe":
        return s["motors_ever_on"] and s["drives_after_s4"] == 0 and ok_end and s["seg"] == 0x0A10
    if exp.startswith("cal"):
        return eval_cal(s, exp)
    if exp == "link_cut":
        return ok_end and s["esp_fault"] == "COMM_TIMEOUT" and s["hack_reason"] == "LINK_STALE"
    if exp == "imu_fail":
        return ok_end and s["esp_fault"] == "IMU_FAULT" and s["hack_reason"] in ("ESP_FAULT", "SENSOR_INVALID")
    if exp == "cpu_halt":
        return ok_end and s["esp_fault"] == "COMM_TIMEOUT"
    if exp == "esp_fault":
        return ok_end and s["hack_reason"] == "ESP_FAULT" and s["esp_fault"] != "NONE"
    if exp == "h03":
        ops = {c[0] for c in s["commands"]}
        return ops == {"STOP"} and not s["motors_ever_on"] and s["link_good"] > 50 and (s["led"] & 0x0302) == 0x0302
    if exp == "h05":
        drives = [c for c in s["commands"] if c[0] == "DRIVE"]
        seen = []
        for c in drives:
            if not seen or seen[-1] != c[1:]:
                seen.append(c[1:])
        sp = 90
        c1, c2 = S.ROBOT["turn_ccw_m1_sign"] * sp, S.ROBOT["turn_ccw_m2_sign"] * sp   # stage 5 = CCW per spec
        want = [(sp, 0), (-sp, 0), (0, sp), (0, -sp), (c1, c2), (-c1, -c2)]
        return seen == want and s["led"] == 0x3F and s["seg"] == 0x0D0E and ok_end
    if exp == "demo":
        arms = [c for c in s["commands"] if c[0] == "ARM"]
        return (s["hack_reason"] == "TARGET_REACHED" and s["esp_fault"] == "NONE" and ok_end
                and s["steps_done"] == 11 and s["commands"][-1][0] == "STOP"
                and sum(1 for c in s["commands"] if c[0] == "STOP") == 2 and len(arms) <= 15)
    if exp == "demo_fault":
        return ok_end and s["hack_reason"] == "LINK_STALE" and s["esp_fault"] in ("COMM_TIMEOUT", "NONE")
    if exp == "reached_sw":
        return (s["hack_reason"] == "TARGET_REACHED" and ok_end and s["hack_yaw_at_stop_deg"] <= -90.0
                and c.get("drive_m1_sign") == -S.ROBOT["turn_ccw_m1_sign"]      # CW = negated spec CCW signs
                and c.get("drive_m2_sign") == -S.ROBOT["turn_ccw_m2_sign"])
    if exp == "observe":
        return (s["hack_reason"] == "TARGET_REACHED" and not s["motors_ever_on"] and ok_end
                and s["hack_yaw_at_stop_deg"] >= 45.0)
    if exp == "time_limit":
        return ok_end and s["esp_fault"] == "MOTION_TIME_LIMIT" and s["hack_reason"] == "ESP_FAULT"
    if exp == "frozen":
        return ok_end and s["hack_reason"] == "SAMPLE_FROZEN"
    if exp == "esp_reset":
        return ok_end and not s["moved_after_esp_reset"] and s["hack_reason"] in ("SENSOR_INVALID", "LINK_STALE", "ESP_FAULT")
    if exp == "not_reached":
        return ok_end and s["hack_reason"] != "TARGET_REACHED"
    if exp == "demo_small":                       # edited ANGLE=450: largest yaw seen ~45 deg, not ~90
        peak = max((abs(r) for r in s.get("yaw_seen", [0])), default=0)
        return evaluate("demo", s) and 40.0 <= peak <= 60.0
    if exp == "motion_observe":
        ops = {c[0] for c in s["commands"]}
        row = s.get("oled_screen_end", [""] * 8)[4]
        try:
            shown = float(row.split()[1])
        except (IndexError, ValueError):
            return False
        return (ops == {"STOP"} and not s["motors_ever_on"] and abs(shown - s["fw_yaw_final_deg"]) <= 1.0
                and abs(shown - 90.0) <= 3.0)
    if exp == "never_moves":
        return not s["motors_ever_on"] and c["n_drive"] == 0
    return False


def run_group(cases):
    return [(name, run(name, **kw)) for name, kw in cases]


def suite(only=None):
    """only: regex on the case names (quick check while editing; the report file is written by full runs only)."""
    import re
    cases = [c for c in SUITE if only is None or re.search(only, c[0])]
    # asm / jack / motion programs are independent of each other; the jack build folder is
    # shared, so that family runs in order in its own process (asm cases are split once more). Results keep the SUITE order.
    groups = {}
    for i, (name, kw, exp) in enumerate(cases):
        fam = (kw.get("program") or "asm").split(":")[0]
        if fam == "motion":                               # own temporary build folder per run: split over processes
            fam = f"motion{i % 26}"
        groups.setdefault(fam if fam != "asm" else f"asm{i % 2}", []).append((name, kw))
    from concurrent.futures import ProcessPoolExecutor
    with ProcessPoolExecutor(len(groups)) as ex:
        results = dict(r for part in ex.map(run_group, groups.values()) for r in part)
    lines, ok_all = [], True
    for name, kw, exp in cases:
        s = results[name]
        ok = bool(evaluate(exp, s))
        ok_all &= ok
        lines.append(f"[{'PASS' if ok else 'FAIL'}] {name:24s} expect={exp:11s} reason={s['hack_reason']:15s} "
                     f"esp_fault={s['esp_fault']:17s} yaw@stop={s['hack_yaw_at_stop_deg']:7.1f} "
                     f"final(fw)={s['fw_yaw_final_deg']:7.1f} final(true,SIM)={s['true_yaw_final_deg']:7.1f} "
                     f"drives={s['checks']['n_drive']}")
    text = ("Closed-loop SIMULATION suite (Hack machine code + link model + virtual Romeo with real firmware core)\n"
            "ALL VALUES SIMULATED - plant parameters are guesses, not measurements.\n" + "\n".join(lines) +
            f"\nRESULT: {'ALL PASS' if ok_all else 'FAILURES'}\n")
    print(text)
    if only:
        return ok_all
    os.makedirs(OUT, exist_ok=True)
    with open(os.path.join(S.ROOT, "artifacts", "sim", "closed_loop_report.txt"), "w", newline="\n") as f:
        f.write(text)
    return ok_all


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--suite", action="store_true")
    ap.add_argument("--only", help="with --suite: run only the cases whose name matches this regex")
    ap.add_argument("--target", type=float, default=90)
    ap.add_argument("--speed", type=int, default=100)
    ap.add_argument("--lead", type=float, default=0.0)
    ap.add_argument("--name", default="manual")
    a = ap.parse_args()
    if a.suite:
        sys.exit(0 if suite(a.only) else 1)
    print(json.dumps(run(a.name, a.target, a.speed, a.lead), indent=2))


if __name__ == "__main__":
    main()
