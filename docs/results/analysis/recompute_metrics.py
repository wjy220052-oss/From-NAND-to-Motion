#!/usr/bin/env python3
"""Every main number of the experiment report, computed again from the CSV files in ../data.   python recompute_metrics.py

Needs Python 3 and NumPy only. Input: data/frames/*.csv (heading and axle position of every video frame), data/steps.csv, data/runs.csv,
data/cal4_camera_check.csv, data/baseline_2026-12-25.csv. Output: data/derived_turns.csv, data/derived_legs.csv, data/metrics.csv, data/metrics.json.

Definitions (see DATA_DICTIONARY.md)
  heading       camera measurement, degrees, counter-clockwise positive, 0 = direction at the start of the run
  error         measured heading at rest minus target heading; "mean abs." = mean of the absolute errors
  coarse        median heading of 4 frames after the turning rate of the coarse part has fallen below 25 deg/s
  swing         largest absolute difference from the target heading during a straight leg
  wheel speed   VIDEO-ESTIMATED: v -/+ rate x half track (80 mm), v = speed of the axle centre along the rolling direction. No encoder exists.
  duty          NOT recorded: computed again with the integer rules of Drive.mo from the measured heading"""
import csv
import json
import math
from pathlib import Path

import numpy as np

DATA = Path(__file__).resolve().parent.parent / "data"
HALF_TRACK = 80.0


def read(name):
    return list(csv.DictReader(open(DATA / name, encoding="utf-8")))


def write(name, rows):
    with open(DATA / name, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, list(dict.fromkeys(k for r in rows for k in r)), restval="")
        w.writeheader()
        w.writerows([{k: round(float(v), 3) if isinstance(v, (float, np.floating)) else "" if v is None else v for k, v in r.items()} for r in rows])


class Run:
    def __init__(self, r):
        self.r, self.label = r, r["label"]
        f = np.genfromtxt(DATA / "frames" / f"{self.label}.csv", delimiter=",", names=True)
        self.t, self.h, self.p = f["t_s"], f["heading_deg"], np.stack([f["axle_x_mm"], f["axle_y_mm"]], 1)
        self.steps = [dict(s, k0=int(s["start_frame"]), k1=int(s["end_frame"]), target=float(s["target_heading_deg"]), n=int(s["step"])) for s in STEPS if s["label"] == self.label]

    def rest(self, i):
        """frames at rest after step i (i = -1: before the first step)"""
        if i < 0:
            return slice(0, max(1, self.steps[0]["k0"]))
        a = self.steps[i]["k1"]
        return slice(a, max(a + 1, self.steps[i + 1]["k0"] if i + 1 < len(self.steps) else len(self.t) - 1))

    def heading(self, i):
        return float(np.median(self.h[self.rest(i)]))

    def place(self, i):
        return np.median(self.p[self.rest(i)], 0)


def coarse(run, s):
    w = np.abs(np.gradient(run.h, run.t))
    k0, k1 = s["k0"], s["k1"]
    p = k0 + int(np.argmax(w[k0:k1 + 1] > 0.8 * w[k0:k1 + 1].max()))
    for i in range(p, min(k1 + 6, len(run.t) - 1)):
        if w[i + 1] < 25:
            c = run.t[i] + (run.t[i + 1] - run.t[i]) * np.clip((w[i] - 25) / max(w[i] - w[i + 1], 1e-6), 0, 1)
            k = int(np.searchsorted(run.t, c)) + 3
            return float(np.median(run.h[k + 1:k + 5]))


def smooth(x):
    return np.convolve(x, np.ones(3) / 3, "same")


def wheels(run):
    """-> left (M2), right (M1) in mm/s, every frame"""
    rate = np.gradient(np.unwrap(np.radians(run.h)), run.t)
    d = np.gradient(run.p, run.t, axis=0)
    a = np.radians(run.h + float(run.r["travel_direction_deg"]))
    v = smooth((d * np.stack([-np.sin(a), np.cos(a)], 1)).sum(1))
    rate = smooth(rate)
    return v - rate * HALF_TRACK, v + rate * HALF_TRACK


def duties(run, s, side, first, hold):
    """Integer rules of motion/std/Drive.mo with the measured heading (about 30 ms old when used). -> duty right, duty left, new learned difference, times"""
    clamp = lambda v, m: max(-m, min(m, v))
    part = lambda v, n: int(math.copysign(min(abs(int(v)) // n, 99), v)) if v else 0
    rate = np.degrees(smooth(np.gradient(np.unwrap(np.radians(run.h)), run.t)))
    ms = 1188 if run.r["program"].startswith("letter N") and s["target"] == -135 else 840
    t0, out = run.t[first] - 0.07, []
    for k in range(0, ms, 20):
        tt = t0 + k / 1000 - 0.03
        err, d, c = s["target"] * 10 - np.interp(tt, run.t, run.h) * 10, 160 if k < 100 else 120, 0
        if hold:
            side = clamp(side + clamp(int(err), 16), 320)
            c = clamp(part(err - part(np.interp(tt, run.t, rate) * 10, 8), 4) + part(side, 16), 35)
        out.append((k, clamp(d + c, 160), clamp(d - c, 160)))
    return np.array(out), side, t0, ms


def analyse(run):
    turns, legs, side = [], [], 0
    left, right = wheels(run)
    hold = "hold off" not in run.r["program"]
    first_turn = True
    for i, s in enumerate(run.steps):
        base = dict(session=run.r["session"], label=run.label, step=s["n"], target_heading_deg=s["target"], finished=s["finished"] == "True")
        rest = run.heading(i)
        if s["action"] != "forward":
            c = coarse(run, s)
            turns.append(dict(base, turn_deg=s["target"] - (run.steps[i - 1]["target"] if i else 0.0), first_turn_of_run=first_turn, coarse_heading_deg=c, final_heading_deg=rest,
                              coarse_error_deg=c - s["target"], final_error_deg=rest - s["target"]))
            first_turn = False
            continue
        a, b = run.place(i - 1), run.place(i)
        k0, k1 = s["k0"], s["k1"]
        ang = math.radians(float(run.r["travel_direction_deg"]) + s["target"])
        moving = np.maximum(left, right) > 60
        first = next((k for k in range(max(0, k0 - 2), k1) if moving[k]), k0)
        q, side_new, t0, ms = duties(run, s, side, first, hold)
        m = (q[:, 0] >= 300) & (q[:, 0] < ms - 60)
        at = t0 + q[m, 0] / 1000 + 0.05
        row = dict(base, hold=hold, length_mm=float(np.linalg.norm(b - a)), sideways_mm=float((b - a) @ np.array([-math.cos(ang), -math.sin(ang)])), heading_error_deg=rest - s["target"], swing_deg=float(np.abs(run.h[k0:k1 + 1] - s["target"]).max()))
        for name, w, col in (("right_M1", right, 1), ("left_M2", left, 2)):
            j = next((k for k in range(first, k1 + 1) if w[k] > 60), None)
            row[f"{name}_start_delay_ms"] = None if j is None else 1000 * (run.t[j] - run.t[first])
            row[f"{name}_speed_mm_s"] = float(np.interp(at, run.t, w).mean())
            row[f"{name}_speed_per_duty"] = float(np.interp(at, run.t, w).mean() / q[m, col].mean())
        side = side_new
        legs.append(row)
    return turns, legs


STEPS = read("steps.csv")


def main():
    runs = [Run(r) for r in read("runs.csv")]
    turns, legs = [], []
    for r in runs:
        a, b = analyse(r)
        turns += a
        legs += b
    med = {n: float(np.median([x[f"{n}_speed_per_duty"] for x in legs])) for n in ("right_M1", "left_M2")}
    for x in legs:
        x["wheel_flag"] = "; ".join(f"{n} {'did not drive' if x[f'{n}_start_delay_ms'] is None else 'late' if x[f'{n}_start_delay_ms'] >= 130 else 'slow'}" for n in med
                                    if x[f"{n}_start_delay_ms"] is None or x[f"{n}_start_delay_ms"] >= 130 or x["finished"] and x[f"{n}_speed_per_duty"] < 0.6 * med[n])
    write("derived_turns.csv", turns)
    write("derived_legs.csv", legs)
    M = []

    def put(key, value, unit, n, how):
        M.append(dict(metric=key, value=round(float(value), 3), unit=unit, n=n, selection=how))

    def err(key, v, how):
        v = np.array(v, float)
        put(key + "_mean_abs", np.abs(v).mean(), "deg", len(v), how)
        put(key + "_max_abs", np.abs(v).max(), "deg", len(v), how)
        put(key + "_mean", v.mean(), "deg", len(v), how)
        put(key + "_sd", v.std(ddof=1), "deg", len(v), how)
    res = [r.r["result"] for r in runs]
    put("runs_recorded", len(res), "runs", len(res), "all runs with a video")
    for k in ("complete", "OFF_COURSE", "ESP32_MOTION_LIMIT"):
        put(f"runs_{k}", res.count(k), "runs", len(res), "status lights and display in the video")
    done = [t for t in turns if t["finished"]]
    put("turns_not_finished", len(turns) - len(done), "turns", len(turns), "X3 step 2, stopped by the ESP32; excluded from all turning errors")
    err("turn_coarse_error", [t["coarse_error_deg"] for t in done], "all finished turns")
    err("turn_final_error", [t["final_error_deg"] for t in done], "all finished turns")
    for name, f in (("first_turn", True), ("later_turns", False)):
        q = [t for t in done if t["first_turn_of_run"] == f]
        err(f"{name}_coarse_error", [t["coarse_error_deg"] for t in q], f"finished turns, first turn of a run = {f}")
        err(f"{name}_final_error", [t["final_error_deg"] for t in q], f"finished turns, first turn of a run = {f}")
    for a in (45, 90, 135):
        q = [t for t in done if abs(abs(t["turn_deg"]) - a) < 1]
        err(f"turn_{a}_coarse_error", [t["coarse_error_deg"] for t in q], f"finished turns of {a} deg, both directions")
        err(f"turn_{a}_final_error", [t["final_error_deg"] for t in q], f"finished turns of {a} deg, both directions")
    q = [t for t in done if t["label"][0] == "T"]
    err("turn_pair_135_final_error", [t["final_error_deg"] for t in q], "runs T1-T3 only (two 135 deg turns without straight legs)")
    first = [x for x in legs if x["step"] == 1]
    for key, sel, how in (("hold_off", lambda x: x["label"][0] == "L", "first leg of L1-L3, session A"), ("hold_on_A", lambda x: x["session"] == "A" and x["hold"], "first leg of N1-N3 and SQ1-SQ3, session A"),
                          ("hold_on_BC", lambda x: x["session"] != "A" and x["finished"], "first leg of X2, X3, SQ4, NS1, NS2, sessions B and C")):
        q = [x for x in first if sel(x)]
        err(f"{key}_heading_error", [x["heading_error_deg"] for x in q], how)
        put(f"{key}_sideways_mean_abs", np.mean([abs(x["sideways_mm"]) for x in q]), "mm", len(q), how)
        put(f"{key}_length_mean", np.mean([x["length_mm"] for x in q]), "mm", len(q), how)
        put(f"{key}_length_sd", np.std([x["length_mm"] for x in q], ddof=1), "mm", len(q), how)
    bad, good = [x for x in legs if x["wheel_flag"]], [x for x in legs if not x["wheel_flag"]]
    put("legs_total", len(legs), "legs", len(legs), "all straight legs, finished or not")
    put("legs_wheel_flag", len(bad), "legs", len(legs), "one wheel >= 130 ms late, below 60 % of the median speed per duty, or not driving (video-estimated)")
    put("legs_flag_swing_mean", np.mean([x["swing_deg"] for x in bad]), "deg", len(bad), "flagged legs")
    put("legs_flag_free_hold_on_swing_mean", np.mean([x["swing_deg"] for x in good if x["hold"]]), "deg", len([x for x in good if x["hold"]]), "legs without flag, heading hold on")
    put("legs_flag_free_all_swing_mean", np.mean([x["swing_deg"] for x in good]), "deg", len(good), "legs without flag, heading hold on or off")
    for r in runs:
        for k, name in (("end_offset_mm", "end_offset"), ("start_end_gap_mm", "start_end_gap")):
            if r.r[k]:
                put(f"{name}_{r.label}", float(r.r[k]), "mm", 1, r.r["program"])
        if r.r["start_end_gap_mm"]:
            gap = float(np.linalg.norm(r.place(len(r.steps) - 1) - r.place(-1)))
            assert abs(gap - float(r.r["start_end_gap_mm"])) < 0.6, (r.label, gap)
    c4 = read("cal4_camera_check.csv")
    e = [(abs(float(x["camera_turn_deg"])) - abs(float(x["target_turn_deg"])), x["status"]) for x in c4]
    err("cal4_turn_error_ok", [v for v, s in e if s == "OK"], "CAL4 camera check, trials marked OK")
    err("cal4_turn_error_all", [v for v, s in e], "CAL4 camera check, all trials (R1-1 has an end frame before standstill)")
    b = [abs(float(x["settled_imu_deg"])) - abs(float(x["target_deg"])) for x in read("baseline_2026-12-25.csv")]
    err("baseline_overshoot_imu", b, "2026-12-25, no early switch-off, no correction; IMU reading, not camera")
    write("metrics.csv", M)
    json.dump({m["metric"]: dict(value=m["value"], unit=m["unit"], n=m["n"], selection=m["selection"]) for m in M}, open(DATA / "metrics.json", "w"), indent=1)
    for m in M:
        print(f"{m['metric']:42s} {m['value']:9.3f} {m['unit']:5s} n={m['n']:<3d} {m['selection']}")


if __name__ == "__main__":
    main()
