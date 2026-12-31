#!/usr/bin/env python3
"""Counts, exclusions and rounding of the report, taken from the single rows in ../data (never from rounded group means).   python check_counts.py
Run recompute_metrics.py first. Needs NumPy."""
import csv
import json
from collections import Counter
from pathlib import Path

import numpy as np

D = Path(__file__).resolve().parent.parent / "data"
read = lambda n: list(csv.DictReader(open(D / n, encoding="utf-8")))
runs, steps, turns, legs, M = read("runs.csv"), read("steps.csv"), read("derived_turns.csv"), read("derived_legs.csv"), json.load(open(D / "metrics.json"))
bad = 0


def check(what, got, want):
    global bad
    ok = got == want
    bad += not ok
    print("ok  " if ok else "FAIL", what, "=", got, "" if ok else f"(expected {want})")


check("runs per session", dict(Counter(r["session"] for r in runs)), {"A": 12, "B": 3, "C": 4})
check("results", dict(Counter(r["result"] for r in runs)), {"complete": 15, "OFF_COURSE": 3, "ESP32_MOTION_LIMIT": 1})
check("stopped runs", sorted(r["label"] for r in runs if r["result"] != "complete"), ["X1", "X2", "X3", "X4"])
check("frame files", len(list((D / "frames").glob("*.csv"))), 19)
done = [t for t in turns if t["finished"] == "True"]
check("turns not finished", [(t["label"], t["step"]) for t in turns if t["finished"] != "True"], [("X3", "2")])
check("finished turns by angle", dict(sorted(Counter(abs(round(float(t["turn_deg"]))) for t in done).items())), {45: 4, 90: 20, 135: 13})
check("finished turns per run", dict(Counter(t["label"].rstrip("1234") for t in done)), {"SQ": 16, "N": 6, "T": 6, "X": 1, "NS": 8})
for k in ("coarse", "final"):
    v = np.abs([float(t[f"{k}_error_deg"]) for t in done])
    check(f"{k} error, mean of the {len(v)} single values", (round(float(v.mean()), 1), round(float(v.max()), 1)), {"coarse": (4.5, 10.3), "final": (1.7, 5.3)}[k])
    check(f"{k} error equals metrics.json", abs(v.mean() - M[f"turn_{k}_error_mean_abs"]["value"]) < 0.002, True)
first = [x for x in legs if x["step"] == "1"]
check("runs without a first straight leg", sorted({r["label"] for r in runs} - {x["label"] for x in first}), ["T1", "T2", "T3"])
check("first legs not finished", [x["label"] for x in first if x["finished"] != "True"], ["X1", "X4"])
f = [x for x in first if x["finished"] == "True"]
check("finished first legs: labelled hold-off / hold A / hold B, C", (sum(x["hold"] == "False" for x in f), sum(x["hold"] == "True" and x["session"] == "A" for x in f), sum(x["session"] != "A" for x in f)), (3, 6, 5))
check("straight legs, with wheel mark", (len(legs), sum(bool(x["wheel_flag"]) for x in legs)), (39, 9))
check("off-course runs are among the marked legs", sorted(x["label"] for x in legs if x["wheel_flag"] and x["finished"] != "True"), ["X1", "X2", "X4"])
u = [float(s["heading_uncertainty_deg"]) for s in steps if s["heading_uncertainty_deg"]]
check("heading uncertainty n, median, 90 %, largest", (len(u), round(float(np.median(u)), 1), round(float(np.percentile(u, 90)), 1), round(max(u), 1)), (77, 0.6, 1.0, 3.3))
raise SystemExit(bool(bad))
