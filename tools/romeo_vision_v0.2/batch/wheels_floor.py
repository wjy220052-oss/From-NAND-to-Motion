#!/usr/bin/env python3
"""Speed of each wheel during the straight legs, from the video, next to the duties that Drive.go() must have sent.
  python wheels_floor.py <work folder> [<work folder 2>] [--csv FILE]
v_right = v + w b/2, v_left = v - w b/2 (v along the rolling direction and yaw rate w measured in the video, half track 80 mm +-10).
Duties are NOT measured: they are recomputed with the integer rules of Drive.mo from the measured heading (error of a few duty units).
late: time from the first full command until the wheel runs faster than 60 mm/s (picture rate 30/s, smoothing 3 frames: +-50 ms).
weak: mean speed per duty from 0.3 s on, against the median of the same wheel over all legs."""
import csv
import math
import os
import subprocess
import sys
from pathlib import Path

import numpy as np

HALF = 80.0
clamp = lambda v, m: max(-m, min(m, v))
part = lambda v, n: int(math.copysign(min(abs(int(v)) // n, 99), v)) if v else 0


def series(r, roll):
    R = r["R"]
    t, a = R.t, np.unwrap(np.radians(R.a))
    w, d = np.gradient(a, t), np.gradient(r["axle"], t, axis=0)
    ang = np.radians(R.a + r["front"] + roll)
    v = (d * np.stack([-np.sin(ang), np.cos(ang)], 1)).sum(1)
    k = np.ones(3) / 3
    v, w = np.convolve(v, k, "same"), np.convolve(w, k, "same")
    return t, R.a, np.degrees(w), v - w * HALF, v + w * HALF


def legs(r, roll):
    roll = r["roll"]                                        # per run: the third batch takes it from the batch with the same board position
    t, a, w, left, right = series(r, roll)
    side, out, hold = 0, [], not r["n"].startswith("01001010")
    moving = np.maximum(left, right) > 60
    for i, e in enumerate(r["steps"]):
        if e["action"] != "F":
            continue
        ms = 1188 if r["kind"] in ("N", "splitN", "failedN") and e["target"] == -135 else 840
        k0 = max(0, e["k0"] - 2)
        first = next((k for k in range(k0, e["k1"]) if moving[k]), k0)                    # both wheels are switched on together: the first one that runs is time 0
        t0 = t[first] - 0.07
        s0, rows = side, []
        for k in range(0, ms, 20):
            tt = t0 + k / 1000 - 0.03                                                      # the telemetry is about 30 ms old
            y, g = np.interp(tt, t, a) * 10, np.interp(tt, t, w) * 10
            err, d, c = e["target"] * 10 - y, 160 if k < 100 else 120, 0
            if hold:
                side = clamp(side + clamp(int(err), 16), 320)
                c = clamp(part(err - part(g, 8), 4) + part(side, 16), 35)
            rows.append((k, y / 10 - e["target"], clamp(d + c, 160), clamp(d - c, 160), np.interp(t0 + k / 1000 + .05, t, right), np.interp(t0 + k / 1000 + .05, t, left), side / 16))
        q = np.array(rows)
        z = {}
        for name, col, wheel in (("right_M1", 2, right), ("left_M2", 3, left)):
            j = next((k for k in range(first, e["k1"] + 1) if wheel[k] > 60), None)
            m = (q[:, 0] >= 300) & (q[:, 0] < ms - 60)
            z[name] = (None if j is None else 1000 * (t[j] - t[first]), float(q[m, col + 2].mean() / q[m, col].mean()))
        before = r["steps"][i - 1]["action"] if i else "-"
        out.append(dict(run=r["n"], kind=r["kind"], step=e["step"], after=before, swing_deg=e["swing"], heading_error_deg=e["error"], length_mm=e["length"],
                        right_M1_late_ms=z["right_M1"][0], left_M2_late_ms=z["left_M2"][0], right_M1_mm_s_per_duty=z["right_M1"][1], left_M2_mm_s_per_duty=z["left_M2"][1],
                        side_before_duty=s0 / 16, side_after_duty=side / 16, rows=q))
    return out


def one(work):
    import results_floor as F
    B = F.build(Path(work))
    return [x for r in B["runs"].values() if r["kind"] != "turn135" for x in legs(r, B["roll"])]


if __name__ == "__main__":
    works = [a for a in sys.argv[1:] if not a.startswith("--") and not a.endswith(".csv")]
    if "--pickle" in sys.argv:                                  # one batch per process: the batch is chosen by an environment variable
        import pickle
        pickle.dump(one(works[0]), sys.stdout.buffer)
        sys.exit()
    import pickle
    rows = []
    for i, w in enumerate(works):
        env = {**os.environ, "FLOOR_BATCH": str(i + 1)}
        rows += [dict(batch=i + 1, **x) for x in pickle.loads(subprocess.run([sys.executable, __file__, w, "--pickle"], env=env, stdout=subprocess.PIPE, check=True).stdout)]
    med = {k: float(np.median([x[k] for x in rows])) for k in ("right_M1_mm_s_per_duty", "left_M2_mm_s_per_duty")}
    for x in rows:
        flag = []
        for s in ("right_M1", "left_M2"):
            if x[f"{s}_late_ms"] is None or x[f"{s}_late_ms"] >= 130:
                flag.append(f"{s} late")
            if x[f"{s}_mm_s_per_duty"] < 0.6 * med[f"{s}_mm_s_per_duty"]:
                flag.append(f"{s} weak")
        x["flag"] = "; ".join(flag)
        print(x["batch"], x["run"], x["step"], "after", x["after"], f"swing {x['swing_deg']:4.1f} late R {x['right_M1_late_ms']:.0f} L {x['left_M2_late_ms']:.0f} ms, mm/s per duty R {x['right_M1_mm_s_per_duty']:.2f} L {x['left_M2_mm_s_per_duty']:.2f}, side {x['side_before_duty']:+.0f}->{x['side_after_duty']:+.0f}", x["flag"])
    print("medians", med)
    if "--csv" in sys.argv:
        with open(sys.argv[sys.argv.index("--csv") + 1], "w", newline="", encoding="utf-8-sig") as f:
            keys = [k for k in rows[0] if k != "rows"]
            w = csv.writer(f)
            w.writerow(keys)
            w.writerows([[round(x[k], 3) if isinstance(x[k], float) else x[k] for k in keys] for x in rows])
