#!/usr/bin/env python3
"""The OLED result page of every run, rebuilt from the video and the program source.   python oled_table.py <work> <output>
Column prefixes: SRC from the source code, MACHINE read from the robot's own display / LEDs in the picture, VIDEO measured, INFERRED concluded.
Correction pulses: without a pulse the car needs about 0.5 s from the coarse stop to the next step, every pulse adds 0.45-0.6 s (closed-loop simulation
with known counts: right within +-1 in 64 of 66 turns). Given as a range; the lower end is the number of small movements seen."""
import sys
from pathlib import Path

import numpy as np

import report_floor as P
import results_floor as F
import trim_count as T


def main(work, out):
    B, rows = F.build(work), []
    for r in B["runs"].values():
        if r["kind"] in ("failed", "haltedN"):                      # stopped inside its first step: the program shows no result row for it
            continue
        R, L = r["R"], r["leds"]
        m = np.median(L, 1)
        on = (L[:, 0] > m + 60) & (L[:, 14] > m + 60)
        led = next((i for i in range(len(on) - 3) if on[i:i + 4].all()), None)          # END: LEDs written 200 ms after the last record
        w = np.abs(np.gradient(R.a, R.t))
        for i, e in enumerate(r["steps"]):
            if (r["kind"], i) in F.STOPPED:
                continue
            nx = r["steps"][i + 1] if i + 1 < len(r["steps"]) else None
            end = nx["start_s"] - (0.13 if nx["action"] == "F" else 0.0) if nx else (R.t[led] - 0.2 if led else None)
            begin = e["start_s"] - (0.13 if e["action"] == "F" else 0.0)                 # a leg first closes the relay for 120 ms
            q = dict(run=r["n"], experiment=r["kind"], step=e["step"], SRC_action=e["action"], SRC_target_deg=e["target"], MACHINE_heading_deg=e["display"] if e["display_grade"] == "A" else None,
                     VIDEO_heading_deg=e["heading"], VIDEO_heading_u=e["heading_u"], INFERRED_step_time_s=None if end is None else end - begin)
            if e["action"] == "F":
                q.update(SRC_drive_ms=1188 if r["kind"] in ("N", "splitN", "failedN") and e["target"] == -135 else 840, VIDEO_largest_error_on_the_way_deg=e["swing"])
            else:
                c = T.slow(R.t, R.a, e["k0"], e["k1"])
                k = int(np.searchsorted(R.t, c)) + 3
                stop = (nx["k0"] if nx else (led or e["k1"] + 8)) - 1
                seen, act = 0, False
                for v in w[k:stop]:
                    if v > 9 and not act:
                        seen, act = seen + 1, True
                    elif v < 4:
                        act = False
                gap = (nx["start_s"] if nx else R.t[led] - 0.17) - c
                x = max(0.0, (gap - 0.5) / 0.52)
                lo, hi = (0, 0) if gap < 0.8 else (max(1, seen, int(np.floor(x - 0.3))), min(5, int(np.ceil(x + 0.1))))
                hi = max(lo, hi)
                near = q["MACHINE_heading_deg"] if q["MACHINE_heading_deg"] is not None else e["heading"]
                q.update(VIDEO_coarse_heading_deg=float(np.median(R.a[k + 1:k + 5])), INFERRED_pulses=f"{lo}" if lo == hi else f"{lo}-{hi}", VIDEO_small_movements=seen, VIDEO_gap_s=float(gap),
                         INFERRED_end_mark="=" if abs(near - e["target"]) <= 2.7 else "= likely" if abs(near - e["target"]) <= 2.7 + e["heading_u"] + 1.0 else "not known")
            rows.append(q)
    P.write(out / "data" / "oled_reconstruction.csv", rows)
    t = [q for q in rows if q["SRC_action"] != "F"]
    print(len(t), "turns; without correction:", sum(q["INFERRED_pulses"] == "0" for q in t), "marks", {k: sum(q["INFERRED_end_mark"] == k for q in t) for k in ("=", "= likely", "not known")})
    for q in rows:
        print(q["run"], q["step"], q["SRC_action"], f"{q['INFERRED_step_time_s']:.2f} s", *(("pulses", q["INFERRED_pulses"], "seen", q["VIDEO_small_movements"], "gap %.2f" % q["VIDEO_gap_s"], "coarse %+.1f" % q["VIDEO_coarse_heading_deg"], q["INFERRED_end_mark"]) if q["SRC_action"] != "F" else ()))
    return rows


if __name__ == "__main__":
    main(Path(sys.argv[1]), Path(sys.argv[2]))
