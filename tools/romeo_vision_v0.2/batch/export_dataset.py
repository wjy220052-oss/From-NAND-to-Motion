#!/usr/bin/env python3
"""English data set of the experiment report, from the video analysis.   python export_dataset.py   -> delivery/experiment_report/data
Reads the measurements of the three floor sessions (combined_data.py), the baseline runs of 2026-12-25 and the CAL4 camera check. Nothing is filled in."""
import csv
import shutil

import numpy as np

import combined_data as C

OUT = C.ROOT / "delivery" / "experiment_report" / "data"
LABEL = {"01000001-1": "N1", "01000001-2": "N2", "01000001-3": "N3", "01000010-1": "SQ1", "01000010-2": "SQ2", "01000010-3": "SQ3", "01000011-1": "T1", "01000011-2": "T2", "01000011-3": "T3",
         "01001010-1": "L1", "01001010-2": "L2", "01001010-3": "L3", "E1failed-1": "X1", "E2failed-1": "X2", "E3halted-1": "X3", "B2failed-1": "X4", "B2square-1": "SQ4", "B2splitN-1": "NS1", "B2splitN-2": "NS2"}
PROGRAM = {"N": "letter N (135 deg turns)", "splitN": "letter N (90 + 45 deg turns)", "square": "square", "turn135": "two 135 deg turns", "leg": "single leg, heading hold off (from the file name)",
           "failed": "unknown: only the first leg ran", "failedN": "letter N (135 deg turns)", "haltedN": "letter N (135 deg turns)"}
RESULT = {1: "complete", 8: "OFF_COURSE", 0: "ESP32_MOTION_LIMIT"}
SESSION = {1: "A", 3: "B", 2: "C"}                       # in the order of recording


def write(name, rows):
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with open(OUT / name, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(keys)
        w.writerows([["" if r.get(k) is None else f"{r[k]:.4f}".rstrip("0").rstrip(".") if isinstance(r.get(k), (float, np.floating)) else r.get(k) for k in keys] for r in rows])
    print(name, len(rows))


def main():
    d = C.load()
    runs, steps, legs, disp = [], [], [], []
    wheel = {(x["run"], x["step"]): x for x in d["legs"]}
    for b in C.WORK:
        for r in d[f"B{b}"]["runs"].values():
            R, n = r["R"], r["n"]
            runs.append(dict(session=SESSION[b], label=LABEL[n], run_id=n, program=PROGRAM[r["kind"]], steps_seen="".join(e["action"] for e in r["steps"]), result=RESULT[r["led_code"]], frames=len(R.t), fps=R.fps,
                             travel_direction_deg=float(r["base"]), enlargement=float(R.sc), end_offset_mm=r.get("end_offset") if r["kind"] != "square" else None, start_end_gap_mm=r.get("gap") if r["kind"] == "square" else None))
            for i, e in enumerate(r["steps"]):
                steps.append(dict(session=SESSION[b], label=LABEL[n], run_id=n, step=e["step"], action={"F": "forward", "L": "turn_left", "R": "turn_right"}[e["action"]], target_heading_deg=e["target"], start_s=float(R.t[e["k0"]]), end_s=float(R.t[e["k1"]]),
                                  start_frame=e["k0"], end_frame=e["k1"], finished=not (i == len(r["steps"]) - 1 and r["led_code"] != 1), heading_uncertainty_deg=e["heading_u"], length_uncertainty_mm=e.get("length_u"), robot_display_deg=e["display"], robot_display_grade=e["display_grade"]))
            with open(OUT / "frames" / f"{LABEL[n]}.csv", "w", newline="", encoding="utf-8") as f:
                w = csv.writer(f)
                w.writerow(["frame", "t_s", "heading_deg", "axle_x_mm", "axle_y_mm", "tracked_points", "residual_px"])
                for i, q in enumerate(r["axle"] - r["rest"][0]):
                    w.writerow([i, f"{R.t[i]:.4f}", f"{R.a[i]:.3f}", f"{q[0]:.2f}", f"{q[1]:.2f}", R.rows[i]["points"], f"{float(R.rows[i]['residual_px']):.3f}"])
    write("runs.csv", runs)
    write("steps.csv", steps)
    base = list(csv.DictReader(open(C.ROOT / "delivery/figures/fig_overshoot_before_after.csv", encoding="utf-8-sig")))
    write("baseline_2026-12-25.csv", [dict(run=i + 1, direction=q["direction"], target_deg=float(q["target_deg"]), settled_imu_deg=float(q["yaw_settled_deg"]), source="robot display (IMU), read by the author, experiment E-20261225-02") for i, q in enumerate(base)])
    rows = []                                             # results.csv of Romeo Vision for the two CAL4 recordings, copied value by value
    for q in ("R1-1,WARN,90,87.003,0.977,86.377,end frame chosen while the robot was still turning (1.1 deg in 3 frames)", "R1-2,OK,-90,-90.032,0.964,-89.501,", "R1-3,OK,45,45.428,0.605,45.008,", "R1-4,OK,-45,-44.009,0.688,-43.558,",
              "R2-1,OK,90,88.717,0.961,88.095,", "R2-2,OK,-90,-89.232,0.845,-88.835,", "R2-3,OK,45,43.420,0.541,43.169,", "R2-4,OK,-45,-44.847,0.882,-44.242,"):
        a = q.split(",", 6)
        rows.append(dict(trial=a[0], status=a[1], target_turn_deg=float(a[2]), camera_turn_deg=float(a[3]), camera_uncertainty_deg=float(a[4]), optical_flow_turn_deg=float(a[5]), note=a[6]))
    write("cal4_camera_check.csv", rows)


if __name__ == "__main__":
    main()
