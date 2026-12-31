#!/usr/bin/env python3
"""All charts of the experiment report, from the CSV files in ../data.   python recompute_metrics.py && python make_charts.py   -> ../figures/*.png
Needs NumPy and Matplotlib. Measured curves are drawn frame by frame, not smoothed (wheel speeds: mean of 3 frames)."""
import math

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

import recompute_metrics as R

OUT = R.DATA.parent / "figures"
INK, DIM, GRID, BLUE, ORANGE, GREEN, RED, GOLD = "#191919", "#5d6673", "#e3e8ed", "#257de0", "#e8702a", "#00875f", "#c62f3b", "#b86e00"
plt.rcParams.update({"font.family": ["Segoe UI", "DejaVu Sans"], "font.size": 11, "text.color": INK, "axes.labelcolor": DIM, "xtick.color": DIM, "ytick.color": DIM, "axes.edgecolor": GRID,
                     "axes.spines.top": False, "axes.spines.right": False, "axes.spines.left": False, "axes.spines.bottom": False, "axes.grid": True, "grid.color": GRID, "axes.axisbelow": True,
                     "xtick.major.size": 0, "ytick.major.size": 0, "axes.titlelocation": "left", "axes.titlesize": 12, "legend.frameon": False, "savefig.dpi": 200, "figure.constrained_layout.use": True})
RUNS = {r["label"]: R.Run(r) for r in R.read("runs.csv")}
TURNS = [t for t in R.read("derived_turns.csv") if t["finished"] == "True"]
LEGS = R.read("derived_legs.csv")
num = lambda q, k: np.array([float(x[k]) for x in q])


def save(f, name):
    OUT.mkdir(exist_ok=True)
    f.savefig(OUT / f"{name}.png")
    plt.close(f)


def upright(r, p):
    a = -math.radians(float(r.r["travel_direction_deg"]))
    return p @ np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]]).T


def turning():
    q = sorted(TURNS, key=lambda t: (t["first_turn_of_run"] != "True", abs(float(t["coarse_error_deg"]))))
    n1 = sum(t["first_turn_of_run"] == "True" for t in q)
    f, ax = plt.subplots(figsize=(8.8, 6.2))
    for i, t in enumerate(q):
        y = i + (2 if i >= n1 else 0)
        a, b = abs(float(t["coarse_error_deg"])), abs(float(t["final_error_deg"]))
        ax.plot([a, b], [y, y], color="#cfd6de", lw=2, zorder=1)
        ax.plot(a, y, "o", ms=7.5, color=ORANGE, mec="white", mew=1, zorder=3, label="after the coarse turn" if not i else None)
        ax.plot(b, y, "o", ms=7.5, color=BLUE, mec="white", mew=1, zorder=4, label="after fine correction" if not i else None)
    for s, y, name in ((q[:n1], n1 / 2 - .5, "first turn\nof a run"), (q[n1:], n1 + 2 + (len(q) - n1) / 2 - .5, "later turns:\nstopping time\nalready learned")):
        ax.text(-.35, y, name, ha="right", va="center")
        ax.text(11.1, y, f"{np.abs(num(s, 'coarse_error_deg')).mean():.1f}° → {np.abs(num(s, 'final_error_deg')).mean():.1f}°\nn = {len(s)}", va="center", fontsize=12)
    ax.axvspan(0, 2.7, color=BLUE, alpha=.06, lw=0)
    ax.text(.1, len(q) + 3.2, "shaded: tolerance of the program, judged by its own gyro: 2.7° (2.0° for 45° turns)", color=DIM, fontsize=9, va="bottom")
    ax.set(yticks=[], xlim=(0, 11), ylim=(len(q) + 3.4, -.9), xlabel="absolute difference between measured and target heading, degrees", title=f"Turning error before and after fine correction: all {len(q)} finished turns, camera measurement")
    ax.grid(False, axis="y")
    ax.legend(loc="upper right")
    save(f, "turning_error")


def by_angle():
    f, axs = plt.subplots(1, 2, figsize=(9.6, 3.9), gridspec_kw=dict(width_ratios=(1.5, 1)))
    ax = axs[0]
    for k, a in enumerate((45, 90, 135)):
        q = [t for t in TURNS if abs(abs(float(t["turn_deg"])) - a) < 1]
        for c, col in (("A", BLUE), ("B", GREEN), ("C", ORANGE)):
            v = num([t for t in q if t["session"] == c], "final_error_deg") if any(t["session"] == c for t in q) else []
            ax.plot(v, [k + .13 * ((i % 5) - 2) for i in range(len(v))], "o", ms=7.5, color=col, mec="white", mew=1, label=f"session {c}" if k == 1 else None)
        ax.text(7.1, k, f"mean abs. {np.abs(num(q, 'final_error_deg')).mean():.1f}°\nn = {len(q)}", va="center", fontsize=10)
    ax.axvline(0, color=DIM, lw=1, ls=(0, (4, 3)))
    ax.set(yticks=[0, 1, 2], yticklabels=["45°", "90°", "135°"], ylim=(2.6, -.6), xlim=(-7, 7), xlabel="final heading minus target, degrees (left positive)", title="Final demo: heading at rest after a turn")
    ax.grid(False, axis="y")
    ax.legend(loc="lower left", fontsize=9)
    bx, c4 = axs[1], R.read("cal4_camera_check.csv")
    for i, x in enumerate(c4):
        e, ok = abs(float(x["camera_turn_deg"])) - abs(float(x["target_turn_deg"])), x["status"] == "OK"
        bx.errorbar(e, i, xerr=float(x["camera_uncertainty_deg"]), color=BLUE if ok else DIM, lw=1.4)
        bx.plot(e, i, "o" if ok else "X", ms=8, color=BLUE if ok else DIM, mec="white", mew=1)
    bx.axvline(0, color=DIM, lw=1, ls=(0, (4, 3)))
    bx.set(yticks=range(8), yticklabels=[f"{x['trial']}  {float(x['target_turn_deg']):+.0f}°" for x in c4], ylim=(7.6, -.6), xlim=(-5, 5), xlabel="turned too little ← degrees → too far", title="CAL4 check, two recordings")
    bx.text(-4.9, .62, "X: end frame too early", fontsize=9, color=DIM)
    bx.grid(False, axis="y")
    save(f, "turns_by_angle")


def hold():
    f, axs = plt.subplots(1, 2, figsize=(10, 5.2), gridspec_kw=dict(width_ratios=(1.1, 1)))
    G = (("labelled hold-off, session A", lambda x: x["label"][0] == "L", ORANGE), ("hold on, session A", lambda x: x["session"] == "A" and x["hold"] == "True", BLUE), ("hold on, sessions B, C", lambda x: x["session"] != "A" and x["finished"] == "True", GREEN))
    for k, (name, sel, col) in enumerate(G):
        q = [x for x in LEGS if x["step"] == "1" and sel(x)]
        for x in q:
            r = RUNS[x["label"]]
            p = upright(r, r.p[:r.rest(0).stop] - r.place(-1))
            axs[0].plot(*p.T, color=col, lw=2, solid_capstyle="round")
            axs[0].plot(*p[-1], "o", ms=7, color=col, mec="white", mew=1.2)
        v = num(q, "heading_error_deg")
        axs[1].plot(v, [k + .1 * (i - (len(v) - 1) / 2) for i in range(len(v))], "o", ms=9, color=col, mec="white", mew=1.2)
        axs[1].text(15.5, k - .33, f"mean abs. {np.abs(v).mean():.1f}°, n = {len(v)}", ha="right", fontsize=10)
    axs[0].axvline(0, color=DIM, lw=1, ls=(0, (4, 3)))
    axs[0].set(xlim=(-45, 45), ylim=(-8, 185), xlabel="← left     sideways, mm     right →", ylabel="forward, mm", title="Path of the first leg, axle centre")
    axs[1].axvline(0, color=DIM, lw=1, ls=(0, (4, 3)))
    axs[1].set(yticks=[0, 1, 2], yticklabels=[g[0].replace(", ", ",\n", 1) for g in G], ylim=(2.5, -.6), xlim=(-15, 16), xlabel="degrees (left positive)", title="Heading error at rest after the first leg")
    axs[1].grid(False, axis="y")
    save(f, "heading_hold")


def nominal(kind):
    h = math.sqrt(.5)
    return np.array([(0, 0), (0, 1), (1, 0), (1, 1)]) if kind == "N" else np.array([(0, 0), (0, 1), (1, 1), (1, 0), (0, 0)])


def shapes(name, kind, labels, title):
    f, axs = plt.subplots(1, len(labels), figsize=(2.9 * len(labels), 4.0), sharex=True, sharey=True)
    for ax, l in zip(axs, labels):
        r = RUNS[l]
        w = num([x for x in LEGS if x["label"] == l], "length_mm")
        ideal = nominal(kind)
        size = w.sum() / np.linalg.norm(np.diff(ideal, axis=0), axis=1).sum()
        ax.plot(*(ideal * size).T, color=DIM, lw=1.4, ls=(0, (4, 3)), label="target shape (size: mean measured leg)")
        p = upright(r, r.p[:r.rest(len(r.steps) - 1).stop] - r.place(-1))
        ax.plot(*p.T, color=BLUE, lw=2.3, solid_capstyle="round", solid_joinstyle="round", label="measured path of the axle centre")
        ax.plot(*p[0], "o", ms=8, color=INK, mec="white", mew=1.2, zorder=5, label="start")
        ax.plot(*p[-1], "s", ms=8, color=ORANGE, mec="white", mew=1.2, zorder=5, label="end")
        end = r.place(len(r.steps) - 1) - r.place(-1)
        d = float(np.linalg.norm(upright(r, end[None])[0] - ideal[-1] * size))
        want = float(r.r["end_offset_mm"] or r.r["start_end_gap_mm"])
        assert abs(d - want) < 1.0, (l, d, want)
        ax.set(title=f"{l}" + ("  (90° + 45° turns)" if l[:2] == "NS" else ""), xlabel="mm", aspect="equal")
        ax.text(.5, .02, f"end off by {d:.0f} mm" if kind == "N" else f"start to end {d:.0f} mm", transform=ax.transAxes, ha="center")
    axs[0].set(ylabel="mm", xlim=(-55, 235), ylim=(-62, 215))
    f.suptitle(title, x=.01, ha="left", fontsize=12)
    f.legend(*axs[0].get_legend_handles_labels(), loc="outside lower center", ncols=4, fontsize=9.5)
    save(f, name)


def faults():
    C = (("NS1", 4, "a normal leg"), ("NS2", 4, "right side starts 0.45 s late"), ("X2", 3, "after a turn: right side\ndoes not advance, stop"), ("X1", 1, "from the start: left side\ndoes not advance, stop"))
    f, axs = plt.subplots(2, 4, figsize=(12.4, 6.0), sharey="row", sharex=True)
    for i, (l, step, title) in enumerate(C):
        r = RUNS[l]
        s = r.steps[step - 1]
        left, right = R.wheels(r)
        x = r.t - r.t[s["k0"]] + .05
        k = (x >= 0) & (x <= 1.4)
        axs[0][i].plot(x[k], right[k], color=ORANGE, lw=2.2, label="right wheel (M1)")
        axs[0][i].plot(x[k], left[k], color=BLUE, lw=2.2, label="left wheel (M2)")
        axs[0][i].axhline(0, color=DIM, lw=1)
        axs[0][i].set_title(title, fontsize=11)
        axs[1][i].plot(x[k], r.h[k] - s["target"], color=INK, lw=2.2)
        axs[1][i].axhline(0, color=DIM, lw=1)
        for v in (-30, 30):
            axs[1][i].axhline(v, color=RED, lw=1.4, ls=(0, (4, 3)))
        axs[1][i].set(xlabel="time, s", ylim=(-42, 42), xlim=(0, 1.4))
    axs[0][0].set_ylabel("video-estimated\nwheel speed, mm/s")
    axs[1][0].set_ylabel("heading error, degrees\n(right = negative)")
    axs[1][0].text(.03, -28.5, "stop limit ±30°", color=RED, fontsize=9)
    axs[0][0].legend(loc="lower right", fontsize=9)
    save(f, "wheel_faults")


def program():
    r = RUNS["NS1"]
    t0 = r.t[r.steps[0]["k0"]]
    f, ax = plt.subplots(figsize=(11, 4.4))
    code = ["forward\nleg", "turn RIGHT\n900", "turn RIGHT\n450", "forward\ndiagonal", "turn LEFT\n900", "turn LEFT\n450", "forward\nleg"]
    for i, s in enumerate(r.steps):
        a, b = r.t[s["k0"]] - t0, (r.t[r.steps[i + 1]["k0"]] if i < 6 else r.t[s["k1"]] + .3) - t0
        ax.axvspan(a, b, color=BLUE if s["action"] == "forward" else ORANGE, alpha=.07 if i % 2 == 0 else .13, lw=0)
        ax.plot([a, b], [s["target"]] * 2, color=DIM, lw=1.6, ls=(0, (4, 3)), label="target heading (program)" if not i else None)
        ax.text((a + b) / 2, 24, code[i], ha="center", va="center", fontsize=8.5, family=["Consolas", "DejaVu Sans Mono"])
    k = (r.t > t0 - .3) & (r.t < r.t[r.steps[-1]["k1"]] + .3)
    ax.plot(r.t[k] - t0, r.h[k], color=INK, lw=2, label="measured heading (camera)")
    ax.set(ylim=(-155, 42), xlim=(-.3, r.t[r.steps[-1]["k1"]] - t0 + .3), yticks=[0, -45, -90, -135], xlabel="time, s", ylabel="heading, degrees (left positive)", title="Run NS1: the seven steps of the program and the measured heading")
    ax.legend(loc="lower right")
    save(f, "program_and_heading")


def gyro():
    q = [(abs(RUNS[s["label"]].heading(int(s["step"]) - 1)), abs(float(s["robot_display_deg"]))) for s in R.STEPS if s["robot_display_grade"] == "A" and abs(float(s["target_heading_deg"])) >= 90 and s["session"] == "A"]
    x, y = np.array(q).T
    k = float((x * (y - x)).sum() / (x * x).sum())
    f, ax = plt.subplots(figsize=(7.4, 4.2))
    ax.plot(x, y - x, "o", ms=9, color=BLUE, mec="white", mew=1.2)
    ax.plot([0, 370], [0, 370 * k], color=DIM, lw=1.4, ls=(0, (4, 3)))
    ax.text(110, .5, f"line through 0: {100 * k:.1f} %   (n = {len(x)})")
    ax.set(xlim=(0, 380), ylim=(-6, 1.2), xlabel="heading turned since the start, camera, degrees", ylabel="gyro minus camera, degrees", title="Robot's own heading (display) against the camera, session A")
    save(f, "gyro_and_camera")
    return k, len(x)


def progress():
    f, ax = plt.subplots(figsize=(8.8, 3.3))
    b = [abs(float(x["settled_imu_deg"])) - abs(float(x["target_deg"])) for x in R.read("baseline_2026-12-25.csv")]
    G = (("25 Dec: motors off at the target\n(gyro reading, n = 15)", b, DIM), ("26 Dec: predicted switch-off, coarse turn\n(camera, n = 37)", [abs(float(t["coarse_error_deg"])) for t in TURNS], ORANGE), ("26 Dec: after fine correction\n(camera, n = 37)", [abs(float(t["final_error_deg"])) for t in TURNS], BLUE))
    for i, (n, v, c) in enumerate(G):
        ax.plot(v, i + np.linspace(-.22, .22, len(v)), "o", ms=6, color=c, mec="white", mew=.8)
        ax.text(70, i, f"mean {np.mean(np.abs(v)):.1f}°", va="center", fontsize=12)
    ax.set(yticks=range(3), yticklabels=[g[0] for g in G], ylim=(2.5, -.5), xlim=(-1, 68), xlabel="absolute error or overshoot at rest, degrees", title="How far a turn ended from its target")
    ax.grid(False, axis="y")
    save(f, "progress")


if __name__ == "__main__":
    turning(), by_angle(), hold(), faults(), program(), progress()
    shapes("letter_N", "N", ("N1", "N2", "N3", "NS1", "NS2"), "Letter N, five runs (camera measurement, not smoothed)")
    shapes("square", "square", ("SQ1", "SQ2", "SQ3", "SQ4"), "Square, four runs (camera measurement, not smoothed)")
    print("gyro scale", gyro())
    print(*sorted(p.name for p in OUT.glob("*.png")))
