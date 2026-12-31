"""Turns the measurements into numbers: every step of every run, statistics per experiment. All 12 recordings are used."""
import math
import pickle
from pathlib import Path

import numpy as np

import analyse_floor as A
import measure_floor as M
import runpath

GROUP = {"leg": "直行（航向保持关）", "turn135": "135° 转向", "N": "字母 N", "square": "正方形", "splitN": "字母 N（90°＋45°）", "failed": "中途停车（第一段直行）", "failedN": "字母 N，第三步停车", "haltedN": "字母 N，右转中途停住"}
STOPPED = {("failed", 0), ("failedN", 2)}             # legs in which one wheel did not drive: the car only swings, which looks like a turn
SCALE_U = 0.013                     # relative: board length 127.5 +- 1.5 mm (1.2 %), photo match 0.2 %, enlargement per video 0.3 %
wrap = lambda a: (a + 180) % 360 - 180


def true_kind(R):
    return M.PROGRAM[R.kinds]


def build(work):
    d = pickle.load(open(work / "measure.pkl", "rb"))
    runs, axle_mm = {}, d["axle"]
    for n in A.IDS:
        R = M.Run(work, n)
        r = dict(R=R, n=n, kind=true_kind(R), axle=R.point(A.GEOM[n][0] if A.GEOM else axle_mm) / R.sc, w=d["runs"][n]["windows"], direct=d["runs"][n]["direct"], ecc=d["runs"][n]["ecc"],
                 display=d["display"][n], leds=d["runs"][n]["leds"], led_text=None)
        q = np.array([R.up(R.A[:2, :2] @ v + R.A[:2, 2]) for v in np.array([[127.5, 38.65], [0, 38.65]])])
        f = q[1] - q[0]                                     # the car drives away from connector J5
        r["front"] = math.degrees(math.atan2(-f[0], f[1]))  # direction of the board axis in the first frame; 0 = +y, CCW positive
        runs[n] = r
    # direction in which the car really rolls, against the board axis: mean over all legs with heading hold
    off = []
    for r in runs.values():
        R = r["R"]
        for i, s in enumerate(R.steps):
            if s["kind"] == "直行":
                a, b = np.median(r["axle"][slice(*r["w"][i])], 0), np.median(r["axle"][slice(*r["w"][i + 1])], 0)
                k0, k1 = np.searchsorted(R.t, s["start_s"]), np.searchsorted(R.t, s["end_s"])
                mean_h = float(np.mean(R.a[k0:k1 + 1]))
                c = math.degrees(math.atan2(-(b - a)[0], (b - a)[1]))
                off.append((r["n"], i, wrap(c - mean_h - r["front"])))
    o = np.array([x[2] for x in off if not x[0].startswith("01001010")])
    roll = float(np.median(o)) if len(o) else 0.0
    for r in runs.values():
        R, st = r["R"], []
        tg = M.TARGETS[r["kind"]]
        r["roll"] = A.GEOM[r["n"]][1] if A.GEOM else roll
        base = r["front"] + r["roll"]                            # direction of travel for heading 0
        rest = [np.median(r["axle"][slice(*q)], 0) for q in r["w"]]
        hs = [float(np.median(R.a[slice(*q)])) for q in r["w"]]
        for i, s in enumerate(R.steps):
            k0, k1 = int(np.searchsorted(R.t, s["start_s"] - 1e-6)), int(np.searchsorted(R.t, s["end_s"] - 1e-6))
            three = [x for x in (hs[i + 1], r["direct"][i], r["ecc"][i]) if x is not None]
            u = math.hypot(np.ptp(three), 0.5)              # methods against each other, plus 0.5 deg for a car top that is not exactly level
            e = dict(run=r["n"], kind=r["kind"], step=i + 1, action="F" if (r["kind"], i) in STOPPED else {"直行": "F", "左转": "L", "右转": "R"}[s["kind"]], start_s=s["start_s"], end_s=s["end_s"],
                     target=tg[i], heading=hs[i + 1], heading_u=u, error=hs[i + 1] - tg[i], change=hs[i + 1] - hs[i], direct=r["direct"][i], ecc=r["ecc"][i], k0=k0, k1=k1)
            q = r["display"][i]
            # A: the blind reading (no use of vision) and the unambiguous reading are the same number; B: unambiguous only with the vision range
            grade = None if q["value"] is None else "A" if q["blind"] == q["value"] else "B"
            e.update(display=q["value"], display_grade=grade)
            v = rest[i + 1] - rest[i]
            if e["action"] == "F":
                D = A.rot(base + tg[i]) @ np.array([0.0, 1.0])
                N = np.array([-D[1], D[0]])                 # to the left of the wanted direction
                seg = r["axle"][k0:k1 + 1]
                L = float(np.linalg.norm(v))
                n0 = np.array([-v[1], v[0]]) / L
                dev = (seg - rest[i]) @ n0
                coarse = seg[::3] if (len(seg) - 1) % 3 == 0 else np.vstack([seg[::3], seg[-1]])
                e.update(length=L, length_u=math.hypot(SCALE_U * L, 1.5), path_length=float(np.linalg.norm(np.diff(coarse, axis=0), axis=1).sum()), sideways=float(v @ N),
                         course=wrap(math.degrees(math.atan2(-v[0], v[1])) - base), bow=float(dev[np.argmax(np.abs(dev))]),
                         swing=float(np.max(np.abs(R.a[k0:k1 + 1] - tg[i]))), start_error=hs[i] - tg[i])
                sp = np.linalg.norm(np.gradient(r["axle"], R.t, axis=0), axis=1)[k0:k1 + 1]
                e["speed"] = float(np.percentile(sp, 80))
            else:
                e.update(turn_target=tg[i] - (tg[i - 1] if i else 0), turn_error=(hs[i + 1] - hs[i]) - (tg[i] - (tg[i - 1] if i else 0)), axle_shift=float(np.linalg.norm(v)),
                         peak_rate=float(np.max(np.abs(np.gradient(R.a, R.t))[k0:k1 + 1])))
            st.append(e)
        r["steps"], r["rest"], r["base"] = st, np.array(rest), base
        r["duration"] = st[-1]["end_s"] - st[0]["start_s"]
        L = r["leds"][-6:].mean(0)
        r["led_end"] = bool(min(L[0], L[14]) > np.median(L) + 60)
        r["led_code"] = 0 if L[14] < np.median(L) + 60 else 1 if L[0] > np.median(L) + 60 else 8 if L[3] > np.median(L) + 60 else -1       # stop reason: 1 complete, 8 OFF COURSE (only value above 7)
        if r["kind"] in ("N", "square", "splitN"):
            c = [r["rest"][0]] + [r["rest"][i + 1] for i, e in enumerate(st) if e["action"] == "F"]
            c = np.array(c)
            ideal = runpath.ideal("square" if r["kind"] == "square" else "N")
            side, fit, res = runpath.fit_shape(ideal, c)
            ideal2 = ideal @ A.rot(r["base"]).T              # same start and start direction, side = mean leg / nominal length: nothing fitted to the path but the size
            legs = np.array([e["length"] for e in st if e["action"] == "F"])
            nominal = np.linalg.norm(np.diff(ideal, axis=0), axis=1)
            size = float(legs.sum() / nominal.sum())
            plan = ideal2 * size + c[0]
            r.update(corners=c, side_fit=side, fit=fit, fit_res=res, plan=plan, size=size, end_offset=float(np.linalg.norm(c[-1] - plan[-1])), gap=float(np.linalg.norm(r["rest"][-1] - r["rest"][0])),
                     total=float(legs.sum()))
    return dict(runs=runs, roll=roll, roll_sd=float(np.std(o)), off=off, axle=d["axle"], axle_all=d["axle_all"], axle_runs=d["axle_runs"])


def stat(x):
    x = np.array([v for v in x if v is not None], float)
    if not len(x):
        return dict(n=0)
    return dict(n=len(x), mean=float(x.mean()), mae=float(np.abs(x).mean()), sd=float(x.std(ddof=1)) if len(x) > 1 else None, max=float(np.abs(x).max()), min=float(x.min()), top=float(x.max()))


if __name__ == "__main__":
    B = build(Path(__import__("sys").argv[1]))
    print("roll direction against board axis %.2f +- %.2f" % (B["roll"], B["roll_sd"]))
    f = lambda v, d=1: "   -  " if v is None else f"{v:+.{d}f}"
    for r in B["runs"].values():
        print(r["n"], r["kind"], "%.2f s" % r["duration"], "END" if r["led_end"] else "no END", *(["size %.0f end off %.0f gap %.0f fit side %.0f rms %.1f max %.1f" % (r["size"], r["end_offset"], r["gap"], r["side_fit"], np.sqrt((r["fit_res"] ** 2).mean()), r["fit_res"].max())] if "size" in r else []))
        for e in r["steps"]:
            print(f"   {e['step']}{e['action']} tgt {e['target']:+4d} head {e['heading']:+7.1f}+-{e['heading_u']:.1f} err {e['error']:+5.1f} disp {f(e['display'])}{e['display_grade'] or ''}",
                  (f"len {e['length']:.0f}+-{e['length_u']:.0f} path {e['path_length']:.0f} side {e['sideways']:+.0f} course {e['course']:+.1f} bow {e['bow']:+.0f} swing {e['swing']:.1f} v {e['speed']:.0f}" if e["action"] == "F"
                   else f"turn {e['change']:+.1f} terr {e['turn_error']:+.1f} shift {e['axle_shift']:.0f} rate {e['peak_rate']:.0f}"), "%.2f-%.2f" % (e["start_s"], e["end_s"]))
