#!/usr/bin/env python3
"""Model study of the fine correction (cal4).  SIMULATION with assumed friction; no measured pulse data exist yet.
Rule under test (same as programs/motion Move.trim): pulse = base + error / slope with duty 160; base is learned from every pulse.
  python tools/trim_model.py"""
import random
from concurrent.futures import ProcessPoolExecutor
from stop_model import Plant

SLOPE = {"both": 6, "one": 3}            # 0.1 deg per ms of pulse
LIMIT = {"both": 60, "one": 90}


def pulse(plant, ms, wheels, start_y):
    """Degrees turned by one pulse from standstill until the next standstill."""
    y0 = plant.y
    for t in range(1500):
        on = 160 if t < ms else 0
        plant.step(on, on if wheels == "both" else 0, 0.001)
        if t > ms and plant.w < 0.3:
            break
    plant.w = 0.0
    plant.push = 0.0
    return plant.y - y0


def table(wheels, **kw):
    return [round(pulse(Plant(**kw), n, wheels, 0), 1) for n in (5, 10, 15, 20, 30, 40, 60)]


def session(wheels, seed, base0, tol_rel=0.03, tol_abs=2.0, nmax=5, **kw):
    """24 turns with a random coarse error; base is kept between the turns. Returns (rate of turns inside, mean pulses, worst final error)."""
    r = random.Random(seed)
    base, inside, count, worst = base0, 0, 0, 0.0
    for turn in range(24):
        target = 90 if turn % 4 < 2 else 45
        tol = max(tol_abs, tol_rel * target)
        e = r.gauss(0, 6)
        n = flips = 0
        while abs(e) > tol and n < nmax and flips < 2:
            ms = min(LIMIT[wheels], max(3, int(base + 10 * abs(e) / SLOPE[wheels])))
            p = Plant(rng=r, **kw)
            got = pulse(p, ms, wheels, 0)
            old, e = e, e - got * (1 if e > 0 else -1)
            n += 1
            if got < 0.5:
                base = min(base + 8, 60)
            else:
                d = int(10 * (got - abs(old)) / SLOPE[wheels] / 2)
                base = max(-20, min(60, base - max(-10, min(10, d))))
            flips += old * e < 0 and abs(e) > tol
        inside += abs(e) <= tol
        count += n
        if turn >= 4:
            worst = max(worst, abs(e))
    return inside / 24, count / 24, worst


def case(args):
    wheels, kw = args
    q = [session(wheels, i, 0, **kw) for i in range(8)]
    return wheels, kw, table(wheels, **{**kw, "scatter": 0}), sum(x[0] for x in q) / 8, sum(x[1] for x in q) / 8, max(x[2] for x in q)


if __name__ == "__main__":
    jobs = [(w, dict(law=law, lag=lag, scatter=sc)) for w in ("both", "one") for law in ("viscous", "dry") for lag, sc in ((0, 0.1), (10, 0.2), (30, 0.2), (30, 0.4))]
    print("degrees after a pulse of 5 10 15 20 30 40 60 ms | turns inside the tolerance, pulses per turn, worst error from the 5th turn on")
    with ProcessPoolExecutor(16) as ex:
        for w, kw, t, a, b, c in ex.map(case, jobs):
            print(f"{w:4s} {kw['law']:8s} lag {kw['lag']:2d} scatter {kw['scatter']:.1f}: {t} | {100 * a:3.0f} %  {b:.1f}  {c:4.1f}")
