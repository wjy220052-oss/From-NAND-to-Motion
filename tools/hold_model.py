#!/usr/bin/env python3
"""Fast model of Drive.go(): choice and stability margin of the heading hold.  SIMULATION with assumed wheel differences.
  python tools/hold_model.py       table: gain (duty per deg), look-ahead (ms), learning of the wheel difference"""
import math
import os
import random
import sys
from concurrent.futures import ProcessPoolExecutor
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from path_model import Wheels  # noqa: E402


def leg(ms, seed, div=4, look=8, learn=1, on=True, side=0, h0=0.0, relay=True, extra_delay=0, **plant):
    """One leg with the integer arithmetic of Drive.mo. -> (largest error, final heading, sideways error in mm, length in mm, side, changes of sign)"""
    rng = random.Random(seed)
    p = Wheels(seed=seed, **{**dict(lag=10, scatter=0.15, bump=4.0), **plant})
    p.yaw = h0
    hist, cmd, worst, flips, last = [], [], 0, 0, 0
    pi, pt, pe = rng.randrange(10), rng.randrange(20), rng.randrange(5)
    imu = tel = (0, 0)
    out, c, clamp = (0, 0), 0, lambda v, m: max(-m, min(m, v))
    part = lambda v, n: int(math.copysign(min(abs(v) // n, 99), v))
    for t in range(ms + 1100):
        if t % 10 == pi:
            hist.append((round(p.yaw * 10), round(p.w * 10)))
            imu = hist[-1 - extra_delay // 10] if len(hist) > extra_delay // 10 else (round(h0 * 10), 0)
        if t % 20 == pt:
            tel, new = imu, None
        if t % 20 == 0 and t < ms:
            y, g = tel
            err = -y
            worst = max(worst, abs(err))
            d = 160 if t < 100 else 120
            c = 0
            if on:
                if learn:
                    side = clamp(side + clamp(err, 16) * learn, 320)
                c = clamp(part(err - (part(g, look) if look else 0), div) + part(side, 16), 35)
            if c * last < 0:
                flips += 1
            last = c or last
            cmd.append((t + 2, (clamp(d + c, 160), clamp(d - c, 160))))
        if t == ms:
            cmd.append((t + 1, (0, 0)))
        if t % 5 == pe:
            while cmd and cmd[0][0] <= t:
                out = cmd.pop(0)[1]
        p.step(out[0], out[1] if relay or t >= 100 else 0, 0.001)
    return worst / 10, p.yaw, 1000 * p.x, 1000 * p.y, side, flips


CASES = [dict(right=1 + s * k, left=1 - s * k, seed=i) for k in (0, 0.05, 0.10) for s in ((1,) if not k else (1, -1)) for i in range(12)]
PLANTS = {"nominal": {}, "sluggish": dict(tau=0.15, coast=0.16), "late 30 ms": dict(extra_delay=30), "twice as strong": dict(wss=650.0, dead=60.0)}


def table(job):
    name, kw = job
    row = f"{name:34s}"
    for pn, pk in PLANTS.items():
        r = [leg(1180, c["seed"], right=c["right"], left=c["left"], **kw, **pk) for c in CASES]
        rms = lambda k: math.sqrt(sum(x[k] ** 2 for x in r) / len(r))
        row += f" | {rms(1):4.1f} {max(abs(x[1]) for x in r):5.1f} {rms(2):4.0f} {sum(x[5] for x in r) / len(r):4.1f}"
    return row


if __name__ == "__main__":
    jobs = [("off, relay not closed first", dict(on=False, relay=False)), ("off", dict(on=False))]
    jobs += [(f"{10 / d:.1f} duty/deg, ahead {1000 // l if l else 0} ms, learn {i}", dict(div=d, look=l, learn=i))
             for d in (8, 4, 2) for l in (0, 16, 8, 5) for i in (0, 1, 3)]
    print("final heading rms / max (deg), sideways rms (mm), changes of sign of the correction;  1.18 s, wheel difference 0, 10, 20 %")
    print(" " * 34 + "".join(f" | {n:21s}" for n in PLANTS))
    with ProcessPoolExecutor(16) as ex:
        print("\n".join(ex.map(table, jobs)))
