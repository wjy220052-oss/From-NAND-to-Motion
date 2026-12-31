"""Number of correction pulses of a turn from the times in a video: every pulse costs relay time 120 ms, the pulse, and a standstill check of at least
300 ms. Calibrated and tested on closed-loop simulations with known counts (tools/test_final_demo.py plants), then applied to the recordings.
gap = start of the next step - moment the coarse turn has slowed below 25 deg/s."""
import numpy as np


def slow(t, a, k0, k1):
    """Time at which the rate of the coarse turn falls below 25 deg/s after its peak (interpolated)."""
    w = np.abs(np.gradient(a, t))
    p = k0 + int(np.argmax(w[k0:k1 + 1] > 0.8 * w[k0:k1 + 1].max()))
    for i in range(p, min(k1 + 6, len(t) - 1)):
        if w[i + 1] < 25:
            return t[i] + (t[i + 1] - t[i]) * np.clip((w[i] - 25) / max(w[i] - w[i + 1], 1e-6), 0, 1)
    return None


def sim_table(files, seed=0):
    import pickle
    rng, out = np.random.default_rng(seed), []
    for f in files:
        for q in pickle.load(open(f, "rb")):
            P = np.array([[p[0] / 1000, p[3], p[4], p[5]] for p in q["path"]])
            on = np.where(np.abs(P[:, 2]) > 1)[0]
            first = P[on[0], 0] - (0.14 if q["kinds"][0] == "F" else 0.0)         # start of the first step
            tv = np.arange(P[0, 0], P[-1, 0], 1 / 30) + rng.uniform(0, 1 / 30)
            a = np.interp(tv, P[:, 0], P[:, 1]) + rng.normal(0, 0.08, len(tv))
            s = first
            for i, r in enumerate(q["rec"]):
                e = s + r[3] / 1000
                if q["kinds"][i] != "F":
                    nxt = e + (0.14 if i + 1 < len(q["kinds"]) and q["kinds"][i + 1] == "F" else 0.03)
                    k0, k1 = np.searchsorted(tv, s), np.searchsorted(tv, e)
                    c = slow(tv, a, k0, k1)
                    out.append((nxt + rng.uniform(-0.5, 0.5) / 30 - c, r[5], q["kinds"][i + 1] if i + 1 < len(q["kinds"]) else "end"))
                s = e
    return out


def fit(tab):
    """One offset per kind of the following event (leg: relay first; turn; end of the program), one common time per pulse. -> offsets, slope, estimates"""
    kinds = {"F": 0, "R": 1, "L": 1, "end": 2}
    g, n, k = np.array([x[0] for x in tab]), np.array([x[1] for x in tab]), np.array([kinds[x[2]] for x in tab])
    A = np.stack([k == 0, k == 1, k == 2, n], 1).astype(float)
    c = np.linalg.lstsq(A, g, rcond=None)[0]
    return c, (g - c[k]) / c[3], n


if __name__ == "__main__":
    import sys
    t = sim_table(sys.argv[1:])
    c, e, n = fit(t)
    print("gap = offset (leg %.3f, turn %.3f, end %.3f) + %.3f * n" % tuple(c), "exact %d of %d, within 1: %d" % ((np.round(e) == n).sum(), len(n), (np.abs(np.round(e) - n) <= 1).sum()), "largest residual %.2f pulses" % np.abs(e - n).max())
    for k in range(6):
        print(k, np.round(e[n == k], 2))
