"""Yaw display of the EGo1 (right four digits: yaw in 0.1 deg, hexadecimal, two's complement) read from the over-exposed video.
1 blind       every digit is compared with 16 rendered glyphs (same blur and saturation); vision is not used
2 candidates  all values within +-6 deg of the vision heading are compared as whole four-digit numbers; accepted only if the values that fit
              about as well as the best one lie within 1.5 deg. Otherwise the reading is missing. Vision limits the range, it does not choose the value."""
import math
import pickle
from concurrent.futures import ProcessPoolExecutor

import cv2 as cv
import numpy as np

import analyse_floor as A
import measure_floor as M

Z = 5
SEG = [0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F, 0x77, 0x7C, 0x39, 0x5E, 0x79, 0x71]
GLYPH = dict(w=2.58, h=4.5, slant=0.18, blur=1.05, gain=2.85, stroke=0.69, pitch=7.05)        # fitted once to all windows together, without knowing any value
CW, CH = 32, 50                                                                             # cell in pixels


def glyphs():
    q, out = 2 * Z, []
    P = dict(a=(-.5, -1), b=(.5, -1), c=(-.5, 0), d=(.5, 0), e=(-.5, 1), f=(.5, 1))
    for s in SEG:
        im = np.zeros((2 * 13 * Z, 2 * 9 * Z), np.float32)
        c = np.array([im.shape[1] / 2, im.shape[0] / 2])
        for i, (u, v) in enumerate((("a", "b"), ("b", "d"), ("d", "f"), ("e", "f"), ("c", "e"), ("a", "c"), ("c", "d"))):
            if s >> i & 1:
                e = [c + np.array([(P[t][0] * GLYPH["w"] - P[t][1] * GLYPH["h"] / 2 * GLYPH["slant"]) * q, P[t][1] * GLYPH["h"] / 2 * q]) for t in (u, v)]
                cv.line(im, *[tuple(int(x * 16) for x in p) for p in e], 1.0, int(GLYPH["stroke"] * q), cv.LINE_AA, 4)
        im = np.minimum(cv.GaussianBlur(im, (0, 0), GLYPH["blur"] * q) * GLYPH["gain"], 1)
        im = cv.resize(im, (9 * Z, 13 * Z), interpolation=cv.INTER_AREA)
        y, x = im.shape[0] // 2 - CH // 2, im.shape[1] // 2 - CW // 2
        out.append(im[y:y + CH, x:x + CW])
    return np.array(out).reshape(16, -1)


def strip(R, frames, k):
    im = M.view(R, frames, k, (48, 45), (58, 13), 14)[..., 1].astype(np.float32)
    im = cv.rotate(im, cv.ROTATE_180)
    lo, hi = np.percentile(im, 40), np.percentile(im, 99.5)
    return cv.resize(np.clip((im - lo) / (hi - lo), 0, 1), None, fx=Z / 14, fy=Z / 14, interpolation=cv.INTER_AREA)


def costs(im, G):
    """[shift][digit][glyph] mean squared difference; shifts up to 2 mm (the display lies a little higher than the board)."""
    f = cv.copyMakeBorder(im, 40, 40, 40, 40, cv.BORDER_CONSTANT, value=0)
    out = []
    for dy in np.arange(-2.4, 2.5, 0.4):
        for dx in np.arange(-2.4, 2.5, 0.4):
            c = np.array([cv.getRectSubPix(f, (CW, CH), ((18.5 + dx + GLYPH["pitch"] * i) * Z + 40, (5.2 + dy) * Z + 40)).ravel() for i in range(4)])
            out.append(((c[:, None] - G[None]) ** 2).mean(2))
    return np.array(out)


def text(v):
    return f"{int(round(v * 10)) & 0xFFFF:04X}"


def read(im, vision, G):
    D = costs(im, G)
    s = D.min(2).sum(1).argmin()
    h = "".join("%X" % k for k in D[s].argmin(1))
    blind = int(h, 16)
    blind = (blind - 65536 if blind > 32767 else blind) / 10
    cand = np.round(np.arange(math.ceil((vision - 6) * 10), math.floor((vision + 6) * 10) + 1) / 10, 1)
    dig = np.array([[int(c, 16) for c in text(v)] for v in cand])
    cost = D[:, np.arange(4)[None], dig].sum(2)              # [shift][candidate]
    c = cost.min(0)
    b = int(c.argmin())
    near = cand[c < c[b] * 1.12 + 0.002]
    free = D[s].min(1).sum()                                 # best possible with any digits
    ok = np.ptp(near) <= 1.5 and c[b] < 1.6 * free and c[b] < 0.11
    return dict(blind=blind, blind_hex=h, value=float(cand[b]) if ok else None, best=float(cand[b]), lo=float(near.min()), hi=float(near.max()), cost=float(c[b]), free=float(free))


def one(job):
    work, n, windows = job
    cv.setNumThreads(2)
    R, frames, G = M.Run(work, n), A.scene.frames(work / f"st_{n}.avi")[0], glyphs()
    out = []
    for i, (a, b) in enumerate(windows[1:]):
        last = i + 2 == len(windows)
        k = list(range(a, b))
        k = k[len(k) // 3:][-12:] if not last else k[-25:-1]
        im = strip(R, frames, k)
        out.append(dict(step=i + 1, vision=float(np.median(R.a[a:b])), frames=len(k), **read(im, float(np.median(R.a[a:b])), G)))
    return n, out


def main(work):
    d = pickle.load(open(work / "measure.pkl", "rb"))
    with ProcessPoolExecutor(6) as ex:
        d["display"] = dict(ex.map(one, [(work, n, d["runs"][n]["windows"]) for n in A.IDS]))
    pickle.dump(d, open(work / "measure.pkl", "wb"))
    hits = [abs(q["blind"] - q["vision"]) < 4 for v in d["display"].values() for q in v]
    print("blind reading within 4 deg of vision:", sum(hits), "of", len(hits), "(chance about 0.1 % each)")
    e = []
    for n, v in d["display"].items():
        for q in v:
            print(n, q["step"], f"vision {q['vision']:+7.1f}  blind {q['blind_hex']} {q['blind']:+8.1f}  read", "missing" if q["value"] is None else f"{q['value']:+.1f}", f"[{q['lo']:+.1f} .. {q['hi']:+.1f}] cost {q['cost']:.3f} free {q['free']:.3f} n {q['frames']}")
            e += [q["value"] - q["vision"]] if q["value"] is not None else []
    e = np.array(e)
    print("readings", len(e), "of", len(hits), "display - vision: mean %.2f sd %.2f mean abs %.2f max %.2f" % (e.mean(), e.std(), np.abs(e).mean(), np.abs(e).max()))


if __name__ == "__main__":
    main(A.Path(__import__("sys").argv[1]))
