"""Synthetic overhead videos with exactly known car rotation (pinhole camera, floor plane, car top plane above the floor).
Everything here is SIMULATED: it tests the algorithms, not the accuracy of a real recording."""
import math
from pathlib import Path

import cv2 as cv
import numpy as np

W, H = 1280, 720
A4 = [(-420.0, -330.0), (-123.0, -330.0), (-123.0, -120.0), (-420.0, -120.0)]     # mm on the floor, x right, y up (seen from above)
EXTRA = [(420.0, 300.0), (420.0, -300.0), (-400.0, 300.0)]                       # more floor marks


def camera(tilt=0.0, pan=30.0, height=1500.0, f=1500.0):
    """World (mm, z up) -> pixel for a camera above the origin, tilted by 'tilt' degrees towards direction 'pan'."""
    t, p = math.radians(tilt), math.radians(pan)
    axis = np.array([-math.sin(p), math.cos(p), 0.0])
    R0 = np.diag([1.0, -1.0, -1.0])                              # looking straight down, image x = world x, image y = -world y
    R = R0 @ cv.Rodrigues(axis * t)[0]
    c = R.T @ np.array([0, 0, -height])                          # camera centre: 'height' mm from the origin along the optical axis
    K = np.array([[f, 0, W / 2], [0, f, H / 2], [0, 0, 1.0]])
    return K @ np.hstack([R, (-R @ c)[:, None]])


def plane(P, z, M=np.eye(3)):
    """Homography from plane coordinates (mm at height z, after the planar motion M) to pixels."""
    return np.stack([P[:, 0], P[:, 1], P[:, 2] * z + P[:, 3]], 1) @ M


def project(P, pts, z=0.0):
    q = plane(P, z) @ np.c_[np.asarray(pts, float), np.ones(len(pts))].T
    return (q[:2] / q[2]).T


def motion(deg, x=0.0, y=0.0):
    a = math.radians(deg)
    return np.array([[math.cos(a), -math.sin(a), x], [math.sin(a), math.cos(a), y], [0, 0, 1.0]])


def texture(rng, w, h, cells, lo=40, hi=220):
    t = cv.resize(rng.integers(lo, hi, (cells * h // w + 1, cells), np.uint8), (w, h), interpolation=cv.INTER_CUBIC)
    return cv.cvtColor(t, cv.COLOR_GRAY2BGR)


def card(rng, kind):
    """Car top, 2 px per mm, 150 x 110 mm."""
    w, h = 300, 220
    if kind == "plain":                                          # almost no texture
        img = np.full((h, w, 3), 120, np.uint8)
        cv.rectangle(img, (6, 6), (w - 7, h - 7), (150, 150, 150), 2)
        return img
    if kind == "symmetric":                                      # identical after 180 deg
        img = np.full((h, w, 3), 90, np.uint8)
        half = [(40, 40, 60, 30), (120, 70, 25, 40), (30, 90, 45, 10), (200, 30, 50, 25)]
        for x, y, a, b in half:
            for q in ((x, y, a, b), (w - x - a, h - y - b, a, b)):
                cv.rectangle(img, q[:2], (q[0] + q[2], q[1] + q[3]), (230, 230, 230), -1)
        return img
    img = texture(rng, w, h, 14, 60, 160)
    for _ in range(40):
        p = tuple(int(v) for v in rng.integers(10, (w - 20, h - 20)))
        cv.rectangle(img, p, (p[0] + int(rng.integers(6, 30)), p[1] + int(rng.integers(6, 22))), tuple(int(v) for v in rng.integers(0, 255, 3)), -1)
    return img


def profile(angle, fps, coarse_error=0.0, still=0.3):
    """Yaw over time (function of s) and duration: still, fast turn (about 320 deg/s), still, small correction, still."""
    first = angle + coarse_error
    t1 = still + max(0.25, abs(first) / 200.0)

    def ease(u):
        u = min(1.0, max(0.0, u))
        return u * u * (3 - 2 * u)
    end = t1 + 0.4 + (0.15 if coarse_error else 0.0) + still

    def f(t):
        return first * ease((t - still) / (t1 - still)) + (angle - first) * ease((t - t1 - 0.4) / 0.15 if coarse_error else 0.0)
    return f, end


def make(path, turns, fps=60, tilt=0.0, height=60.0, kind="texture", noise=3.0, blur=0.5, seed=1, coarse_error=0.0, shift=(12.0, -8.0),
         occlude=None, shake=0.0, light=0.0, codec="mp4v", at=(0.0, 0.0), heading=None):
    """turns: list of angles (deg, CCW +), one after the other. Returns a dict with the ground truth of every turn (frames, angle, ROI)."""
    rng = np.random.default_rng(seed)
    P = camera(tilt)
    floor = texture(rng, 1800, 1400, 60, 130, 190)               # 1 px per mm, centred
    for _ in range(60):                                          # dirt, joints: something the camera check can hold on to
        q = tuple(int(v) for v in rng.integers(20, (1780, 1380)))
        cv.rectangle(floor, q, (q[0] + int(rng.integers(8, 30)), q[1] + int(rng.integers(6, 16))), (90, 95, 100), -1)
    cv.fillPoly(floor, [np.int32([(x + 900, 700 - y) for x, y in A4])], (250, 250, 250))
    F = np.array([[1, 0, -900.0], [0, -1, 700.0], [0, 0, 1]])     # floor texture px -> mm
    top = card(rng, kind)
    C = np.array([[0.5, 0, -75.0], [0, -0.5, 55.0], [0, 0, 1]])   # card px -> mm (car frame)
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    out = cv.VideoWriter(str(path), cv.VideoWriter_fourcc(*codec), fps, (W, H))
    assert out.isOpened()
    ground = cv.warpPerspective(floor, plane(P, 0) @ F, (W, H), borderValue=(110, 110, 110)).astype(np.float32)
    pool = rng.normal(0, noise, (H + 64, W + 64, 3)).astype(np.float32)      # sensor noise: one field, shifted at random per frame
    truth, base, x0, y0, n = [], float(rng.uniform(-20, 20)), *at, 0
    base = base if heading is None else heading
    for turn in turns:
        if isinstance(turn, dict):                           # whole run: turn["pose"](t) -> heading, x, y of the card centre; turn["end"] in s
            pose, end, turn = turn["pose"], turn["end"], 0.0
            f = None
        else:
            pose = None
            f, end = profile(turn, fps, coarse_error * np.sign(turn))
        count = int(end * fps)
        start = n
        for i in range(count):
            img = ground.copy()
            subs = 5 if blur else 1
            acc = alpha = 0.0
            for q in range(subs):
                t = (i + (q / subs) * blur) / fps
                if pose:
                    M = motion(*pose(t))
                else:
                    a = f(t)
                    k = a / turn if turn else min(1.0, t / end)
                    M = motion(base + a, x0 + shift[0] * k, y0 + shift[1] * k)
                G = plane(P, height, M) @ C
                if q == 0:
                    c = (G @ (150, 110, 1))
                    ox, oy = (int(np.clip(c[0] / c[2] - 130, 0, W - 260)), int(np.clip(c[1] / c[2] - 130, 0, H - 260)))
                L = np.array([[1, 0, -ox], [0, 1, -oy], [0, 0, 1.0]]) @ G
                m = cv.warpPerspective(np.ones(top.shape[:2], np.float32), L, (260, 260))[..., None]
                acc = acc + cv.warpPerspective(top, L, (260, 260)).astype(np.float32) * m
                alpha = alpha + m
            win = img[oy:oy + 260, ox:ox + 260]
            win[:] = win * (1 - alpha / subs) + acc / subs
            u = i / count
            if light:
                img = img * (1 + light * u)
            if occlude and occlude[0] <= u <= occlude[1]:
                cv.rectangle(img, (W // 2 - 90, 0), (W // 2 + 90, H), (60, 90, 140), -1)
            if shake:
                img = cv.warpAffine(img, cv.getRotationMatrix2D((W / 2, H / 2), shake * u, 1.0), (W, H), borderMode=cv.BORDER_REPLICATE)
            dx, dy = rng.integers(0, 64, 2)
            out.write(np.clip(img + pool[dy:dy + H, dx:dx + W], 0, 255).astype(np.uint8))
            n += 1
        box = project(P, [((motion(*pose(0)) if pose else motion(base, x0, y0)) @ (x, y, 1))[:2] for x, y in ((-70, -50), (70, -50), (70, 50), (-70, 50))], height)
        truth.append(dict(start=start, end=n - 1, angle=turn, poly=box.tolist()))
        base, x0, y0 = base + turn, x0 + shift[0], y0 + shift[1]
    out.release()
    return dict(path=str(path), fps=fps, turns=truth, P=P, ref=[(*map(float, p), *A4[i]) for i, p in enumerate(project(P, A4))],
                ref_extra=[(*map(float, p), *EXTRA[i]) for i, p in enumerate(project(P, EXTRA))])


def course(steps, side=230.0, axle=(-28.0, 36.0), at=(-150.0, -150.0), speed=240.0, drift=0.0, pause=0.45):
    """Known run for make(): steps like "FRFLF" (F side, D diagonal, digits after R / L: angle, e.g. "F R135 D L135 F").  axle: position of
    the point between the wheels on the card (mm).  drift: turn (deg) during every leg.  -> dict for make(), true axle corners, headings"""
    keys, h, p, t = [], 0.0, np.array(at, float), 0.5
    pts, heads = [p.copy()], []
    ease = lambda u: u * u * (3 - 2 * u)
    for s in steps.split():
        if s[0] in "FD":
            L = side * (math.sqrt(2) if s[0] == "D" else 1)
            T = L / speed + 0.15
            keys.append((t, T, h, drift, p.copy(), L))
            n = 200                                          # same integration as in pose()
            for i in range(n):
                a = math.radians(h + drift * ease((i + 0.5) / n))
                p += L * (ease((i + 1) / n) - ease(i / n)) * np.array([-math.sin(a), math.cos(a)])
            h += drift
            pts.append(p.copy())
        else:
            d = float(s[1:]) * (1 if s[0] == "L" else -1)
            T = abs(d) / 190 + 0.1
            keys.append((t, T, h, d, p.copy(), 0.0))
            h += d
        heads.append(h)
        t += T + pause
    table = {}

    def pose(q):
        k = max((i for i, z in enumerate(keys) if z[0] <= q), default=None)
        if k is None:
            hh, c = 0.0, np.array(at, float)
        else:
            t0, T, h0, d, p0, L = keys[k]
            u = min(1.0, (q - t0) / T)
            hh, c = h0 + d * ease(u), p0.copy()
            if L:
                n = 200
                if k not in table:
                    a = np.radians(h0 + d * np.array([ease((i + 0.5) / n) for i in range(n)]))
                    dl = L * np.diff([ease(i / n) for i in range(n + 1)])
                    table[k] = np.vstack([[0, 0], np.cumsum(np.c_[-np.sin(a) * dl, np.cos(a) * dl], 0)])
                z = u * n
                i = min(n - 1, int(z))
                c = c + table[k][i] + (z - i) * (table[k][i + 1] - table[k][i])
        a = math.radians(hh)
        return hh, c[0] - math.cos(a) * axle[0] + math.sin(a) * axle[1], c[1] - math.sin(a) * axle[0] - math.cos(a) * axle[1]
    return dict(pose=pose, end=t + 0.3), np.array(pts), heads
