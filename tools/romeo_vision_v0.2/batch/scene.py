"""Automatic scene annotation for the floor recordings of 2026-12-26: static background, floor tile corners, movement of the camera, board corners.
No manual clicks. Used by analyse_floor.py."""
import math
import sys
from pathlib import Path

import cv2 as cv
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import vision_core as V  # noqa: E402

BOARD = (127.5, 77.0)              # mm, EGo1: measured in a photo of the board against the 15 x 15 mm FPGA package and 2.54 mm pads (+-1.5 mm)


def frames(path):
    c = cv.VideoCapture(str(path))
    out = []
    while True:
        ok, im = c.read()
        if not ok:
            break
        out.append(im)
    fps, count = c.get(cv.CAP_PROP_FPS), c.get(cv.CAP_PROP_FRAME_COUNT)
    c.release()
    if len(out) < count - 3:                               # the reader also ends without an error when memory runs out
        raise V.VisionError(f"{path}: only {len(out)} of {count:.0f} frames could be read")
    while out and out[-1].mean() < 15:                     # black closing frame of the phone app
        out.pop()
    return out, fps


def red_mask(im):
    h = cv.cvtColor(im, cv.COLOR_BGR2HSV)
    m = ((h[..., 0] > 160) | (h[..., 0] < 6)) & (h[..., 1] > 90) & (h[..., 2] > 60)
    return cv.morphologyEx(m.astype(np.uint8), cv.MORPH_OPEN, np.ones((3, 3), np.uint8))


def background(fs, count=41):
    """Median over time: the car disappears wherever it does not stand most of the time."""
    k = np.linspace(0, len(fs) - 1, min(count, len(fs))).astype(int)
    return np.median(np.stack([fs[i] for i in k]), 0).astype(np.uint8)


def refine_line(g, p, q, half=6, step=3, skip=None):
    """Dark grout line near p-q: position of the darkest point across the line every 'step' px, sub-pixel, robust straight fit. -> point, direction, rms, n"""
    p, q = np.float64(p), np.float64(q)
    for _ in range(4):
        d = (q - p) / np.linalg.norm(q - p)
        n = np.array([-d[1], d[0]])
        L = int(np.linalg.norm(q - p) / step)
        s = np.arange(-half, half + 0.01, 0.5)
        P = p + np.outer(np.arange(L) * step, d)
        grid = P[:, None] + s[None, :, None] * n
        prof = cv.remap(g, np.float32(grid[..., 0]), np.float32(grid[..., 1]), cv.INTER_LINEAR, borderMode=cv.BORDER_REPLICATE).astype(float)
        base = np.median(prof, 1, keepdims=True)
        w = np.clip(base - prof - 12, 0, None)
        ok = w.sum(1) > 25
        if skip is not None:
            ok &= skip[np.clip(P[:, 1].astype(int), 0, g.shape[0] - 1), np.clip(P[:, 0].astype(int), 0, g.shape[1] - 1)] == 0
        off = (w * s).sum(1) / np.maximum(w.sum(1), 1e-6)
        x = P[ok] + off[ok, None] * n
        if len(x) < 15:
            return None
        good = np.ones(len(x), bool)
        for _ in range(6):
            c = x[good].mean(0)
            u = np.linalg.svd(x[good] - c)[2][0]
            r = (x - c) @ np.array([-u[1], u[0]])
            good = np.abs(r) < max(0.6, 2.5 * np.median(np.abs(r[good])))
        u = u if u @ d > 0 else -u
        p, q = c + u * ((p - c) @ u), c + u * ((q - c) @ u)
        half = 4
    return c, u, float(np.sqrt(np.mean(r[good] ** 2))), int(good.sum())


def cross(a, b):
    A = np.array([a[1], -b[1]]).T
    t = np.linalg.solve(A, b[0] - a[0])
    return a[0] + t[0] * a[1]


def grid_lines(bg, roi):
    """Long dark straight lines inside roi (x0, y0, x1, y1), as rough segments from a Hough transform of the thin dark structures."""
    x0, y0, x1, y1 = roi
    g = cv.cvtColor(bg, cv.COLOR_BGR2GRAY)
    hat = cv.morphologyEx(g, cv.MORPH_BLACKHAT, np.ones((9, 9), np.uint8))
    m = np.zeros_like(g)
    m[y0:y1, x0:x1] = (hat[y0:y1, x0:x1] > 28) * 255
    seg = cv.HoughLinesP(m.astype(np.uint8), 1, np.pi / 720, 110, minLineLength=170, maxLineGap=14)
    return [] if seg is None else [tuple(map(float, s)) for s in np.reshape(seg, (-1, 4))]


def tile_corners(bg, roi):
    """The four corners of the floor tile the car stands on: two lines across, two lines down. -> TL, TR, BR, BL, dict of line quality"""
    g = cv.GaussianBlur(cv.cvtColor(bg, cv.COLOR_BGR2GRAY), (0, 0), 0.7)
    fam = {"h": [], "v": []}
    for s in grid_lines(bg, roi):
        a = math.degrees(math.atan2(s[3] - s[1], s[2] - s[0])) % 180
        k = "h" if min(a, 180 - a) < 15 else "v" if abs(a - 90) < 15 else None
        if k:
            i = 0 if k == "h" else 1                       # sort key: position across, in the middle of the picture part
            mid = ((roi[0] + roi[2]) / 2, (roi[1] + roi[3]) / 2)
            p, q = np.float64(s[:2]), np.float64(s[2:])
            t = (mid[i] - p[i]) / (q[i] - p[i])
            fam[k].append((float((p + t * (q - p))[1 - i]), s))
    lines, info = {}, {}
    for k in fam:
        groups = []
        for pos, s in sorted(fam[k]):
            if groups and pos - groups[-1][-1][0] < 12:
                groups[-1].append((pos, s))
            else:
                groups.append([(pos, s)])
        length = lambda gr: max(math.hypot(z[1][2] - z[1][0], z[1][3] - z[1][1]) for z in gr)
        groups = [gr for gr in groups if length(gr) > 0.5 * max(map(length, groups))]             # a grout line runs through the whole picture
        if len(groups) != 2:
            raise V.VisionError(f"{k}: grout lines at {[round(gr[0][0]) for gr in groups]} instead of 2")
        for name, gr in zip(("1", "2"), groups):
            s = max(gr, key=lambda z: math.hypot(z[1][2] - z[1][0], z[1][3] - z[1][1]))[1]
            r = refine_line(g, s[:2], s[2:])
            if r is None:
                raise V.VisionError("grout line cannot be refined")
            lines[k + name] = r
            info[k + name] = (round(r[2], 2), r[3])
    return np.array([cross(lines["h1"], lines["v1"]), cross(lines["h1"], lines["v2"]), cross(lines["h2"], lines["v2"]), cross(lines["h2"], lines["v1"])]), info


def stabilise(fs, roi):
    """Moves every frame back onto frame 0 with the static floor texture (the phone slid slowly on its stack of books). Similarity transform; points on
    the car and its shadow are rejected by RANSAC and by distance from the car. -> stabilised frames, table (frame, dx, dy at the centre of the floor, rotation, points, rms)"""
    g0 = V.gray(fs[0])
    m = np.zeros(g0.shape, np.uint8)
    m[roi[1] + 3:roi[3] - 3, roi[0] + 3:roi[2] - 3] = 255
    P = cv.goodFeaturesToTrack(g0, 700, 0.01, 8, mask=m, blockSize=5).reshape(-1, 2)
    c0 = car_centre(fs[0], roi)
    P = P[np.linalg.norm(P - c0, axis=1) > 130]
    mid = np.array([(roi[0] + roi[2]) / 2, (roi[1] + roi[3]) / 2])
    out, table, c, M = [], [], c0, np.eye(2, 3)
    h, w = g0.shape
    for i, f in enumerate(fs):
        now = car_centre(f, roi)
        c = c if now is None else now
        A = np.vstack([M, [0, 0, 1]])
        use = P[np.linalg.norm(P @ A[:2, :2].T + A[:2, 2] - c, axis=1) > 130]
        p, q = V.flow(g0, V.gray(f), use)
        N, inn = cv.estimateAffinePartial2D(p, q, method=cv.RANSAC, ransacReprojThreshold=0.8, maxIters=2000, confidence=0.999)
        k = inn.ravel() > 0
        if k.sum() < 60:
            raise V.VisionError(f"frame {i}: only {k.sum()} static floor points")
        M = N
        r = p[k] @ M[:, :2].T + M[:, 2] - q[k]
        d = M[:, :2] @ mid + M[:, 2] - mid
        table.append((i, float(d[0]), float(d[1]), math.degrees(math.atan2(M[1, 0], M[0, 0])), int(k.sum()), float(np.sqrt((r ** 2).sum(1).mean()))))
        out.append(cv.warpAffine(f, M, (w, h), flags=cv.INTER_CUBIC | cv.WARP_INVERSE_MAP, borderMode=cv.BORDER_REPLICATE))
    return out, table


def write_lossless(path, fs, fps):
    v = cv.VideoWriter(str(path), cv.VideoWriter_fourcc(*"FFV1"), fps, fs[0].shape[1::-1])
    if not v.isOpened():
        raise V.VisionError("FFV1 writer not available")
    for f in fs:
        v.write(f)
    v.release()


def car_centre(im, roi):
    """Centre of the largest red area of about the size of the board."""
    m = red_mask(im)
    m[:roi[1]], m[roi[3]:], m[:, :roi[0]], m[:, roi[2]:] = 0, 0, 0, 0
    m = cv.morphologyEx(m, cv.MORPH_CLOSE, np.ones((11, 11), np.uint8))
    n, l, s, c = cv.connectedComponentsWithStats(m)
    if n < 2:
        return None
    k = 1 + int(np.argmax(s[1:, 4]))
    return c[k]
