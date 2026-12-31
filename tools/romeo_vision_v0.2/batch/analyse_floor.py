#!/usr/bin/env python3
"""Batch analysis of the floor recordings of 2026-12-26 (final_demo): no manual clicks, original files are only read.
  python analyse_floor.py <folder with the videos> <work folder> [prep] [track] [measure]
Environment FLOOR_BATCH=2 selects the second batch (runs cut out of two recordings), 3 the three recordings between the batches.
prep     stabilise every video on its first frame, floor tile corners                         -> st_*.avi, <id>.json
track    board pose in the first frame (photo of the board), tracking with runpath.py         -> <id>.pose.json, rp/
measure  common rotation centre, headings by three methods, status LEDs, yaw display          -> measure.pkl
Lengths: the floor tile (600 mm) only removes the perspective; the scale of the car plane comes from the board itself (127.5 mm)."""
import csv
import json
import math
import os
import pickle
import re
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent)]
import cv2 as cv  # noqa: E402
import numpy as np  # noqa: E402

import runpath  # noqa: E402
import scene  # noqa: E402
import vision_core as V  # noqa: E402

ROI = {"01000010": (0, 0, 720, 650), "01000001": (695, 0, 1280, 720), "01000011": (0, 0, 720, 635), "01001010": (0, 0, 720, 625)}   # floor visible past the books
IDS = [f"{g}-{i}" for g in ROI for i in (1, 2, 3)]
CLIPS, GEOM, REF = {}, {}, "01000011-1"                                                                       # run -> (file, first frame, last frame): several runs in one recording
if os.environ.get("FLOOR_BATCH") == "2":        # evening of 2026-12-26, after the relay wire of M2 was fixed; environment variable, so that worker processes see it
    ROI = {"B2square": (0, 0, 572, 720), "B2splitN": (0, 0, 572, 720), "B2failed": (0, 0, 572, 720)}
    CLIPS = {"B2square-1": ("8f55bdc057335b0fa3662dbc6ff02c24.mp4", 696, 1139), "B2splitN-1": ("3e945454f3de3ee3df06099163e42939.mp4", 0, 380),
             "B2splitN-2": ("3e945454f3de3ee3df06099163e42939.mp4", 690, 1077), "B2failed-1": ("8f55bdc057335b0fa3662dbc6ff02c24.mp4", 0, 148)}
    IDS, REF = list(CLIPS), "B2square-1"
if os.environ.get("FLOOR_BATCH") == "3":        # three recordings between the two batches, 20:22 to 21:26, added on request on 2026-12-27
    ROI = {"E1failed": (0, 0, 720, 612), "E2failed": (0, 0, 720, 612), "E3halted": (0, 0, 720, 604)}
    CLIPS = {"E1failed-1": ("edddf7b9cc5a5409e11e5a6650d55795.mp4", 0, 143), "E2failed-1": ("ab468c7eeb2e97f376b1168e9fa08c10.mp4", 0, 248), "E3halted-1": ("bdbe1b0bffa9e2356a34dc1f829846fe.mp4", 0, 90)}
    IDS, REF = list(CLIPS), "E2failed-1"
    # too few legs and turns to find the rotation centre (mm on the board) and the rolling direction (deg) again: taken from the batch with the same board position (seen in the pictures)
    GEOM = {"E1failed-1": ((101.03, 37.93), 10.47), "E2failed-1": ((96.41, 18.49), 13.71), "E3halted-1": ((96.41, 18.49), 13.71)}
PHOTO = HERE.parents[2] / "media" / "board_photo.jpg"
HOLES = np.float64([(274.5, 143.5), (1584.7, 185.5), (1651.5, 933), (212.4, 964.3)])                 # mounting holes in the photo
HOLES_MM = np.float64([(4.65, 4.65), (122.85, 4.65), (122.85, 72.65), (4.65, 72.65)])                # x along the long side towards J5, y down
TILE = 600.0
SRC, WORK = (Path(sys.argv[1]), Path(sys.argv[2])) if len(sys.argv) > 2 else (None, None)


def rot(deg):
    return runpath.rot(deg)


def similarity(A, B):
    """Median of two similarity matrices is not defined; helper: (scale, angle deg, position of the board centre)"""
    M = A
    return math.hypot(*M[:2, 0]), math.degrees(math.atan2(M[1, 0], M[0, 0])), M[:2, :2] @ B + M[:2, 2]


def make_similarity(s, deg, centre, B):
    M = np.eye(3)
    M[:2, :2] = s * rot(deg)
    M[:2, 2] = centre - M[:2, :2] @ B
    return M


def floor_h(j):
    return cv.findHomography(np.float64(j["corners"]), np.float64([(0, 0), (TILE, 0), (TILE, TILE), (0, TILE)]))[0]


def load(n):
    return json.loads((WORK / f"{n}.json").read_text()), scene.frames(WORK / f"st_{n}.avi")[0]


# ------------------------------------------------------------------ prep
def prep(n):
    cv.setNumThreads(2)
    if (WORK / f"{n}.json").exists() and (WORK / f"st_{n}.avi").exists():
        return n, "cached"
    f, a, b = CLIPS.get(n, (f"{n}.mp4", 0, 10 ** 6))
    fs, fps = scene.frames(SRC / f)
    fs = fs[a:b + 1]
    st, tab = scene.stabilise(fs, ROI[n[:8]])
    bg = scene.background(st)
    cv.imwrite(str(WORK / f"bg_{n}.png"), bg)
    C, info = scene.tile_corners(bg, ROI[n[:8]])
    scene.write_lossless(WORK / f"st_{n}.avi", st, fps)
    (WORK / f"{n}.json").write_text(json.dumps(dict(roi=ROI[n[:8]], fps=fps, n=len(st), corners=C.tolist(), info=info, table=tab)))
    return n, "done"


# ------------------------------------------------------------------ board pose in the first frame
def patch(fs, Hf, at, Z=6, size=300):
    """Mean of frames, seen from above at Z px per floor mm, centred on the floor point 'at'."""
    G = np.diag([Z, Z, 1.0]) @ np.array([[1, 0, size / 2 - at[0]], [0, 1, size / 2 - at[1]], [0, 0, 1.0]])
    return np.mean([cv.warpPerspective(f, G @ Hf, (size * Z, size * Z), flags=cv.INTER_CUBIC).astype(np.float32) for f in fs], 0).astype(np.uint8)


def match(a, b, za, zb, thr, levels=(0.25, 0.33, 0.45), ratio=0.8):
    """Similarity from image a (za px/mm) to image b (zb px/mm) in mm. -> 3 x 3, inliers"""
    s, best = cv.SIFT_create(contrastThreshold=0.01), None
    for z in levels:
        g = [cv.resize(cv.cvtColor(q, cv.COLOR_BGR2GRAY), None, fx=z, fy=z, interpolation=cv.INTER_AREA) for q in (a, b)]
        (k0, d0), (k1, d1) = (s.detectAndCompute(q, None) for q in g)
        m = [x[0] for x in cv.BFMatcher().knnMatch(d0, d1, k=2) if x[0].distance < ratio * x[1].distance]
        if len(m) < 5:
            continue
        P, Q = (np.float32([k[i].pt for i in idx]) / z / zz for k, idx, zz in ((k0, [x.queryIdx for x in m], za), (k1, [x.trainIdx for x in m], zb)))
        A, inn = cv.estimateAffinePartial2D(P, Q, method=cv.RANSAC, ransacReprojThreshold=thr, maxIters=20000, confidence=0.9999)
        if A is not None and (best is None or inn.sum() > best[1]):
            best = (np.vstack([A, [0, 0, 1]]), int(inn.sum()))
    return best


def first_patch(n):
    cv.setNumThreads(2)
    j, fs = load(n)
    Hf = floor_h(j)
    at = cv.perspectiveTransform(np.float64([[scene.car_centre(fs[0], j["roi"])]]), Hf)[0][0]
    return n, at, patch(fs[:4], Hf, at)


def register():
    """Board pose of every video: all videos are matched with each other (same car, many points) and with the photo (absolute, few points);
    the photo matches of all videos are then averaged."""
    img = cv.imdecode(np.fromfile(str(PHOTO), "uint8"), 1)
    ph = cv.warpPerspective(img, cv.findHomography(HOLES, HOLES_MM * 6)[0], (int(127.5 * 6), int(77.3 * 6)))
    with ProcessPoolExecutor(6) as ex:
        P = {n: (at, im) for n, at, im in ex.map(first_patch, IDS)}
    ref, mid = REF, np.array([63.75, 38.65])
    rel, absolute = {}, []
    for n, (at, im) in P.items():
        rel[n] = (np.eye(3), 999) if n == ref else match(P[ref][1], im, 6, 6, 1.0)
        a = match(ph, im, 6, 6, 2.0)
        if a[1] >= 10:
            absolute.append((*similarity(np.linalg.inv(rel[n][0]) @ a[0], mid), n, a[1]))            # board -> patch of the reference video
    s, d = np.array([a[0] for a in absolute]), np.array([a[1] for a in absolute])
    c = np.array([a[2] for a in absolute])
    A0 = make_similarity(np.median(s), np.median(d), np.median(c, 0), mid)
    # the camera height differs a little between the videos: enlargement of the car plane s = 1 / (1 - h / H), H proportional to mm per pixel
    out = {}
    for n in IDS:
        A = np.array([[1, 0, P[n][0][0] - 150], [0, 1, P[n][0][1] - 150], [0, 0, 1.0]]) @ rel[n][0] @ A0
        out[n] = dict(A=A.tolist(), scale=math.hypot(*A[:2, 0]), matches=rel[n][1])
    info = dict(photo_scale=[float(np.median(s)), float(np.std(s) / math.sqrt(len(s)))], photo_angle_sd=float(np.std(d)), n=len(s),
                table=[(a[3], a[4], float(a[0]), float(a[1])) for a in absolute])
    (WORK / "board.json").write_text(json.dumps(dict(poses=out, info=info)))
    return out, info


# ------------------------------------------------------------------ tracking
def track(n):
    cv.setNumThreads(2)
    j = json.loads((WORK / f"{n}.json").read_text())
    b = json.loads((WORK / "board.json").read_text())["poses"][n]
    A, Hf = np.array(b["A"]), floor_h(j)
    quad = cv.perspectiveTransform((np.float64([(0, 0), (127.5, 0), (127.5, 77.3), (0, 77.3)]) @ A[:2, :2].T + A[:2, 2])[None], np.linalg.inv(Hf))[0]
    video = str(WORK / f"st_{n}.avi")
    ref = [[*map(float, c), X, Y] for c, (X, Y) in zip(j["corners"], ((0, TILE), (TILE, TILE), (TILE, 0), (0, 0)))]
    p = dict(videos={video: dict(ref=ref)}, trials=[], version="0.2")
    (WORK / "rp").mkdir(exist_ok=True)
    out, r = runpath.analyse(p, video, 0, j["n"] - 1, quad, "none", WORK / "rp", heights=(1000 * (1 - 1 / b["scale"]), 1000.0), name=n, videos=False)
    b.update(quad=quad.tolist(), out=str(out), kinds=r["kinds"])
    (WORK / f"{n}.pose.json").write_text(json.dumps(b))
    return n, r["kinds"], r["drift_deg"], r["drift"], r["warnings"]


if __name__ == "__main__":
    WORK.mkdir(parents=True, exist_ok=True)
    todo = sys.argv[3:] or ["prep", "track", "measure"]
    if "prep" in todo:
        with ProcessPoolExecutor(6) as ex:
            print(*ex.map(prep, IDS), sep="\n")
    if "track" in todo:
        o, info = register()
        print("board against photo:", info)
        print({n: (round(q["scale"], 4), q["matches"]) for n, q in o.items()})
        with ProcessPoolExecutor(6) as ex:
            print(*ex.map(track, IDS), sep="\n")
    if "measure" in todo:
        import measure_floor
        measure_floor.main(WORK)
