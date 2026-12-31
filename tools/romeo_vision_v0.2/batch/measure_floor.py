"""Measurements of analyse_floor.py: common rotation centre, steps, three heading methods, status LEDs and yaw display of the EGo1."""
import csv
import json
import math
import pickle
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import cv2 as cv
import numpy as np

import analyse_floor as A
import runpath
import vision_core as V

rot = A.rot
PROGRAM = {"FRFRFRFR": "square", "FRRFLLF": "splitN", "R": "failed", "L": "failed", "FRR": "failedN", "FR": "haltedN", "FRFLF": "N", "RL": "turn135", "F": "leg"}
TARGETS = {"failedN": [0, -135, -135], "haltedN": [0, -135], "failed": [0], "splitN": [0, -90, -135, -135, -45, 0, 0], "square": [0, -90, -90, -180, -180, -270, -270, -360], "N": [0, -135, -135, 0, 0], "turn135": [-135, 0], "leg": [0]}
LED = [(41.67 + 2.516 * i, 17.43) for i in range(8)] + [(66.44 + 7.05 * i, 17.45) for i in range(8)]          # board mm, led[0..15]


class Run:
    def __init__(self, work, n):
        self.n, self.j = n, json.loads((work / f"{n}.json").read_text())
        self.b = json.loads((work / f"{n}.pose.json").read_text())
        self.A, self.sc, self.fps = np.array(self.b["A"]), self.b["scale"], self.j["fps"]
        self.Hf = A.floor_h(self.j)
        self.Hi = np.linalg.inv(self.Hf)
        self.rows = list(csv.DictReader(open(Path(self.b["out"]) / "path.csv", encoding="utf-8-sig")))
        self.steps = json.loads((Path(self.b["out"]) / "result.json").read_text(encoding="utf-8"))["steps"]
        self.t = np.array([float(r["t_s"]) for r in self.rows])
        self.a = np.array([float(r["heading_deg"]) for r in self.rows])                 # CCW positive, y up
        self.p = np.array([(float(r["box_x"]), float(r["box_y"])) for r in self.rows]) * self.sc      # apparent floor mm, y up
        self.kinds = self.b["kinds"]
        self.work = work

    def up(self, q):
        q = np.asarray(q, float)
        return np.stack([q[..., 0], A.TILE - q[..., 1]], -1)

    def board(self, k):
        """3 x 3: board mm -> floor mm (y down) in frame k (measured pose)."""
        D = np.diag([1.0, -1.0, 1.0])
        D[1, 2] = A.TILE
        T = np.eye(3)
        T[:2, :2] = rot(self.a[k])
        T[:2, 2] = self.p[k] - rot(self.a[k]) @ self.p[0]
        return D @ T @ D @ self.A

    def point(self, m):
        """Path of the board point m (mm), apparent floor mm, y up."""
        m = self.up(self.A[:2, :2] @ np.asarray(m, float) + self.A[:2, 2]) - self.p[0]
        return self.p + np.array([rot(a) @ m for a in self.a])

    def windows(self):
        """Frame ranges at rest: before the first step, after every step."""
        f = lambda s: int(np.searchsorted(self.t, s - 1e-6))
        w = [(0, max(1, f(self.steps[0]["start_s"])))]
        for i, s in enumerate(self.steps):
            a = f(s["end_s"])
            b = f(self.steps[i + 1]["start_s"]) if i + 1 < len(self.steps) else len(self.t) - 1
            w.append((a, max(a + 1, b)))
        return w


def view(R, frames, k, origin, size, Z):
    """Board region (mm) seen upright, mean over frame indices k."""
    O = np.array([[1, 0, origin[0]], [0, 1, origin[1]], [0, 0, 1.0]]) @ np.diag([1 / Z, 1 / Z, 1])
    acc = 0
    for i in k:
        acc = acc + cv.warpPerspective(frames[i], R.Hi @ R.board(i) @ O, (int(size[0] * Z), int(size[1] * Z)), flags=cv.INTER_CUBIC | cv.WARP_INVERSE_MAP).astype(np.float32)
    return acc / len(k)


def leds(R, frames):
    """Brightness of the 16 LEDs against the board around them, every frame."""
    out = []
    for i in range(len(R.t)):
        im = view(R, frames, [i], (36, 13), (86, 9), 5)
        g = im[..., 1]                                      # yellow LED on a red board: green channel
        row = []
        for x, y in LED:
            cx, cy = (x - 36) * 5, (y - 13) * 5
            q = g[int(cy - 7):int(cy + 8), int(max(0, cx - 7)):int(cx + 8)]
            row.append(float(np.sort(q.ravel())[-12:].mean()))
        out.append(row)
    return np.array(out)


def ecc(R, frames, w0, w):
    """Third heading method: grey-value alignment (ECC) of the whole board at rest with the board in the first pause, starting from the measured pose.
    -> correction of the heading in deg, or None"""
    pick = lambda q: list(range(q[0], q[1]))[-6:]
    size, Z = (150, 100), 4
    a, b = (cv.cvtColor(view(R, frames, pick(q), (-11, -11), size, Z).clip(0, 255).astype(np.uint8), cv.COLOR_BGR2GRAY) for q in (w0, w))
    m = np.zeros_like(a)
    m[int(16 * Z):int(84 * Z), int(14 * Z):int(120 * Z)] = 255
    m[int(56 * Z):int(76 * Z), int(58 * Z):int(120 * Z)] = 0                         # changing digits
    m[int(24 * Z):int(33 * Z), int(45 * Z):int(135 * Z)] = 0                         # status LEDs
    M = np.eye(2, 3, dtype=np.float32)
    try:
        cc, M = cv.findTransformECC(a, b, M, cv.MOTION_EUCLIDEAN, (cv.TERM_CRITERIA_EPS | cv.TERM_CRITERIA_COUNT, 200, 1e-6), m, 5)
    except cv.error:
        return None
    return math.degrees(math.atan2(M[1, 0], M[0, 0])), cc


def one(job):
    work, n = job
    cv.setNumThreads(2)
    R = Run(work, n)
    frames = A.scene.frames(work / f"st_{n}.avi")[0]
    w = R.windows()
    direct, alt = [], []
    g0 = V.gray(frames[0])
    quad = np.float64(R.b["quad"])
    plane = V.Plane(cv.findHomography(np.float64(R.j["corners"]), np.float64([(0, A.TILE), (A.TILE, A.TILE), (A.TILE, 0), (0, 0)]))[0])
    for q in w[1:]:
        k = (q[0] + q[1]) // 2
        e = V.endpoint(g0, V.gray(frames[k]), quad, plane)
        direct.append(None if "error" in e else R.a[k] + V.wrap(e["angle"] - R.a[k]))
        r = ecc(R, frames, w[0], q)
        # the view is y down: a clockwise rest in the picture is a negative heading correction
        alt.append(None if r is None or r[1] < 0.6 else float(np.median(R.a[q[0]:q[1]])) - r[0])
    raw = np.array([float(r["heading_raw_deg"]) for r in R.rows])
    return dict(n=n, windows=w, direct=direct, ecc=alt, raw=[float(np.median(raw[q[0]:q[1]])) for q in w], leds=leds(R, frames))


def centre_on_board(R):
    turns = [(int(np.searchsorted(R.t, s["start_s"] - 1e-6)), int(np.searchsorted(R.t, s["end_s"] - 1e-6))) for s in R.steps if s["kind"] != "直行"]
    out = []
    for w in turns:
        b, *_ = runpath.centre(R.a, R.p, [w])
        q = b + R.p[0]
        out.append(np.linalg.solve(R.A[:2, :2], np.array([q[0], A.TILE - q[1]]) - R.A[:2, 2]))
    return out


def main(work):
    runs = {n: Run(work, n) for n in A.IDS}
    pts = {n: centre_on_board(R) for n, R in runs.items() if R.kinds not in ("F", "R", "L")}
    every = np.array([p for q in pts.values() for p in q])
    axle = np.median(every, 0)
    print("rotation centre on the board (mm)", axle.round(1), "scatter per turn, 68 %:", np.percentile(np.linalg.norm(every - axle, axis=1), 68).round(1), "n", len(every))
    print({n: np.round(np.median(q, 0), 1).tolist() for n, q in pts.items()})
    with ProcessPoolExecutor(6) as ex:
        res = {r["n"]: r for r in ex.map(one, [(work, n) for n in A.IDS])}
    pickle.dump(dict(axle=axle, axle_all=every, axle_runs={n: np.median(q, 0) for n, q in pts.items()}, runs=res), open(work / "measure.pkl", "wb"))
    for n, r in res.items():
        R = runs[n]
        print(n, PROGRAM.get(R.kinds), "tracked/direct/ecc/raw:", " ".join(f"{np.median(R.a[q[0]:q[1]]):+.2f}/{'-' if d is None else f'{d:+.2f}'}/{'-' if e is None else f'{e:+.2f}'}/{x:+.2f}" for q, d, e, x in zip(r["windows"][1:], r["direct"], r["ecc"], r["raw"][1:])))
