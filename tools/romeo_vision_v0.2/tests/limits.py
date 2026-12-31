#!/usr/bin/env python3
"""Calculated (not measured) influence of what the software cannot see: residual lens distortion and a car top that is not parallel to the
floor. Largest angle error for a 90 deg and a 45 deg turn over all start headings. Picture 1920 x 1080, calibration with an A4 sheet."""
import sys
from pathlib import Path

import numpy as np

sys.path[:0] = [str(Path(__file__).parent), str(Path(__file__).parent.parent)]
import synth  # noqa: E402
import vision_core as V  # noqa: E402

CAR = np.array([(-70, -50), (70, -50), (70, 50), (-70, 50.0)])


def worst(tilt=0.0, offset=0.0, lens=0.0, lean=0.0, height=60.0, calibrated=True):
    P = synth.camera(tilt)
    c = np.array([synth.W / 2, synth.H / 2])
    corner = np.hypot(*c)

    def look(X):
        q = P @ np.c_[X, np.ones(len(X))].T
        q = (q[:2] / q[2]).T - c
        return q * (1 + lens * (np.linalg.norm(q, axis=1, keepdims=True) / corner) ** 2) + c
    floor = np.c_[np.array(synth.A4), np.zeros(4)]
    cal = V.calibrate([(*p, *q) for p, q in zip(look(floor), synth.A4)], (synth.W, synth.H)) if calibrated else dict(ok=False)
    plane = V.Plane(cal["H"] if cal["ok"] else None)
    err = 0.0
    for turn in (90, 45):
        for h in range(0, 360, 15):
            pts = []
            for a in (h, h + turn):
                q = np.c_[CAR, np.ones(4)] @ synth.motion(a)[:2].T
                z = height + CAR[:, 0] * np.tan(np.radians(lean))         # the lean turns with the car
                pts.append(look(np.c_[q + (offset, 0), z]))
            err = max(err, abs(V.rigid(pts[0], pts[1], plane, 1e9)["angle"] - turn))
    return err


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    for text, kw in (("理想，倾斜 10°，已标定", dict(tilt=10)), ("倾斜 5°，不标定", dict(tilt=5, calibrated=False)), ("倾斜 10°，不标定", dict(tilt=10, calibrated=False)),
                     ("倾斜 15°，不标定", dict(tilt=15, calibrated=False)), ("镜头残余畸变 1%（角落），车在中央", dict(lens=0.01)), ("畸变 1%，车离中央 200 mm", dict(lens=0.01, offset=200)),
                     ("畸变 3%，车在中央", dict(lens=0.03)), ("畸变 3%，车离中央 200 mm", dict(lens=0.03, offset=200)), ("车顶卡片歪 2°，正上方拍", dict(lean=2)), ("卡片歪 5°，正上方拍", dict(lean=5)),
                     ("卡片歪 5°，车离中央 200 mm", dict(lean=5, offset=200)), ("卡片歪 5°，倾斜 10°，已标定", dict(lean=5, tilt=10))):
        print(f"{text}：最大误差 {worst(**kw):.2f}°")
