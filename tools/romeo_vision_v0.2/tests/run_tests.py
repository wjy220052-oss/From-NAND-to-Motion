#!/usr/bin/env python3
"""Algorithm tests of Romeo Vision v0.2 with synthetic videos of exactly known rotation, and unit tests of the bookkeeping.
A pass means: the software recovers the angle that was drawn. It says nothing about the accuracy of a real recording."""
import hashlib
import json
import math
import os
import shutil
import subprocess
import sys
import tempfile
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent)]
import cv2 as cv  # noqa: E402
import numpy as np  # noqa: E402

import project as P  # noqa: E402
import runpath  # noqa: E402
import synth  # noqa: E402
import vision_core as V  # noqa: E402

SIZE = (synth.W, synth.H)
# name, turns, video options, calibration (4, 7 points or 0), expectation: ok = every turn OK and within 0.3 deg;
# any status set = allowed verdicts, a given angle must still be within the limit
CASES = [
    ("左右 90/45，60 fps", [90, -90, 45, -45], {}, 4, "ok"),
    ("带过冲和回调（cal4 动作）", [90, -45], dict(coarse_error=6), 4, "ok"),
    ("任意角度 30 / -120", [30, -120], {}, 4, "ok"),
    ("小角度 5 / -2", [5, -2], {}, 4, "ok"),
    ("超过半圈 200 / -270", [200, -270], {}, 4, "ok"),
    ("30 fps，强运动模糊", [90, -45], dict(fps=30, blur=1.0), 4, "ok"),
    ("相机倾斜 10°", [90, -45], dict(tilt=10), 4, "ok"),
    ("相机倾斜 18°，7 点", [90, -45], dict(tilt=18), 7, "ok"),
    ("车顶高 150 mm，倾斜 12°", [90, -45], dict(tilt=12, height=150.0), 4, "ok"),
    ("边转边移动 70 mm", [90, -45], dict(shift=(60.0, 40.0)), 4, "ok"),
    ("亮度 +35%", [90, -45], dict(light=0.35), 4, "ok"),
    ("亮度 −40%", [90, -45], dict(light=-0.4), 4, "ok"),
    ("强噪声", [90, -45], dict(noise=12.0), 4, "ok"),
    ("短时遮挡（约 5%）", [90, -45], dict(occlude=(0.45, 0.5)), 4, "ok"),
    ("长时遮挡（约 30%）", [90, -45], dict(occlude=(0.3, 0.6)), 4, {"WARN"}),
    ("车顶几乎无纹理", [90, -45], dict(kind="plain"), 4, {"FAIL"}),
    ("车顶图案对称", [90, -45], dict(kind="symmetric"), 4, {"FAIL", "OK"}),
    ("相机在拍摄中转动 1°", [90, -45], dict(shake=1.0), 4, {"WARN"}),
    ("倾斜 15°，不标定", [90, -45], dict(tilt=15), 0, "image"),
]


def f(x):
    return "—" if x is None else f"{x:+.2f}"


def run_case(job):
    folder, (name, turns, kw, cal, expect) = job
    path = Path(folder) / (hashlib.md5(name.encode()).hexdigest()[:8] + ".mp4")
    d = synth.make(path, turns, seed=len(name), **kw)
    c = V.calibrate(d["ref"] + (d["ref_extra"] if cal == 7 else []), SIZE) if cal else None
    v, out, ok = V.Video(path), [], True
    for u in d["turns"]:
        r = V.measure(v, u["start"] + 6, u["end"] - 6, u["poly"], c, target=u["angle"])
        err = None if r["angle"] is None else r["angle"] - u["angle"]
        good = {"ok": r["status"] == "OK" and r["physical"], "image": not r["physical"] and any("图像角度" in w for w in r["warnings"])}.get(
            expect if isinstance(expect, str) else "", r["status"] in expect if isinstance(expect, set) else False)
        limit = {"image": 2.5}.get(expect if isinstance(expect, str) else "", 1.5 if "相机在" in name else 0.3)
        ok &= good and (err is None or abs(err) <= limit)
        out.append((u["angle"], r["status"], r["angle"], err, r["endpoint"], r["track"], r["uncertainty"], r["warnings"]))
    v.close()
    return name, ok, out


def job_random(args):
    """Random angle, tilt, light, position: distribution of the error."""
    folder, seed = args
    g = np.random.default_rng(seed)
    a = float(g.choice([-1, 1]) * g.choice([45, 90]) + g.normal(0, 2))
    d = synth.make(Path(folder) / f"r{seed}.mp4", [a], seed=seed, tilt=float(g.uniform(0, 12)), light=float(g.uniform(-0.25, 0.25)), noise=float(g.uniform(2, 7)),
                   coarse_error=float(g.uniform(0, 8)), shift=tuple(g.uniform(-25, 25, 2)), blur=float(g.uniform(0.2, 0.9)), fps=int(g.choice([30, 60])))
    ref = [(x + g.normal(0, 0.7), y + g.normal(0, 0.7), X, Y) for x, y, X, Y in d["ref"]]        # imprecise clicks
    u, v = d["turns"][0], V.Video(d["path"])
    r = V.measure(v, u["start"] + 4, u["end"] - 4, u["poly"], V.calibrate(ref, SIZE), target=round(a / 45) * 45)
    v.close()
    return a, r["status"], None if r["angle"] is None else r["angle"] - a, r["uncertainty"], None if r["track"] is None else r["track"] - a


def job_v01(folder):
    """v0.1 on the first case, if its file is there."""
    import importlib.util
    p = HERE.parents[2] / "build/handoff/From_NAND_to_Motion_Handoff/reference/romeo_lab_tools/vision.py"
    if not p.exists():
        return None
    sp = importlib.util.spec_from_file_location("v01", p)
    m = importlib.util.module_from_spec(sp)
    sp.loader.exec_module(m)
    d = synth.make(Path(folder) / "v01.mp4", [90, -45], coarse_error=5)
    cap, fps, _ = m.open_video(d["path"])
    out = []
    for u in d["turns"]:
        c = np.mean(u["poly"], 0)
        rows, why = m.track_segment(cap, u["start"], u["end"], (int(c[0] - 45), int(c[1] - 35), 90, 70), fps)
        out.append((u["angle"], rows[-1]["relative_image_rotation_deg"], why))
    return out


def refuses(call, *a):
    try:
        call(*a)
        return False
    except V.VisionError:
        return True


def job_unit(folder):
    folder, res = Path(folder), []

    def check(name, ok):
        res.append((name, bool(ok)))

    # ---- calibration
    cam = synth.camera(12)
    px = synth.project(cam, synth.A4)
    ref = [(*p, *q) for p, q in zip(px, synth.A4)]
    c = V.calibrate(ref, SIZE)
    check("标定：正确的 A4 四角被接受，倾角约 12°", c["ok"] and abs(c["tilt"] - 12) < 2)
    swap = [(x, y, X, Y) for (x, y, _, _), (X, Y) in zip(ref, ((0, 0), (210, 0), (210, 297), (0, 297)))]
    check("标定：长宽写反被拒绝或报警", not V.calibrate(swap, SIZE)["ok"] or V.calibrate(swap, SIZE)["warnings"])
    check("标定：点击顺序镜像被拒绝", not V.calibrate([(x, y, -X, Y) for x, y, X, Y in ref], SIZE)["ok"])
    check("标定：点击顺序错位（对角交换）被拒绝", not V.calibrate([(*ref[i][:2], *ref[j][2:]) for i, j in ((0, 0), (1, 2), (2, 1), (3, 3))], SIZE)["ok"])
    check("标定：只有 3 点或共线时无效", not V.calibrate(ref[:3], SIZE)["ok"] and not V.calibrate([(100 + 50 * i, 100, 10 * i, 0) for i in range(4)], SIZE)["ok"])
    more = ref + [(*synth.project(cam, [q])[0], *q) for q in synth.EXTRA]
    bad = more[:-1] + [(more[-1][0] + 60, *more[-1][1:])]
    check("标定：7 点一致时接受，其中 1 点错 60 像素时拒绝", V.calibrate(more, SIZE)["ok"] and not V.calibrate(bad, SIZE)["ok"])
    pl = V.Plane(c["H"])
    q0 = np.array([(-60, -40), (60, -40), (60, 40), (-60, 40.0)])
    q1 = (synth.motion(73.0, 30, -20) @ np.c_[q0, np.ones(4)].T).T[:, :2]
    a = V.manual(np.c_[synth.project(cam, q0, 90), synth.project(cam, q1, 90)], pl)
    b = V.manual(np.c_[synth.project(cam, q0, 90), synth.project(cam, q1, 90)], V.Plane())
    check("几何：地面标定用于 90 mm 高的平行车顶，角度准确（误差 < 0.01°）；不校正则有误差", abs(a["angle"] - 73) < 0.01 < abs(b["angle"] - 73))
    # ---- manual points
    m = np.c_[synth.project(cam, q0, 90), synth.project(cam, q1, 90)]
    m[2, 2:] += 60
    check("手动：点错一个点被拒绝", "error" in V.manual(m, pl))
    check("手动：少于 2 对被拒绝，2 对有提示", "error" in V.manual(m[:1], pl) and V.manual(m[:2], pl)["notes"])
    # ---- misleading inputs
    d = synth.make(folder / "a.mp4", [90], coarse_error=5)
    u, v = d["turns"][0], V.Video(d["path"])
    s, e, cal = u["start"] + 5, u["end"] - 5, V.calibrate(d["ref"], SIZE)
    r = V.measure(v, s, u["start"] + 40, u["poly"], cal, target=90)
    check("车还在转就选为末帧：报警，不给 OK", r["status"] != "OK" and any("还在转动" in w for w in r["warnings"]))
    ctr = np.mean(u["poly"], 0)
    big = [(ctr[0] - 170, ctr[1] - 150), (ctr[0] + 170, ctr[1] - 150), (ctr[0] + 170, ctr[1] + 150), (ctr[0] - 170, ctr[1] + 150)]
    r = V.measure(v, s, e, big, cal, target=90)
    check("车顶框里包含大片地面：不给错误的 OK", r["status"] != "OK" or abs(r["angle"] - 90) < 0.3)
    r = V.measure(v, s, e, u["poly"], cal, target=-90)
    check("目标方向填反：报警", r["status"] == "WARN" and any("左右方向" in w for w in r["warnings"]))
    far = [(60, 60), (150, 60), (150, 130), (60, 130)]
    r = V.measure(v, s, e, far, cal, target=90)
    check("框选到地面而不是车：不给 OK", r["status"] != "OK")
    M = np.array(V.measure(v, s, e, u["poly"], cal)["pose"])
    pairs = [[*p, *(M[:, :2] @ p + M[:, 2] + (0.8, -0.8))] for p in np.array(u["poly"])]
    lie = [[*p, *(cv.getRotationMatrix2D(tuple(ctr), 80, 1)[:, :2] @ (p - ctr) + ctr)] for p in np.array(u["poly"])]
    r1, r2 = V.measure(v, s, e, u["poly"], cal, pairs, 90), V.measure(v, s, e, u["poly"], cal, lie, 90)
    check("手动点一致：OK；手动点差 10°：降为 WARN", r1["status"] == "OK" and r2["status"] == "WARN")
    check("起止帧颠倒或越界被拒绝", refuses(V.measure, v, 50, 20, u["poly"]) and refuses(V.measure, v, 5, 10 ** 6, u["poly"]))
    ids = [0, 60, 3, 90, 40, 41, 89]
    seq = {}
    w = cv.VideoCapture(d["path"])
    for i in range(91):
        seq[i] = w.read()[1]
    check("任意跳转读到的帧与顺序解码相同", all((v.read(i) == seq[i]).all() for i in ids))
    # ---- symmetric card solved by hand
    ds = synth.make(folder / "s.mp4", [90], kind="symmetric")
    us, vs = ds["turns"][0], V.Video(ds["path"])
    A = np.array([p for p in us["poly"]])
    auto = V.measure(vs, us["start"] + 6, us["end"] - 6, us["poly"], V.calibrate(ds["ref"], SIZE), target=90)
    ang = math.radians(90)
    wA = V.Plane(np.linalg.inv(synth.plane(ds["P"], 60))).to(A)
    rot = np.array([[math.cos(ang), -math.sin(ang)], [math.sin(ang), math.cos(ang)]])
    B = synth.project(ds["P"], wA @ rot.T + (12, -8), 60)
    hand = V.measure(vs, us["start"] + 6, us["end"] - 6, us["poly"], V.calibrate(ds["ref"], SIZE), np.c_[A, B].tolist(), 90)
    check("对称图案：自动不给结果，或结果正确；手动点能解决", (auto["angle"] is None or abs(auto["angle"] - 90) < 0.3) and hand["angle"] is not None and abs(hand["angle"] - 90) < 0.6)
    # ---- phone-like files
    ff = shutil.which("ffmpeg")
    if ff:
        for tag, opts in (("H.264 + B 帧", ["-c:v", "libx264", "-bf", "3", "-g", "60", "-crf", "23"]),
                          ("H.264 变帧率", ["-vf", "select='not(eq(mod(n,7),3))'", "-fps_mode", "vfr", "-c:v", "libx264", "-crf", "23"])):
            q = folder / f"h{len(tag)}.mp4"
            subprocess.run([ff, "-v", "error", "-y", "-i", d["path"], *opts, str(q)], check=True)
            vq = V.Video(q)
            k = 6 / 7 if "变" in tag else 1
            r = V.measure(vq, int(s * k), min(int(e * k), vq.n - 4), u["poly"], cal, target=90)
            check(f"{tag}：{f(r['angle'])}°，{r['status']}", r["status"] == "OK" and abs(r["angle"] - 90) < 0.3)
            vq.close()
    # ---- statistics, by hand
    x = P.describe([1.0, -2.0, 4.0])
    check("统计：平均 1，MAE 7/3，RMSE √7，SD 3，最大 4", all(abs(p - q) < 1e-12 for p, q in ((x["mean"], 1), (x["mae"], 7 / 3), (x["rmse"], 7 ** 0.5), (x["sd"], 3), (x["max_abs"], 4))))
    return res


def job_edge(folder):
    folder, res = Path(folder), []

    def check(name, ok):
        res.append((name, bool(ok)))
    # ---- 2026-12-26, first real recording: car at the edge of the picture, after 90 deg a part of the box lies outside
    de = synth.make(folder / "edge.mp4", [-91.0, 90.6, -89.5, 90.2], at=(-600.0, 40.0), heading=90.0, shift=(0.0, 0.0))
    te = de["turns"]
    found, msg, _ = P.split_run(de["path"], 4, te[-1]["end"] - 4, te[0]["poly"], [-90, 90, -90, 90], "E")
    far = max((np.abs(np.array(q["poly"]) - np.array(w["poly"])).max() for q, w in zip(found, te)), default=99)
    check(f"画面边缘：分出 4 段，每段的框都跟随车身（与真实位置最多差 {far:.1f} 像素）", len(found) == 4 and not msg and far < 3)
    check("画面边缘：确有框伸出画面", min(np.array(q["poly"])[:, 0].min() for q in found) < -5)
    pe = P.new()
    pe["videos"][de["path"]] = dict(ref=de["ref"])
    for q in found:
        P.add_trial(pe, q["id"], de["path"], q["start"], q["end"], q["poly"], q["target"])
    _, re = P.analyse(pe, folder, videos=False)
    check("画面边缘：4 段都有结果，误差 < 0.3°，并提示有一部分在画面外", all(r["vision_deg"] is not None and abs(r["vision_deg"] - w["angle"]) < 0.3 for r, w in zip(re, te))
          and "在画面外" in re[1]["warnings"])
    ve = V.Video(de["path"])
    gone = np.array(te[0]["poly"]) - (150, 0)
    check("框几乎全在画面外：拒绝并说明", refuses(V.measure, ve, te[0]["start"], te[0]["end"], gone))
    ve.close()
    # ---- calibration error
    c = V.calibrate([(x + d, y, X, Y) for (x, y, X, Y), d in zip(de["ref"], (4, -4, 5, -3))], SIZE)
    r = V.measure(V.Video(de["path"]), te[0]["start"] + 6, te[0]["end"] - 6, te[0]["poly"], c, target=-90)
    check(f"标定角点偏 3–5 像素：实际误差 {abs(r['angle'] + 91.0):.2f}° 在给出的 ±{r['uncertainty']:.2f}° 内", abs(r["angle"] + 91.0) <= r["uncertainty"])
    return res


# whole runs: name, steps drawn, shape given, expected step kinds, options of course(), of make(), calibrated, heights given
RUNS = [
    ("N，每段偏 3°，转向后有回调", "F R141 L6 D L135 F", "N", "FRFLF", dict(drift=3.0), dict(height=120.0), True, True),
    ("N，相机倾斜 12°，噪声大", "F R135 D L135 F", "N", "FRFLF", {}, dict(height=120.0, tilt=12, noise=8.0), True, False),
    ("正方形", "F R90 F R90 F R90 F R90", "square", "FRFRFRFR", dict(drift=-2.0, at=(-130.0, -120.0)), dict(height=80.0), True, True),
    ("单段直行", "F", "leg", "F", dict(drift=5.0), {}, True, True),
    ("没有标定，形状选错", "F R90 F", "N", "FRF", {}, {}, False, False),
]


def job_run(args):
    folder, k = args
    name, steps, shape, kinds, ck, mk, cal, heights = RUNS[k]
    top = mk.get("height", 60.0)
    c, pts, heads = synth.course(steps, **ck)
    d = synth.make(Path(folder) / f"run{k}.mp4", [c], fps=30, seed=k + 5, **mk)
    p, t = P.new(), d["turns"][0]
    if cal:
        p["videos"][d["path"]] = dict(ref=[list(q) for q in d["ref"]])
    given = [1.0, 2.0, 3.0]
    out, r = runpath.analyse(p, d["path"], t["start"], t["end"], t["poly"], shape, folder, (top, 1500.0) if heights else None, given, name=f"t{k}", videos=k == 0)
    res = [(f"整段轨迹 {name}：动作识别为 {r['kinds']}", r["kinds"] == kinds)]
    if not cal:
        res.append(("整段轨迹：没有标定时单位是像素；动作不符时不做形状比较并提示", r["unit"] == "像素" and r["fit"] is None and any("应为" in w for w in r["warnings"])))
        return res
    legs = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    got = np.array([q["length"] for q in r["steps"] if q["length"]]) * (1.0 if heights else (1500 - top) / 1500)
    small = [i for i, q in enumerate(steps.split()) if q[0] in "LR" and float(q[1:]) < 20]
    heads = [h for i, h in enumerate(heads) if i + 1 not in small]         # a correction belongs to the turn before it
    e1, e2 = np.abs(got - legs).max(), max(abs(a["heading_deg"] - b) for a, b in zip(r["steps"], heads))
    res.append((f"  长度最多差 {e1:.1f} mm，航向最多差 {e2:.2f}°" + ("" if heights else "（长度用已知高度换算后比较）"), e1 < (1.5 if "R" in kinds else 1.5 + math.radians(5) * 46) and e2 < 0.3))       # without a turn it is the box centre, 46 mm away
    if len(r["centre_moves"]):
        e3 = abs(r["centre_offset"] * (1.0 if heights else (1500 - top) / 1500) - math.hypot(28, 36))
        res.append((f"  旋转中心位置差 {e3:.1f} mm", e3 < 1.5))
    else:
        res.append(("  没有转向：说明画的是框中心", any("无法估计旋转中心" in w for w in r["warnings"])))
    if not heights:
        res.append(("  没填高度时提示长度偏大", any("长度没有修正" in w for w in r["warnings"])))
    if shape == "square":
        gap = np.linalg.norm(pts[-1] - pts[0])
        res.append((f"  首尾距离 {r['end_gap']:.1f} mm，真值 {gap:.1f} mm：不闭合不会被掩盖", abs(r["end_gap"] - gap) < 1.5))
    if k == 0:
        rows = P.read_rows(out / "path.csv")
        n = [V.Video(out / q) for q in ("overlay.mp4", "trail_black.mp4")]
        ok = all(q.n == t["end"] - t["start"] + 1 for q in n)
        [q.close() for q in n]
        text = (out / "report.html").read_text(encoding="utf-8")
        res.append(("  叠加视频和黑底轨迹与原视频逐帧对应；CSV 每帧一行；报告区分测量和估算，列出 OLED 对照", ok and len(rows) == t["end"] - t["start"] + 1
                    and "估算值" in text and "OLED − 视觉" in text and r["steps"][1]["oled_deg"] == 2.0))
    return res


def job_report(folder):
    folder, res = Path(folder), []

    def check(name, ok):
        res.append((name, bool(ok)))
    # ---- project, run splitting, import, report
    dr = synth.make(folder / "运行 1.mp4", [91.5, -88.8, 45.9, -46.2], coarse_error=6, tilt=7)
    t = dr["turns"]
    found, msg, _ = P.split_run(dr["path"], 4, t[-1]["end"] - 3, t[0]["poly"], [90, -90, 45, -45], "R1")
    check("自动分段：4 次转向，目标已填写，截止帧都在停稳区间", not msg and [q["target"] for q in found] == [90, -90, 45, -45]
          and all(abs(q["seen"] - w["angle"]) < 0.6 for q, w in zip(found, t)))
    none, msg, _ = P.split_run(dr["path"], 4, t[-1]["end"] - 3, t[0]["poly"], [90, 90, 45], "X")
    check("自动分段：目标列表不符时报警，不填目标", msg and all(q["target"] is None for q in none))
    p = P.new()
    p["videos"][dr["path"]] = dict(ref=dr["ref"])
    for q in found:
        P.add_trial(p, q["id"], dr["path"], q["start"], q["end"], q["poly"], q["target"])
    P.add_trial(p, "空白", dr["path"], found[0]["start"], found[0]["end"], [(60, 60), (150, 60), (150, 130), (60, 130)], 90.0)
    (folder / "imu.csv").write_text("编号,目标角度,IMU最终角度\nR1-1,90,+91.0\nR1-2,-90,-89.5\nR1-3,45,45.5\nR1-4,-45,-45.0\nR9-9,90,90\n", encoding="gbk")
    n, missing = P.import_angles(p, folder / "imu.csv")
    check("导入 CSV（GBK，中文表头）：4 行匹配，报告多余编号", n == 4 and missing == ["R9-9"] and p["trials"][1]["imu"] == -89.5)
    (folder / "bad.csv").write_text("trial_id,imu_deg\nR1-1,12\nR1-2,abc\n", encoding="utf-8")
    check("导入：有一行不是数字时整表不生效", refuses(P.import_angles, p, folder / "bad.csv") and p["trials"][0]["imu"] == 91.0)
    check("编号重复被拒绝", refuses(P.add_trial, p, "R1-1", "x", 0, 1, [(0, 0)]))
    before = hashlib.sha256(Path(dr["path"]).read_bytes()).hexdigest()
    P.save(p, folder / "p.json")
    o1, rows = P.analyse(P.load(folder / "p.json"), folder)
    o2, _ = P.analyse(P.load(folder / "p.json"), folder, videos=False)
    check("批量：4 次 OK 且误差 < 0.3°，错误的框为非 OK", all(r["status"] == "OK" and abs(r["vision_deg"] - w["angle"]) < 0.3 for r, w in zip(rows, t)) and rows[4]["status"] != "OK")
    e1 = [1.5, -1.2, 0.9, 1.2]
    st = next(q for q in P.summarize(p, rows) if q["quality"] == "OK" and q["group"] == "全部" and q["key"] == "control_error_deg")
    check("误差符号：转过头为正，右转也一样；只统计 OK", st["n"] == 4 and all(abs(r["control_error_deg"] - q) < 0.3 for r, q in zip(rows, e1)) and abs(st["mae"] - 1.2) < 0.2)
    check("IMU 偏差 = IMU − 视觉（按转动方向）", abs(rows[1]["imu_minus_vision_deg"] - 0.7) < 0.3)
    names = {q.name for q in o1.iterdir()}
    check("输出：表格、曲线、叠加视频、对比图、报告齐全；不覆盖旧结果；视频未改动", o1 != o2 and {"results.csv", "summary.csv", "report.html", "errors.png",
          "imu_vs_vision.png", "overlay_R1-1.mp4", "curve_R1-1.png", "curve_R1-1.csv", "check_R1-1.jpg"} <= names and before == hashlib.sha256(Path(dr["path"]).read_bytes()).hexdigest())
    p["videos"] = {}
    p["trials"] = p["trials"][:1]
    o3, r3 = P.analyse(p, folder, videos=False)
    text = (o3 / "report.html").read_text(encoding="utf-8")
    check("没有标定：结果和报告标为图像角度，不列入物理统计", r3[0]["angle_type"] == "image" and "图像角度，不是物理角度" in text and "视觉物理角度在容差内" not in text)
    (folder / "seg.csv").write_text("trial_id,start_frame,end_frame,roi_x,roi_y,roi_w,roi_h\nT1,3,80,600,320,80,60\n", encoding="utf-8")
    p2 = P.new()
    check("可导入 v0.1 的分段表", P.import_segments(p2, dr["path"], folder / "seg.csv") == 1 and p2["trials"][0]["end"] == 80)
    old = HERE.parents[2] / "build/handoff/From_NAND_to_Motion_Handoff/reference/romeo_lab_tools"
    if old.exists():
        check("v0.1 的 IMU 工具原样保留", all((old / q).read_bytes() == (HERE.parent / "imu_v01" / q).read_bytes() for q in ("lab.py", "extract_imu.py")))
    return res


def main():
    t0, fails = time.time(), 0
    with tempfile.TemporaryDirectory(prefix="romeo_vision_") as folder, ProcessPoolExecutor(max(4, min(20, os.cpu_count() - 4)), initializer=cv.setNumThreads, initargs=(1,)) as ex:
        units = [ex.submit(job_unit, folder), ex.submit(job_edge, folder), ex.submit(job_report, folder)] + [ex.submit(job_run, (folder, i)) for i in range(len(RUNS))]
        v01 = ex.submit(job_v01, folder)
        rnd = [ex.submit(job_random, (folder, i)) for i in range(40)]
        cases = [ex.submit(run_case, (folder, c)) for c in CASES]
        print("合成视频（真值已知）：真值 → 结果（状态，误差）")
        table = []
        for c in cases:
            name, ok, out = c.result()
            fails += not ok
            table.append(dict(name=name, ok=ok, turns=[dict(true=o[0], status=o[1], angle=o[2], error=o[3], endpoint=o[4], track=o[5], u=o[6], warnings=o[7]) for o in out]))
            print(("PASS " if ok else "FAIL ") + name + "：" + "；".join(f"{o[0]:+g}° → {f(o[2])}（{o[1]}，误差 {f(o[3])}）" for o in out))
            if not ok:
                print("     ", *(o[7] for o in out))
        r = [x.result() for x in rnd]
        e = np.array([x[2] for x in r if x[1] == "OK"])
        tr = np.array([x[4] for x in r if x[4] is not None])
        inside = np.mean([abs(x[2]) <= x[3] for x in r if x[1] == "OK"])
        ok = len(e) >= 34 and np.abs(e).max() < 0.8 and all(abs(x[2]) < 1.5 for x in r if x[2] is not None)
        fails += not ok
        rand = dict(n=len(r), ok=len(e), warn=sum(x[1] == "WARN" for x in r), fail=sum(x[1] == "FAIL" for x in r), mean=float(e.mean()), mae=float(np.abs(e).mean()), rmse=float(np.sqrt((e ** 2).mean())),
                    max=float(np.abs(e).max()), inside_u=float(inside), track_mae=float(np.abs(tr).mean()), track_max=float(np.abs(tr).max()))
        print(("PASS " if ok else "FAIL ") + f"随机 40 段（倾斜 0–12°，点击误差 0.7 像素，亮度、噪声、模糊随机）：OK {rand['ok']}，WARN {rand['warn']}，FAIL {rand['fail']}；"
              f"OK 的误差 MAE {rand['mae']:.3f}°，RMSE {rand['rmse']:.3f}°，最大 {rand['max']:.3f}°；{100 * inside:.0f}% 落在给出的不确定度内；光流 MAE {rand['track_mae']:.3f}°")
        old = v01.result()
        if old:
            print("对照 v0.1：" + "；".join(f"{a:+g}° → {b:+.2f}（{w}）" for a, b, w in old))
        for name, ok in sum((x.result() for x in units), []):
            fails += not ok
            print(("PASS " if ok else "FAIL ") + name)
    if "--json" in sys.argv:
        Path(sys.argv[sys.argv.index("--json") + 1]).write_text(json.dumps(dict(cases=table, random=rand, v01=old), ensure_ascii=False, indent=1), encoding="utf-8")
    print(f"\n{time.time() - t0:.0f} 秒。RESULT:", "ALL PASS（算法测试；不代表实拍精度已验证）" if not fails else f"{fails} FAILURES")
    return 1 if fails else 0


def runs_only():
    """python tests/run_tests.py --runs : only the whole-run cases (about 30 s)"""
    with tempfile.TemporaryDirectory(prefix="romeo_vision_") as folder, ProcessPoolExecutor(5, initializer=cv.setNumThreads, initargs=(1,)) as ex:
        res = sum(ex.map(job_run, [(folder, i) for i in range(len(RUNS))]), [])
    print("\n".join(("PASS " if ok else "FAIL ") + n for n, ok in res))
    return 0 if all(ok for _, ok in res) else 1


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8", errors="replace", line_buffering=True)
    sys.exit(runs_only() if "--runs" in sys.argv else main())
