"""Project file (JSON), CSV import, splitting of runs, batch analysis, statistics, charts, overlay videos and report."""
import csv
import html
import json
import math
import os
import time
from pathlib import Path

import cv2 as cv
import numpy as np

import vision_core as V

BLUE, ORANGE, INK, MUTED, GRID = "#257de0", "#f47230", "#191919", "#666666", "#e6e6e6"
RESULT_FIELDS = ["trial_id", "status", "angle_type", "target_deg", "vision_deg", "vision_u_deg", "imu_deg", "control_error_deg", "imu_error_deg",
                 "imu_minus_vision_deg", "method", "endpoint_deg", "track_deg", "manual_deg", "video", "start_frame", "end_frame", "warnings"]


# ------------------------------------------------------------------ project
def new():
    return dict(version="0.2", videos={}, trials=[], tolerance=dict(percent=3.0, min_deg=2.0))


def load(path):
    p = json.loads(Path(path).read_text(encoding="utf-8"))
    if p.get("version") != "0.2":
        raise V.VisionError("不是 v0.2 项目文件")
    return p


def save(p, path):
    path = Path(path)
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(p, ensure_ascii=False, indent=1), encoding="utf-8")
    os.replace(tmp, path)


def add_trial(p, tid, video, start, end, poly, target=None, imu=None, manual=None):
    if not tid or tid in [t["id"] for t in p["trials"]]:
        raise V.VisionError(f"试验编号为空或重复：{tid}")
    t = dict(id=tid, video=str(video), start=int(start), end=int(end), poly=[[float(a), float(b)] for a, b in poly], target=target, imu=imu,
             manual=manual or [])
    p["trials"].append(t)
    return t


def calibration(p, video, size):
    return V.calibrate((p["videos"].get(str(video)) or {}).get("ref") or [], size)


def number(x):
    x = str(x or "").strip().replace("°", "").replace("＋", "+").replace("−", "-")
    if not x:
        return None
    v = float(x)
    if not math.isfinite(v):
        raise ValueError
    return v


ALIAS = dict(id=("trial_id", "id", "编号", "试验编号"), target=("target_deg", "target", "目标角度", "目标"),
             imu=("imu_deg", "imu", "imu_final", "IMU角度", "IMU最终角度", "IMU"))


def read_rows(path):
    raw = Path(path).read_bytes()
    for enc in ("utf-8-sig", "gbk"):
        try:
            return list(csv.DictReader(raw.decode(enc).splitlines()))
        except UnicodeDecodeError:
            pass
    raise V.VisionError("CSV 编码无法识别，请另存为 UTF-8 CSV")


def import_angles(p, path):
    """Fill target and IMU angle of existing trials from a CSV. All or nothing. -> number of trials, ids not found"""
    rows = read_rows(path)
    if not rows:
        raise V.VisionError("CSV 没有数据行")
    col = {k: next((c for c in rows[0] if c and c.strip() in names), None) for k, names in ALIAS.items()}
    if not col["id"] or not (col["target"] or col["imu"]):
        raise V.VisionError("CSV 需要 trial_id 列，以及 target_deg 或 imu_deg 列")
    byid, todo, missing, seen = {t["id"]: t for t in p["trials"]}, [], [], set()
    for i, r in enumerate(rows, 2):
        tid = (r[col["id"]] or "").strip()
        if not tid:
            continue
        if tid in seen:
            raise V.VisionError(f"CSV 第 {i} 行：编号 {tid} 重复")
        seen.add(tid)
        try:
            vals = {k: number(r[col[k]]) for k in ("target", "imu") if col[k]}
        except ValueError:
            raise V.VisionError(f"CSV 第 {i} 行：角度不是数字") from None
        (todo.append((byid[tid], vals)) if tid in byid else missing.append(tid))
    for t, vals in todo:
        t.update({k: v for k, v in vals.items() if v is not None})
    return len(todo), missing


def import_segments(p, video, path):
    """segments CSV of v0.1 (trial_id,start_frame,end_frame,roi_x,roi_y,roi_w,roi_h)"""
    rows = read_rows(path)
    need = ("trial_id", "start_frame", "end_frame", "roi_x", "roi_y", "roi_w", "roi_h")
    if not rows or any(not (r.get(k) or "").strip() for r in rows for k in need):
        raise V.VisionError("需要 v0.1 分段表，并且每行都有 roi_x, roi_y, roi_w, roi_h")
    for r in rows:
        x, y, w, h = (float(r[k]) for k in need[3:])
        add_trial(p, r["trial_id"].strip(), video, r["start_frame"], r["end_frame"], [(x, y), (x + w, y), (x + w, y + h), (x, y + h)])
    return len(rows)


def split_run(video_path, start, end, poly, targets, prefix):
    """One recording with several turns -> trials (not added yet) and messages. Targets are assigned only if number and directions fit."""
    v = V.Video(video_path)
    try:
        img = v.read(start)
        plane = V.Plane()
        poses = {}
        tr = V.track(v, start, end, poly, plane, lambda im, A, pts, rows: poses.__setitem__(rows[-1]["frame"], A.copy()))
        turns = V.split_turns(tr["rows"]) if tr["rows"] else []
        msg = []
        if tr["reason"] != "complete":
            msg.append("追踪中断：" + tr["reason"] + "；其后的转向没有分出来")
        fits = len(turns) == len(targets) and all(d * t > 0 for (_, _, d), t in zip(turns, targets))
        if targets and not fits:
            msg.append(f"找到 {len(turns)} 次转向（" + "，".join(f"{d:+.0f}°" for _, _, d in turns) + "），与目标列表不符：没有填写目标角度，请手动核对")
        out = []
        for i, (a, b, d) in enumerate(turns):
            q, e = (np.float64(poly) @ A[:2, :2].T + A[:2, 2] for A in (poses[a], poses[b]))       # the box turns with the car
            out.append(dict(id=f"{prefix}-{i + 1}", start=a, end=b, poly=q.tolist(), poly_end=e.tolist(), target=float(targets[i]) if targets and fits else None, seen=d))
        return out, msg, img.shape
    finally:
        v.close()


# ------------------------------------------------------------------ files with any name
def write_image(path, img):
    ok, buf = cv.imencode(Path(path).suffix, img)
    if not ok:
        raise OSError(path)
    buf.tofile(str(path))


def write_csv(path, rows, fields):
    with open(path, "w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fieldnames=fields, extrasaction="ignore")
        w.writeheader()
        w.writerows(rows)


def safe(name):
    return "".join(c if c.isalnum() or c in "-_" else "_" for c in name)


# ------------------------------------------------------------------ statistics
def describe(x):
    x = np.asarray(x, float)
    if not len(x):
        return dict(n=0, mean=None, mae=None, rmse=None, sd=None, max_abs=None)
    return dict(n=len(x), mean=float(x.mean()), mae=float(np.abs(x).mean()), rmse=float(np.sqrt((x ** 2).mean())),
                sd=float(x.std(ddof=1)) if len(x) > 1 else None, max_abs=float(np.abs(x).max()))


SERIES = [("control_error_deg", "控制误差（视觉−目标）"), ("imu_minus_vision_deg", "IMU 测量偏差（IMU−视觉）"), ("imu_error_deg", "IMU 读数误差（IMU−目标）")]


def tolerance(p, target):
    return max(p["tolerance"]["min_deg"], abs(target) * p["tolerance"]["percent"] / 100)


def summarize(p, rows):
    """Errors are counted in the direction of the turn: positive = turned (or read) too far. Physical and image angles are never mixed; the
    main lines use status OK only, a second set shows OK + WARN."""
    out = []
    for kind in ("physical", "image"):
        for quality, allowed in (("OK", ("OK",)), ("OK+WARN", ("OK", "WARN"))):
            use = [r for r in rows if r["angle_type"] == kind and r["status"] in allowed and r["target_deg"] not in (None, 0)]
            groups = [("全部", use)] + [(f"{t:+g}°", [r for r in use if r["target_deg"] == t]) for t in sorted({r["target_deg"] for r in use}, reverse=True)]
            for g, rs in groups:
                if not rs:
                    continue
                for key, name in SERIES:
                    d = describe([r[key] for r in rs if r[key] is not None])
                    if d["n"]:
                        out.append(dict(angle_type=kind, quality=quality, group=g, series=name, key=key, **d))
    return out


def analyse(p, out_root, progress=lambda text: None, videos=True):
    """Analyse all trials into a new folder. -> folder, result rows"""
    if not p["trials"]:
        raise V.VisionError("项目里没有试验")
    out = Path(out_root) / time.strftime("results_%Y%m%d_%H%M%S")
    k = 1
    while out.exists():
        k += 1
        out = out.with_name(out.name.split("-")[0] + f"-{k}")
    out.mkdir(parents=True)
    (out / "project_used.json").write_text(json.dumps(p, ensure_ascii=False, indent=1), encoding="utf-8")
    rows, open_videos = [], {}
    try:
        for n, t in enumerate(p["trials"], 1):
            progress(f"{n}/{len(p['trials'])}  {t['id']}")
            rows.append(one(p, t, out, open_videos, videos))
    finally:
        for v in open_videos.values():
            v.close()
    signs = [r["vision_deg"] * r["target_deg"] for r in rows if r["vision_deg"] is not None and r["target_deg"]]
    general = []
    if signs and sum(s < 0 for s in signs) > len(signs) / 2:
        general.append("多数试验的视觉方向与目标相反：视频可能是镜像的（前置摄像头），或目标角度的正负号填反")
    write_csv(out / "results.csv", rows, RESULT_FIELDS)
    summ = summarize(p, rows)
    write_csv(out / "summary.csv", summ, ["angle_type", "quality", "group", "series", "n", "mean", "mae", "rmse", "sd", "max_abs"])
    progress("生成图表和报告")
    charts(p, rows, out)
    report(p, rows, summ, general, out)
    return out, rows


def one(p, t, out, open_videos, videos):
    name = safe(t["id"])
    r = dict.fromkeys(RESULT_FIELDS)
    r.update(trial_id=t["id"], status="FAIL", angle_type="image", target_deg=t.get("target"), imu_deg=t.get("imu"), video=Path(t["video"]).name,
             start_frame=t["start"], end_frame=t["end"], warnings="", _name=name, _curve=[])
    writer = None
    try:
        v = open_videos.get(t["video"]) or open_videos.setdefault(t["video"], V.Video(t["video"]))
        first = v.read(t["start"])
        h, w = first.shape[:2]
        cal = calibration(p, t["video"], (w, h))
        s = min(1.0, 1280 / w)
        path = []
        if videos:
            writer = cv.VideoWriter(str(out / f"overlay_{name}.mp4"), cv.VideoWriter_fourcc(*"mp4v"), v.fps, (int(w * s) // 2 * 2, int(h * s) // 2 * 2))
            if not writer.isOpened():
                writer = None

        def draw(img, A, pts, rs):
            path.append((rs[-1]["px"], rs[-1]["py"]))
            show = img.copy()
            lw = max(2, round(w / 640))
            q = np.float64(t["poly"]) @ A[:2, :2].T + A[:2, 2]
            cv.polylines(show, [np.int32(q)], True, (0, 220, 0), lw)
            cv.polylines(show, [np.int32(path)], False, (0, 220, 255), lw)
            for x, y in pts:
                cv.circle(show, (int(x), int(y)), lw, (255, 200, 0), -1)
            text = f"frame {rs[-1]['frame']}  t={rs[-1]['t']:.2f}s  tracked {rs[-1]['angle']:+.1f} deg  points {rs[-1]['n']}"
            cv.putText(show, text, (int(14 * w / 1280), int(34 * w / 1280)), cv.FONT_HERSHEY_SIMPLEX, 0.8 * w / 1280, (0, 0, 0), 3 * lw)
            cv.putText(show, text, (int(14 * w / 1280), int(34 * w / 1280)), cv.FONT_HERSHEY_SIMPLEX, 0.8 * w / 1280, (255, 255, 255), lw)
            writer.write(cv.resize(show, (int(w * s) // 2 * 2, int(h * s) // 2 * 2)))
        m = V.measure(v, t["start"], t["end"], t["poly"], cal, t.get("manual") or None, t.get("target"), draw if writer else None)
        warn = list(m["warnings"])
        a, tg, im = m["angle"], t.get("target"), t.get("imu")
        sg = math.copysign(1, tg if tg else (a if a else 1))
        if im is not None and tg and im * tg < 0:
            warn.append("IMU 角度与目标方向相反，请检查正负号")
        if tg is None:
            warn.append("没有目标角度，不计入误差统计")
        r.update(status=m["status"], angle_type="physical" if m["physical"] else "image", vision_deg=a, vision_u_deg=m["uncertainty"],
                 method=V.NAMES.get(m["main"]), endpoint_deg=m["endpoint"], track_deg=m["track"], manual_deg=m["manual"],
                 control_error_deg=None if a is None or tg is None else sg * (a - tg), imu_error_deg=None if im is None or tg is None else sg * (im - tg),
                 imu_minus_vision_deg=None if im is None or a is None else sg * (im - a), warnings="；".join(warn))
        r["_curve"] = m["rows"]
        write_csv(out / f"curve_{name}.csv", m["rows"], ["frame", "t", "angle", "px", "py", "x", "y", "n", "residual_px"])
        if m["pose"]:
            M = np.array(m["pose"])
            r["_poly_end"] = (np.float64(t["poly"]) @ M[:, :2].T + M[:, 2]).tolist()
            proof(v, t, np.array(m["pose"]), out / f"check_{name}.jpg")
            r["_proof"] = f"check_{name}.jpg"
    except (V.VisionError, cv.error, OSError) as e:
        r["warnings"] = str(e) if not isinstance(e, cv.error) else "OpenCV 错误：" + str(e).strip()[:120]
    finally:
        if writer:
            writer.release()
    for k in RESULT_FIELDS:
        if isinstance(r[k], float):
            r[k] = round(r[k], 3)
    return r


def proof(v, t, M, path):
    """First frame | last frame turned back by the measured angle | difference. If the angle is right, the car looks the same in both."""
    a, b = v.read(t["start"]), v.read(t["end"])
    h, w = a.shape[:2]
    b = cv.warpAffine(b, M, (w, h), flags=cv.INTER_LINEAR | cv.WARP_INVERSE_MAP)
    q = np.float64(t["poly"])
    c, r = q.mean(0), int(1.6 * np.max(np.linalg.norm(q - q.mean(0), axis=1)))
    x0, y0, x1, y1 = max(0, int(c[0] - r)), max(0, int(c[1] - r)), min(w, int(c[0] + r)), min(h, int(c[1] + r))
    a, b = a[y0:y1, x0:x1], b[y0:y1, x0:x1]
    img = np.hstack([a, np.full((a.shape[0], 6, 3), 255, np.uint8), b, np.full((a.shape[0], 6, 3), 255, np.uint8), cv.absdiff(a, b)])
    write_image(path, cv.resize(img, None, fx=300 / a.shape[0], fy=300 / a.shape[0], interpolation=cv.INTER_AREA if a.shape[0] > 300 else cv.INTER_LINEAR))


# ------------------------------------------------------------------ charts
def figure(w, h):
    from matplotlib import font_manager, rcParams
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.figure import Figure
    have = {x.name for x in font_manager.fontManager.ttflist}
    rcParams.update({"font.family": [n for n in ("Microsoft YaHei", "SimHei", "Noto Sans CJK SC") if n in have][:1] + ["DejaVu Sans"], "axes.unicode_minus": False, "font.size": 10})
    f = Figure(figsize=(w, h), dpi=130, facecolor="white", layout="constrained")
    FigureCanvasAgg(f)
    return f


def style(ax, title, xl, yl):
    ax.set_title(title, loc="left", color=INK, fontsize=11)
    ax.set_xlabel(xl, color=MUTED)
    ax.set_ylabel(yl, color=MUTED)
    ax.tick_params(colors=MUTED, length=0)
    ax.grid(color=GRID, lw=0.8)
    ax.set_axisbelow(True)
    for s in ax.spines.values():
        s.set_visible(False)


def charts(p, rows, out):
    for r in rows:
        if len(r["_curve"]) < 2:
            continue
        f = figure(7, 3.4)
        ax = f.add_subplot()
        c = r["_curve"]
        ax.plot([q["t"] for q in c], [q["angle"] for q in c], color=BLUE, lw=2)
        marks = [(r["target_deg"], MUTED, "目标"), (r["imu_deg"], ORANGE, "IMU"), (r["vision_deg"], BLUE, "视觉首尾")]
        lines = [(v, col, n) for v, col, n in marks if v is not None]
        for v, col, n in lines:
            ax.axhline(v, color=col, lw=1.2, ls=(0, (4, 3)))
        kind = "物理角度" if r["angle_type"] == "physical" else "图像角度"
        style(ax, f"{r['trial_id']}：光流追踪的角度曲线（{kind}，{r['status']}）", "时间（s）", "转角（°）")
        text = "   ".join(f"{n} {v:+.1f}°" for v, _, n in lines)
        ax.text(0.99, 0.04 if (c[-1]["angle"] >= 0) else 0.92, text, transform=ax.transAxes, ha="right", color=INK, fontsize=9)
        f.savefig(out / f"curve_{r['_name']}.png")
    use = [r for r in rows if r["control_error_deg"] is not None or r["imu_error_deg"] is not None]
    if not use:
        return
    f = figure(max(7, min(16, 2.5 + 0.28 * len(use))), 4.2)
    ax = f.add_subplot()
    x = np.arange(len(use))
    tol = [tolerance(p, r["target_deg"]) for r in use]
    ax.fill_between(np.r_[-0.5, np.repeat(x[:-1] + 0.5, 2), x[-1] + 0.5] if len(x) > 1 else [-0.5, 0.5], np.repeat(tol, 2), -np.repeat(tol, 2),
                    color="#f0f0f0", lw=0, label="容差范围")
    ax.axhline(0, color=MUTED, lw=1)
    pick = lambda k: ([i for i, r in enumerate(use) if r[k] is not None], [r[k] for r in use if r[k] is not None])
    xi, yi = pick("imu_error_deg")
    ax.scatter(np.array(xi) + 0.12, yi, s=42, color=ORANGE, marker="s", edgecolor="white", lw=1.2, label="IMU − 目标", zorder=3)
    xv, yv = pick("control_error_deg")
    bars = [r["vision_u_deg"] for r in use if r["control_error_deg"] is not None]
    ax.errorbar(np.array(xv) - 0.12, yv, yerr=bars or None, fmt="none", ecolor=BLUE, lw=1, zorder=2)
    ax.scatter(np.array(xv) - 0.12, yv, s=46, color=BLUE, edgecolor="white", lw=1.2, label="视觉 − 目标（细线为估计的不确定度）", zorder=4)
    ax.set_xticks(x, [r["trial_id"] for r in use], rotation=60 if len(use) > 8 else 0, fontsize=8)
    ax.set_xlim(-0.6, len(use) - 0.4)
    style(ax, "每次转向的误差（正值 = 转过头）", "", "误差（°）")
    ax.grid(axis="x", visible=False)
    f.legend(loc="outside lower center", ncol=3, frameon=False, labelcolor=INK, fontsize=9)
    f.savefig(out / "errors.png")
    both = [r for r in rows if r["imu_minus_vision_deg"] is not None]
    if len(both) >= 2:
        f = figure(6, 4)
        ax = f.add_subplot()
        ax.axhline(0, color=MUTED, lw=1)
        d = [r["imu_minus_vision_deg"] for r in both]
        ax.scatter([abs(r["vision_deg"]) for r in both], d, s=46, color=BLUE, edgecolor="white", lw=1.2, zorder=3)
        ax.axhline(np.mean(d), color=BLUE, lw=1.2, ls=(0, (4, 3)))
        ax.annotate(f"平均 {np.mean(d):+.2f}°", (1, np.mean(d)), xycoords=("axes fraction", "data"), xytext=(-4, 5), textcoords="offset points",
                    ha="right", color=INK, fontsize=9)
        style(ax, "IMU 与视觉的差（正值 = IMU 读数偏大）", "视觉转角大小（°）", "IMU − 视觉（°）")
        f.savefig(out / "imu_vs_vision.png")


# ------------------------------------------------------------------ report
def fmt(x, sign=True):
    return "—" if x is None else (f"{x:+.2f}" if sign else f"{x:.2f}")


def report(p, rows, summ, general, out):
    e = html.escape
    count = {s: sum(r["status"] == s for r in rows) for s in ("OK", "WARN", "FAIL")}
    image = [r for r in rows if r["angle_type"] == "image" and r["vision_deg"] is not None]
    phys = [r for r in rows if r["angle_type"] == "physical" and r["status"] == "OK" and r["target_deg"]]
    head = []
    if image:
        head.append(f"<p class=bad>有 {len(image)} 次试验没有有效的平面标定，结果是<b>图像角度，不是物理角度</b>。相机倾斜时会有系统误差，不能用来证明实际精度。</p>")
    if count["FAIL"]:
        head.append(f"<p class=bad>{count['FAIL']} 次试验没有得到可用结果，<b>没有计入统计</b>：" + "，".join(e(r["trial_id"]) for r in rows if r["status"] == "FAIL") + "</p>")
    head += [f"<p class=bad>{e(g)}</p>" for g in general]
    if phys:
        ok = sum(abs(r["control_error_deg"]) <= tolerance(p, r["target_deg"]) for r in phys)
        edge = sum(abs(abs(r["control_error_deg"]) - tolerance(p, r["target_deg"])) < (r["vision_u_deg"] or 0) for r in phys)
        head.append(f"<p>视觉物理角度在容差内（{p['tolerance']['percent']:g}%，至少 {p['tolerance']['min_deg']:g}°）：<b>{ok} / {len(phys)}</b>（只计 OK）。"
                    + (f"其中 {edge} 次离容差边界的距离小于测量不确定度，不能确定。" if edge else "") + "</p>")
        im = [(r["imu_deg"], r["vision_deg"]) for r in phys if r["imu_deg"] is not None]
        if len(im) >= 4:
            k = sum(a * b for a, b in im) / sum(b * b for _, b in im)
            head.append(f"<p>IMU 比例系数（IMU ÷ 视觉，过原点最小二乘，n = {len(im)}）：<b>{k:.4f}</b>。</p>")
    table = "".join(f"<tr class={r['status']}><td>{e(r['trial_id'])}<td><b>{r['status']}</b><td>{fmt(r['target_deg'])}<td><b>{fmt(r['vision_deg'])}</b><td>±{fmt(r['vision_u_deg'], False)}"
                    f"<td>{fmt(r['imu_deg'])}<td>{fmt(r['control_error_deg'])}<td>{fmt(r['imu_minus_vision_deg'])}<td>{e(r['method'] or '—')}"
                    f"<td>{fmt(r['endpoint_deg'])}<td>{fmt(r['track_deg'])}<td>{fmt(r['manual_deg'])}<td class=w>{e(r['warnings'])}" for r in rows)
    stat = "".join(f"<tr><td>{'物理' if s['angle_type'] == 'physical' else '图像'}<td>{s['quality']}<td>{s['group']}<td>{s['series']}<td>{s['n']}<td>{fmt(s['mean'])}"
                   f"<td>{fmt(s['mae'], False)}<td>{fmt(s['rmse'], False)}<td>{fmt(s['sd'], False)}<td>{fmt(s['max_abs'], False)}" for s in summ)
    detail = "".join(f"<h3>{e(r['trial_id'])}（{r['status']}）</h3>"
                     + (f"<img src='curve_{r['_name']}.png'>" if (out / f"curve_{r['_name']}.png").exists() else "")
                     + (f"<br><img src='{r['_proof']}'><p class=c>首帧｜末帧按测得角度转回｜差异。角度正确时，前两幅中的车身应当重合。</p>" if r.get("_proof") else "")
                     + (f"<p><a href='overlay_{r['_name']}.mp4'>追踪叠加视频</a></p>" if (out / f"overlay_{r['_name']}.mp4").exists() else "") for r in rows)
    imgs = "".join(f"<img src='{n}'>" for n in ("errors.png", "imu_vs_vision.png") if (out / n).exists())
    (out / "report.html").write_text(f"""<!doctype html><meta charset=utf-8><title>Romeo Vision 报告</title><style>
body{{font:15px/1.6 "Microsoft YaHei",sans-serif;color:{INK};max-width:1200px;margin:24px auto;padding:0 16px}}table{{border-collapse:collapse;margin:8px 0 20px}}
td,th{{border-bottom:1px solid #ddd;padding:4px 9px;text-align:right;white-space:nowrap}}th{{color:{MUTED};font-weight:normal}}td:first-child,td.w{{text-align:left}}
td.w{{white-space:normal;min-width:260px;font-size:13px;color:{MUTED}}}.bad{{background:#fdecea;padding:8px 12px;border-left:4px solid #dc3c3d}}
tr.FAIL td{{background:#fdecea}}tr.WARN td{{background:#fff6e0}}img{{max-width:100%}}.c{{color:{MUTED};font-size:13px;margin:0}}.t{{overflow-x:auto}}</style>
<h1>转向角度视觉测量报告</h1><p>{time.strftime('%Y-%m-%d %H:%M')}｜{len(rows)} 次试验：OK {count['OK']}，WARN {count['WARN']}，FAIL {count['FAIL']}</p>{''.join(head)}
<h2>统计（单位：°，正值 = 沿转动方向偏大）</h2><div class=t><table><tr><th>角度<th>数据<th>分组<th>项目<th>n<th>平均<th>MAE<th>RMSE<th>标准差<th>最大绝对误差{stat}</table></div>
{imgs}<h2>逐次结果</h2><div class=t><table><tr><th>编号<th>状态<th>目标<th>视觉<th>不确定度<th>IMU<th>控制误差<th>IMU−视觉<th>采用<th>首尾帧<th>光流<th>手动<th>警告{table}</table></div>
<p class=c>OK：首尾帧（或手动）结果得到另一种方法确认，相差不超过 {V.AGREE_DEG:g}°。WARN：有结果，但缺少核对或存在警告。FAIL：不给出角度。
不确定度由匹配残差、方法间差异和标定误差估算，不包括镜头畸变和车顶不水平，不是经过校准的测量不确定度。</p><h2>逐次图</h2>{detail}""", encoding="utf-8")
