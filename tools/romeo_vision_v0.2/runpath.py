"""Whole run of the car (N, square, one leg): path of the rotation centre between the wheels, legs, turns, comparison with the ideal shape.

What is measured: the pose of the car top in every frame (tracking, tied to the first frame by a direct match in every pause).
What is estimated: the rotation centre, i.e. the one point of the car top that moves least while the car turns on the spot (least squares over
all turns), and the uncertainty of the lengths.
The measured points are not smoothed and not moved towards the ideal shape. The ideal shape is laid over the measured corners (its size,
position and direction are fitted, because the program controls times, not distances)."""
import html
import json
import math
import time
from pathlib import Path

import cv2 as cv
import numpy as np

import project as P
import vision_core as V

SHAPES = {"N": ("FRFLF", [(1.0, 0), (-135,), (math.sqrt(2), 0), (135,), (1.0, 0)]),
          "square": ("FRFRFRFR", [(1.0, 0), (-90,)] * 4), "leg": ("F", [(1.0, 0)]), "none": (None, None)}
NAMES = {"N": "字母 N", "square": "正方形", "leg": "单段直行", "none": "不比较"}


def rot(deg):
    a = math.radians(deg)
    return np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])


def ideal(shape):
    """Corner points of the ideal shape with side 1, first leg along +y."""
    p, h, out = np.zeros(2), 0.0, [np.zeros(2)]
    for step in SHAPES[shape][1]:
        if len(step) == 1:
            h += step[0]
        else:
            p = p + step[0] * rot(h) @ (0, 1)
            out.append(p)
    return np.array(out)


def pauses(t, a, xy, unit, span=0.13, deg=0.5, px=1.5):
    """Index ranges in which the car stands still: over 'span' seconds less than 'deg' and less than 'px' pixels."""
    n, still = len(t), np.zeros(len(t), bool)
    j = 0
    for i in range(n):
        while t[i] - t[j] > span:
            j += 1
        if t[i] - t[0] >= span * 0.9 and np.ptp(a[j:i + 1]) < deg and np.ptp(xy[j:i + 1], axis=0).max() < px * unit:
            still[j:i + 1] = True
    still[0] = still[-1] = True                               # both ends were chosen by the user while the car stood still
    out, i = [], 0
    while i < n:
        if still[i]:
            k = i
            while k + 1 < n and still[k + 1]:
                k += 1
            out.append((i, k))
            i = k + 1
        else:
            i += 1
    return out


def centre(a, xy, turns):
    """Point b of the car (car coordinates of frame 0, relative to the tracked point) that stays in place during all turns.
    -> b, fixed point of every turn, largest and rms movement of the point during each turn, scatter of b between the turns"""
    def solve(parts):
        A, B = [], []
        for k, (i, j) in enumerate(parts):
            for q in range(i, j + 1):
                row = np.zeros((2, 2 + 2 * len(parts)))
                row[:, :2], row[:, 2 + 2 * k:4 + 2 * k] = rot(a[q]), -np.eye(2)
                A.append(row)
                B.append(-xy[q])
        return np.linalg.lstsq(np.vstack(A), np.hstack(B), rcond=None)[0]
    s = solve(turns)
    b, fix, move = s[:2], s[2:].reshape(-1, 2), []
    for c, (i, j) in zip(fix, turns):
        d = np.linalg.norm(np.array([xy[q] + rot(a[q]) @ b for q in range(i, j + 1)]) - c, axis=1)
        move.append((float(d.max()), float(np.sqrt(np.mean(d ** 2)))))
    single = [solve([w])[:2] for w in turns]
    scatter = float(np.max(np.linalg.norm(np.array(single) - b, axis=1))) if len(turns) > 1 else None
    return b, fix, move, scatter


def fit_shape(want, got):
    """Similarity (rotation, one scale, shift) that lays the ideal corners on the measured ones. -> side length, transformed corners, residuals"""
    mw, mg = want.mean(0), got.mean(0)
    x, y = want - mw, got - mg
    s, c = (x[:, 0] * y[:, 1] - x[:, 1] * y[:, 0]).sum(), (x * y).sum()
    k, ang = math.hypot(s, c) / (x ** 2).sum(), math.degrees(math.atan2(s, c))
    fit = k * (x @ rot(ang).T) + mg
    return k, fit, np.linalg.norm(fit - got, axis=1)


def analyse(p, video, start, end, poly, shape, out_root, heights=None, headings=None, name=None, say=lambda text: None, videos=True):
    """heights: (car top, camera) above the floor in mm; headings: values of the OLED page, one per step (deg). -> folder, result dict"""
    v = V.Video(video)
    try:
        return _analyse(v, p, video, start, end, poly, shape, Path(out_root), heights, headings, name, say, videos)
    finally:
        v.close()


def _analyse(v, p, video, start, end, poly, shape, out_root, heights, headings, name, say, videos):
    warn = []
    img = v.read(start)
    h, w = img.shape[:2]
    cal = P.calibration(p, video, (w, h))
    plane = V.Plane(cal["H"] if cal["ok"] else None)
    phys = bool(cal["ok"])
    unit = "mm" if phys else "像素"
    warn += cal["warnings"] if phys else [cal["note"] + "：长度单位是像素，角度是图像角度"]
    poly = np.float64(poly).reshape(-1, 2)
    part, share = V.visible(poly, w, h)
    if share < 0.98:
        warn.append(f"起始帧中车顶框有 {100 * (1 - share):.0f}% 在画面外")
    # ---- 1 track, 2 pauses
    say("追踪整段运动")
    g0, poses = V.gray(img), []
    tr = V.track(v, start, end, poly, plane, lambda im, A, pts, rows: poses.append(A.copy()))
    rows = tr["rows"]
    if len(rows) < 10:
        raise V.VisionError("追踪失败：" + tr["reason"])
    if tr["reason"] != "complete":
        warn.append("追踪未到结束帧：" + tr["reason"])
    t = np.array([r["t"] for r in rows])
    a = np.array([r["angle"] for r in rows])
    xy = np.array([(r["x"], r["y"]) for r in rows])
    c0 = V.visible(poly, w, h)[0].mean(0)                      # the tracked point (centre of the visible part of the box)
    px = plane.unit(c0)
    still = pauses(t, a, xy, px)
    # ---- 3 tie every pause to the first frame by a direct match: removes the drift of the tracking, uses no knowledge of the ideal path
    say("用首帧校正累计误差")
    keys, fix_a, fix_xy, raw_a, raw_xy = [], [], [], a.copy(), xy.copy()
    for i, j in still:
        k = (i + j) // 2
        if k == 0 or i == 0:
            keys.append(0), fix_a.append(0.0), fix_xy.append(np.zeros(2))
            continue
        ep = V.endpoint(g0, V.gray(v.read(rows[k]["frame"])), V.visible(poly, w, h)[0], plane)
        if "error" in ep or ep["n"] < 10:
            warn.append(f"{t[k]:.1f} 秒处的停顿无法直接与首帧匹配，只用追踪值")
            continue
        da = V.wrap(ep["angle"] - a[k])
        q = ep["b0"] + rot(ep["angle"]) @ (plane.to([c0])[0] - ep["a0"]) - xy[k]
        if abs(da) > 4 or np.linalg.norm(q) > 12 * px:
            warn.append(f"{t[k]:.1f} 秒处首帧匹配与追踪相差 {da:+.1f}°、{np.linalg.norm(q) / px:.0f} 像素，没有采用")
            continue
        keys.append(k), fix_a.append(da), fix_xy.append(q)
    drift = (max(map(abs, fix_a)), max(np.linalg.norm(q) for q in fix_xy))
    a = a + np.interp(t, t[keys], fix_a)
    xy = xy + np.c_[np.interp(t, t[keys], [q[0] for q in fix_xy]), np.interp(t, t[keys], [q[1] for q in fix_xy])]
    # ---- 4 steps between the pauses; a small movement directly after a step is a correction pulse and belongs to it
    size = np.linalg.norm(plane.to([poly[0]])[0] - plane.to([poly[2]])[0])
    steps = []
    for (a0, a1), (b0, b1) in zip(still, still[1:]):
        d, move = np.median(a[b0:b1 + 1]) - np.median(a[a0:a1 + 1]), np.linalg.norm(np.median(xy[b0:b1 + 1], 0) - np.median(xy[a0:a1 + 1], 0))
        kind = ("L" if d > 0 else "R") if abs(d) >= 20 else "F" if move > 0.15 * size else None
        if kind:
            steps.append([kind, (a0, a1), (b0, b1)])
        elif steps:
            steps[-1][2] = (b0, b1)
    kinds = "".join(s[0] for s in steps)
    want = SHAPES[shape][0]
    if want and kinds != want:
        warn.append(f"识别出的动作是 {kinds or '无'}，{NAMES[shape]} 应为 {want}：不做形状比较，请检查起止帧")
    if not steps:
        raise V.VisionError("没有识别出直行或转向，请检查起止帧和车顶框")
    # ---- 5 rotation centre
    turns = [(s[1][1], s[2][0]) for s in steps if s[0] != "F"]
    if turns:
        b, fixed, moves, scatter = centre(a, xy, turns)
        offset = float(np.linalg.norm(b))
        if offset > size:
            warn.append("旋转中心落在车外，结果不可信：转向时车可能没有原地转")
    else:
        b, moves, scatter, offset = np.zeros(2), [], None, 0.0
        warn.append("这段没有转向，无法估计旋转中心：轨迹是车顶框中心")
    axle = np.array([xy[k] + rot(a[k]) @ b for k in range(len(t))])
    # ---- 6 lengths: the car top is nearer to the camera than the floor and looks larger by camera / (camera - top)
    factor = 1.0
    if heights and phys:
        top, cam = heights
        if not 0 <= top < 0.5 * cam:
            raise V.VisionError("高度不合理：先填车顶高度，再填相机高度（mm，都从地面量起）")
        factor = (cam - top) / cam
    elif phys:
        warn.append("没有填写车顶和相机高度：长度没有修正，通常偏大 5–10%（形状和角度不受影响）")
    med = lambda z, r: np.median(z[r[0]:r[1] + 1], axis=0)
    H = [np.array(m) for m in ([cal["H"]] if phys else [])]
    if phys:                                                   # the same pictures with slightly wrong reference points
        for i in range(len(cal["ref"])):
            for k in (0, 1):
                m = cal["ref"].copy()
                m[i, k] += cal["click_px"]
                H.append(cv.findHomography(m[:, :2], m[:, 2:], 0)[0])
    corners = [med(axle, steps[0][1])] + [med(axle, s[2]) for s in steps if s[0] == "F"]
    corner_px = plane.back(np.array(corners))
    variants = [V.Plane(m).to(corner_px) for m in H] or [np.array(corners)]
    table, base = [], None
    n_leg = 0
    for i, s in enumerate(steps):
        r = dict(step=i + 1, kind={"F": "直行", "L": "左转", "R": "右转"}[s[0]], start_s=float(t[s[1][1]]), end_s=float(t[s[2][0]]),
                 heading_deg=float(med(a, s[2])), change_deg=float(med(a, s[2]) - med(a, s[1])), length=None, length_u=None, course_deg=None, bow=None,
                 target_deg=None, oled_deg=None, axle_shift=None)
        if s[0] == "F":
            q = [m[n_leg + 1] - m[n_leg] for m in variants]
            L = [float(np.linalg.norm(z)) for z in q]
            course = [math.degrees(math.atan2(-z[0], z[1])) for z in q]
            base = course[0] if base is None else base
            r["length"], r["course_deg"] = factor * L[0], V.wrap(course[0] - base)
            r["length_u"] = factor * math.sqrt((2 * math.sqrt(sum((z - L[0]) ** 2 for z in L[1:]))) ** 2 + (2 * px) ** 2 + (2 * (scatter or 0)) ** 2
                                                  + (0.0 if turns else math.radians(abs(r["change_deg"])) * size / 2) ** 2)      # no turn: the centre is unknown
            seg = axle[s[1][1]:s[2][0] + 1]
            nrm = np.array([-q[0][1], q[0][0]]) / L[0]
            dev = (seg - corners[n_leg]) @ nrm
            r["bow"] = factor * float(dev[np.argmax(np.abs(dev))])
            n_leg += 1
        else:
            r["axle_shift"] = factor * float(np.linalg.norm(med(axle, s[2]) - med(axle, s[1])))
        if headings and i < len(headings):
            r["oled_deg"] = float(headings[i])
        table.append(r)
    res = dict(shape=shape, kinds=kinds, unit=unit, physical=phys, factor=factor, heights=heights, drift_deg=drift[0], drift=factor * drift[1],
               centre_offset=factor * offset, centre_scatter=None if scatter is None else factor * scatter, centre_moves=[factor * m[0] for m in moves],
               duration_s=table[-1]["end_s"] - table[0]["start_s"], end_gap=factor * float(np.linalg.norm(corners[-1] - corners[0])), fit=None)
    fit = None
    if want and kinds == want:
        h0 = 0.0
        for r, st in zip(table, SHAPES[shape][1]):
            h0 += st[0] if len(st) == 1 else 0
            r["target_deg"] = h0
        if len(corners) > 2:
            side, fit, resid = fit_shape(ideal(shape), np.array(corners))
            res["fit"] = dict(side=factor * side, rms=factor * float(np.sqrt(np.mean(resid ** 2))), max=factor * float(resid.max()), percent=100 * float(resid.max()) / side)
    # ---- 7 files
    out = out_root / time.strftime(f"path_{P.safe(name or shape)}_%Y%m%d_%H%M%S")
    k = 1
    while out.exists():
        k += 1
        out = out.with_name(out.name.split("~")[0] + f"~{k}")
    out.mkdir(parents=True)
    pix, box = plane.back(axle), plane.back(xy)
    P.write_csv(out / "path.csv", [dict(frame=r["frame"], t_s=round(float(t[i]), 4), heading_deg=round(float(a[i]), 3), axle_x=round(factor * float(axle[i][0]), 2),
                                        axle_y=round(factor * float(axle[i][1]), 2), axle_px=round(float(pix[i][0]), 2), axle_py=round(float(pix[i][1]), 2),
                                        box_x=round(factor * float(xy[i][0]), 2), box_y=round(factor * float(xy[i][1]), 2), heading_raw_deg=round(float(raw_a[i]), 3),
                                        points=r["n"], residual_px=round(r["residual_px"], 3)) for i, r in enumerate(rows)],
                ["frame", "t_s", "heading_deg", "axle_x", "axle_y", "axle_px", "axle_py", "box_x", "box_y", "heading_raw_deg", "points", "residual_px"])
    P.write_csv(out / "steps.csv", [{k: round(x, 3) if isinstance(x, float) else x for k, x in r.items()} for r in table], list(table[0]))
    chart(out / "path.png", axle * factor, xy * factor, np.array(corners) * factor, None if fit is None else fit * factor, res)
    pictures(v, rows, pix, None if fit is None else plane.back(fit), out, say, videos, w, h)
    (out / "result.json").write_text(json.dumps(dict(video=str(video), start=start, end=end, poly=poly.tolist(), result=res, steps=table, warnings=warn),
                                                ensure_ascii=False, indent=1), encoding="utf-8")
    report(out, video, res, table, warn)
    return out, dict(res, steps=table, warnings=warn)


# ------------------------------------------------------------------ output
def chart(path, axle, box, corners, fit, res):
    f = P.figure(7.2, 7.2)
    ax = f.add_subplot()
    ax.plot(*box.T, color="#bbbbbb", lw=1, label="车顶框中心（不是车的路径）")
    if fit is not None:
        ax.plot(*fit.T, color=P.ORANGE, lw=1.6, ls="--", label=f"理想{NAMES[res['shape']]}（大小、位置、方向按转角拟合）")
    ax.plot(*axle.T, color=P.BLUE, lw=2.2, label="实测：旋转中心")
    ax.plot(*corners.T, "o", color=P.INK, ms=4)
    ax.annotate("起点", corners[0], xytext=(8, -14), textcoords="offset points", color=P.INK)
    ax.annotate("终点", corners[-1], xytext=(8, 8), textcoords="offset points", color=P.INK)
    ax.set_aspect("equal", adjustable="datalim")
    P.style(ax, "俯视轨迹（逐帧实测，未平滑）", f"x（{res['unit']}）", f"y（{res['unit']}）")
    ax.legend(frameon=False, fontsize=9, loc="upper center", bbox_to_anchor=(0.5, -0.09))
    f.savefig(path)


def line(img, pts, color, width):
    cv.polylines(img, [np.int32(np.round(np.asarray(pts) * 16))], False, color, width, cv.LINE_AA, 4)


def pictures(v, rows, pix, fit, out, say, videos, w, h):
    """overlay.mp4: original frames with the path driven so far; trail_black.mp4: the same line on black (blend mode 'screen' in Premiere)."""
    lw = max(3, round(max(w, h) / 320))
    if videos:
        size = (w // 2 * 2, h // 2 * 2)
        files = [cv.VideoWriter(str(out / n), cv.VideoWriter_fourcc(*"mp4v"), v.fps, size) for n in ("overlay.mp4", "trail_black.mp4")]
        black, at = np.zeros((h, w, 3), np.uint8), {r["frame"]: i for i, r in enumerate(rows)}
        k = 0
        for fr in range(rows[0]["frame"], rows[-1]["frame"] + 1):
            k = at.get(fr, k)
            img = v.read(fr).copy()
            trail = black.copy()
            for x in (img, trail):
                if k:
                    line(x, pix[:k + 1], (255, 170, 40), lw)
                cv.circle(x, tuple(int(q) for q in np.round(pix[k])), 2 * lw, (255, 255, 255), -1, cv.LINE_AA)
            files[0].write(img[:size[1], :size[0]])
            files[1].write(trail[:size[1], :size[0]])
            if fr % 60 == 0:
                say(f"生成叠加视频 {fr - rows[0]['frame']}/{rows[-1]['frame'] - rows[0]['frame']}")
        for x in files:
            x.release()
    img = v.read(rows[-1]["frame"]).copy()
    if fit is not None:
        for p, q in zip(fit, fit[1:]):
            n = max(2, int(np.linalg.norm(q - p) / (6 * lw)))
            for i in range(0, n, 2):
                line(img, [p + (q - p) * i / n, p + (q - p) * min(1, (i + 1) / n)], (60, 110, 245), lw)
    line(img, pix, (255, 170, 40), lw)
    P.write_image(out / "final.jpg", img)


def report(out, video, res, table, warn):
    e, u = html.escape, res["unit"]
    f = lambda x, d=1, sign=False: "—" if x is None else f"{x:{'+' if sign else ''}.{d}f}"
    has = any(r["oled_deg"] is not None for r in table)
    head = "<tr><th>步骤<th>开始 s<th>结束 s<th>目标航向 °<th>视觉航向 °" + ("<th>OLED 航向 °<th>OLED − 视觉 °" if has else "") + f"<th>长度 {u}<th>行进方向 °<th>最大侧偏 {u}<th>转向时中心移动 {u}</tr>"
    body = ""
    for r in table:
        body += f"<tr><td>{r['step']} {r['kind']}<td>{f(r['start_s'], 2)}<td>{f(r['end_s'], 2)}<td>{f(r['target_deg'], 0, True)}<td>{f(r['heading_deg'], 1, True)}"
        if has:
            body += f"<td>{f(r['oled_deg'], 1, True)}<td>{f(None if r['oled_deg'] is None else r['oled_deg'] - r['heading_deg'], 1, True)}"
        body += f"<td>{f(r['length'], 0)}" + (f" ± {r['length_u']:.0f}" if r["length_u"] else "") + f"<td>{f(r['course_deg'], 1, True)}<td>{f(r['bow'], 1, True)}<td>{f(r['axle_shift'], 1)}</tr>"
    fit = res["fit"]
    facts = [f"总时长 {res['duration_s']:.1f} s，起点到终点 {res['end_gap']:.0f} {u}"]
    if fit:
        facts.append(f"与理想{NAMES[res['shape']]}比较：拟合边长 {fit['side']:.0f} {u}；转角位置偏差均方根 {fit['rms']:.1f} {u}，最大 {fit['max']:.1f} {u}（边长的 {fit['percent']:.0f}%）")
    if res["centre_moves"]:
        facts.append(f"旋转中心（估计）：离车顶框中心 {res['centre_offset']:.0f} {u}，转向时最多移动 {max(res['centre_moves']):.1f} {u}"
                     + ("" if res["centre_scatter"] is None else f"，各次转向单独估计的差别最多 {res['centre_scatter']:.1f} {u}"))
    facts.append(f"停顿处用首帧直接匹配校正了追踪的累计误差：最多 {res['drift_deg']:.2f}°、{res['drift']:.1f} {u}")
    facts.append(f"长度按高度修正，系数 {res['factor']:.3f}（车顶 {res['heights'][0]:.0f} mm，相机 {res['heights'][1]:.0f} mm）" if res["heights"] and res["physical"] else "长度没有按高度修正")
    media = "<h2>叠加视频</h2><p>overlay.mp4：原画面加轨迹。trail_black.mp4：黑底轨迹，与原视频逐帧对应，剪辑时用“滤色”混合。</p>" if (out / "overlay.mp4").exists() else ""
    text = f"""<!doctype html><html lang="zh"><meta charset="utf-8"><title>整段轨迹</title><style>body{{font:15px/1.6 "Microsoft YaHei",sans-serif;max-width:1080px;margin:28px auto;padding:0 16px;color:#191919}}
table{{border-collapse:collapse;width:100%;font-size:13px}}th,td{{border-bottom:1px solid #e6e6e6;padding:5px 7px;text-align:right}}th:first-child,td:first-child{{text-align:left}}
img{{max-width:49%;vertical-align:top}}li.w{{color:#a33}}</style><h1>整段轨迹：{e(NAMES[res['shape']])}</h1><p>{e(Path(video).name)}</p>
<ul>{''.join(f'<li>{e(x)}</li>' for x in facts)}{''.join(f'<li class="w">{e(x)}</li>' for x in warn)}</ul>
<table>{head}{body}</table><p><img src="path.png"> <img src="final.jpg"></p>{media}
<h2>怎么读这份结果</h2><ul>
<li><b>测量值</b>：每一帧的车顶位置和角度，来自画面本身。没有平滑，也没有向理想路径靠拢。</li>
<li><b>估算值</b>：旋转中心（转向时最不动的那一点）；长度后面的 ±（参考点点击误差、像素误差和旋转中心差别，约两倍标准差）。</li>
<li><b>理想形状</b>（虚线）的大小、位置和方向是按实测转角拟合的，只用来看形状。程序控制的是时间，不是距离，所以没有“目标长度”。</li>
<li>左转为正。航向以起始帧为 0。角度和长度的绝对精度取决于地面标定，还没有用独立量具验证。</li></ul></html>"""
    (out / "report.html").write_text(text, encoding="utf-8")
