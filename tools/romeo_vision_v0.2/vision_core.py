"""Romeo Vision v0.2 core: rotation of a rigid car top in a fixed-camera video. No GUI, no file output.

Angles: degrees, positive = counter-clockwise seen from above (left turn).
Three measurements that do not share their errors:
  endpoint  first and last frame only (SIFT + RANSAC, or a rotation scan if there is too little texture), no accumulation
  track     Lucas-Kanade + RANSAC from frame to frame (curve, trajectory, cross-check)
  manual    points clicked by the user in the first and in the last frame
measure() combines them and never returns a result angle when they contradict each other."""
import math
from pathlib import Path

import cv2 as cv
import numpy as np

AGREE_DEG = 1.0          # methods closer than this confirm each other
REJECT_DEG = 2.0         # further apart: no result
LK = dict(winSize=(21, 21), maxLevel=3, criteria=(cv.TERM_CRITERIA_EPS | cv.TERM_CRITERIA_COUNT, 30, 0.01))


class VisionError(ValueError):
    pass


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


# ------------------------------------------------------------------ video
class Video:
    def __init__(self, path):
        self.path = str(path)
        if not Path(path).exists():
            raise VisionError(f"找不到视频：{path}")
        self.cap = cv.VideoCapture(self.path)
        self.fps = self.cap.get(cv.CAP_PROP_FPS)
        self.n = int(self.cap.get(cv.CAP_PROP_FRAME_COUNT))
        if not self.cap.isOpened() or not self.fps > 0 or self.n < 2:
            raise VisionError(f"无法读取视频：{path}")
        self.pos = -1

    def read(self, i):
        """Frame i. Short distances are decoded in order, because seeking in phone videos can miss by a few frames."""
        if not 0 <= i < self.n:
            raise VisionError(f"帧 {i} 超出视频范围 0–{self.n - 1}")
        if not self.pos <= i - 1 <= self.pos + 90 or self.pos < 0:
            if i:
                self.cap.set(cv.CAP_PROP_POS_FRAMES, max(0, i - 2))
                self.pos = int(round(self.cap.get(cv.CAP_PROP_POS_FRAMES))) - 1
            if not i or self.pos > i - 1:
                self.cap.release()
                self.cap = cv.VideoCapture(self.path)
                self.pos = -1
        img = None
        while self.pos < i:
            ok, img = self.cap.read()
            if not ok:
                raise VisionError(f"第 {i} 帧解码失败")
            self.pos += 1
            self.t = self.cap.get(cv.CAP_PROP_POS_MSEC) / 1000.0
        return img

    def close(self):
        self.cap.release()


def gray(img):
    """Grey picture with local brightness and contrast evened out: LK assumes constant brightness, phones change the exposure."""
    g = (cv.cvtColor(img, cv.COLOR_BGR2GRAY) if img.ndim == 3 else img).astype(np.float32)
    mean = cv.boxFilter(g, -1, (41, 41))
    dev = np.sqrt(np.maximum(cv.boxFilter(g * g, -1, (41, 41)) - mean * mean, 0))
    return np.clip(128 + 45 * (g - mean) / (dev + 8), 0, 255).astype(np.uint8)


# ------------------------------------------------------------------ floor plane
class Plane:
    """Pixel -> measuring coordinates (y up). Without a valid calibration these are image coordinates.
    The homography belongs to the FLOOR. The car top is higher, but parallel to it: projecting one parallel plane onto the other from the
    camera centre is a pure scaling, so rotation angles stay exact (lengths and positions do not)."""

    def __init__(self, H=None):
        self.H = H
        self.inv = None if H is None else np.linalg.inv(H)

    def to(self, p):
        p = np.asarray(p, np.float64).reshape(-1, 2)
        if self.H is None:
            return p * (1.0, -1.0)
        return cv.perspectiveTransform(p[None], self.H)[0]

    def back(self, q):
        q = np.asarray(q, np.float64).reshape(-1, 2)
        if self.H is None:
            return q * (1.0, -1.0)
        return cv.perspectiveTransform(q[None], self.inv)[0]

    def unit(self, p):
        """Measuring units per pixel around p."""
        a = self.to([p, (p[0] + 10, p[1]), (p[0], p[1] + 10)])
        return (np.linalg.norm(a[1] - a[0]) + np.linalg.norm(a[2] - a[0])) / 20


def calibrate(points, size):
    """points: [(px, py, X, Y)] with X right, Y up in mm, seen from above, all on the floor. -> dict(ok, H, note, warnings, ...)"""
    r = dict(ok=False, H=None, note="", warnings=[], eps=None, tilt=None, loo=None, n=len(points))
    if len(points) < 4:
        r["note"] = "没有平面标定（至少需要 4 个共面参考点）"
        return r
    a = np.asarray(points, np.float64)
    px, mm = a[:, :2], a[:, 2:]
    w, h = size
    hull = cv.convexHull(px.astype(np.float32))
    area = cv.contourArea(hull) / (w * h)
    H, _ = cv.findHomography(px, mm, 0)
    if H is None or area < 0.005 or len(hull) < 4 or np.linalg.cond(H) > 1e12:
        r["note"] = "参考点太集中或接近共线，无法标定"
        return r
    if area < 0.03:
        r["warnings"].append(f"参考点只覆盖画面的 {100 * area:.1f}%，标定误差会放大")
    G = np.linalg.inv(H)
    d = [np.linalg.det(np.array([[H[0, 0] - H[2, 0] * x, H[0, 1] - H[2, 1] * x], [H[1, 0] - H[2, 0] * y, H[1, 1] - H[2, 1] * y]])) *
         np.sign(H[2] @ (u, v, 1)) for (u, v), (x, y) in zip(px, cv.perspectiveTransform(px[None], H)[0])]
    if max(d) > 0:                                   # y down in the picture, y up on the floor: must be mirrored
        r["note"] = "参考点的顺序或坐标方向不对（从上往下看：X 向右，Y 向上），或视频是镜像的"
        return r
    # a real camera (square pixels, centre of the picture) must be able to see the plane like this: tests 4 points as well
    best = None
    for f in np.geomspace(0.5, 6.0, 60) * max(w, h):
        K = np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1.0]])
        c = np.linalg.inv(K) @ G
        n1, n2 = np.linalg.norm(c[:, 0]), np.linalg.norm(c[:, 1])
        e = max(abs(n1 / n2 - 1), abs(c[:, 0] @ c[:, 1]) / (n1 * n2))
        z = np.cross(c[:, 0] / n1, c[:, 1] / n2)
        t = math.degrees(math.acos(min(1.0, abs(z[2]) / np.linalg.norm(z))))
        if best is None or e < best[0]:
            best = (e, t)
    r["eps"], r["tilt"] = best
    if r["eps"] > 0.03:
        r["note"] = f"参考点与尺寸不相符（几何误差 {100 * r['eps']:.1f}%）：检查点击顺序、长宽是否写反"
        return r
    if r["tilt"] > 35:
        r["note"] = f"相机倾斜约 {r['tilt']:.0f}°，过大，或参考尺寸输入错误"
        return r
    if r["tilt"] > 20:
        r["warnings"].append(f"推算相机倾斜约 {r['tilt']:.0f}°，请核对参考尺寸，并尽量改为正上方拍摄")
    if r["eps"] > 0.012:
        r["warnings"].append(f"参考点几何误差 {100 * r['eps']:.1f}%，角度误差最多约 {math.degrees(r['eps'] / 2):.1f}°")
    if len(points) >= 5:
        e = []
        for i in range(len(points)):
            k = np.arange(len(points)) != i
            Hi, _ = cv.findHomography(px[k], mm[k], 0)
            e.append(np.inf if Hi is None else np.linalg.norm(cv.perspectiveTransform(px[i][None, None], Hi)[0, 0] - mm[i]))
        r["loo"] = float(np.sqrt(np.mean(np.square(e))))
        span = np.linalg.norm(mm.max(0) - mm.min(0))
        if r["loo"] > 0.02 * span:
            r["note"] = f"参考点互相矛盾（留一检验误差 {r['loo']:.1f} mm）"
            return r
    side = np.mean([np.linalg.norm(px[i] - px[(i + 1) % 4]) for i in range(4)])
    r["ref"], r["click_px"] = a, float(max(1.0, r["eps"] * side / 2))       # assumed error of one reference point: 1 px, more if the points do not fit
    r.update(ok=True, H=H, note="平面标定有效" + ("（含冗余点检验）" if len(points) >= 5 else "（4 点，没有冗余点）"))
    return r


# ------------------------------------------------------------------ rigid fit
def rigid(P, Q, plane, thr=2.0):
    """Rotation of matched pixel points P -> Q in measuring coordinates, RANSAC + least squares. None if not enough support."""
    P, Q = np.asarray(P, np.float64).reshape(-1, 2), np.asarray(Q, np.float64).reshape(-1, 2)
    if len(P) < 2:
        return None
    u = plane.unit(P.mean(0))
    a, b = plane.to(P) / u, plane.to(Q) / u          # about one unit per pixel
    if len(P) == 2:
        inn = np.ones(2, bool)
    else:
        M, m = cv.estimateAffinePartial2D(a, b, method=cv.RANSAC, ransacReprojThreshold=thr, maxIters=3000, confidence=0.999)
        if M is None:
            return None
        inn = m.ravel().astype(bool)
    if inn.sum() < 2:
        return None
    for _ in range(3):
        x, y = a[inn], b[inn]
        mx, my = x.mean(0), y.mean(0)
        x, y = x - mx, y - my
        s, c = (x[:, 0] * y[:, 1] - x[:, 1] * y[:, 0]).sum(), (x * y).sum()
        if (x ** 2).sum() < 1e-9:
            return None
        ang, k = math.atan2(s, c), math.hypot(s, c) / (x ** 2).sum()
        R = k * np.array([[math.cos(ang), -math.sin(ang)], [math.sin(ang), math.cos(ang)]])
        res = np.linalg.norm((a - mx) @ R.T + my - b, axis=1)
        new = res <= thr if len(P) > 2 else inn
        if new.sum() < 2 or (new == inn).all():
            break
        inn = new
    rms = float(np.sqrt(np.mean(res[inn] ** 2)))
    lever = float(np.sqrt((x ** 2).sum()))           # sqrt(n) * rms radius
    return dict(angle=math.degrees(ang), scale=k, inliers=inn, n=int(inn.sum()), total=len(P), rms=rms, radius=lever / math.sqrt(len(x)),
                se=math.degrees(max(rms, 0.05) / lever), R=R, a0=mx * u, b0=my * u)


def pixel_pose(P, Q, thr=2.5):
    M, _ = cv.estimateAffinePartial2D(np.float32(P), np.float32(Q), method=cv.RANSAC, ransacReprojThreshold=thr)
    return M


def polygon_mask(shape, poly, shrink=0):
    m = np.zeros(shape[:2], np.uint8)
    cv.fillPoly(m, [np.int32(np.round(poly))], 255)
    return cv.erode(m, np.ones((2 * shrink + 1,) * 2, np.uint8)) if shrink else m


def visible(poly, w, h):
    """Part of the box inside the picture -> polygon, fraction of its area. The car may stand at the edge: after a turn a corner of the box
    can lie outside, and what is still in the picture is enough to measure."""
    hull = cv.convexHull(np.float32(poly))
    whole = cv.contourArea(hull)
    area, part = cv.intersectConvexConvex(hull, np.float32([(1, 1), (w - 2, 1), (w - 2, h - 2), (1, h - 2)]))
    if whole < 1 or part is None or len(part) < 3:
        return np.zeros((0, 2)), 0.0
    return np.float64(part).reshape(-1, 2), float(area / whole)


def corners(g, poly, count=120):
    if len(poly) < 3:
        return np.zeros((0, 2), np.float32)
    side = min(np.ptp(np.asarray(poly)[:, 0]), np.ptp(np.asarray(poly)[:, 1]))
    m = polygon_mask(g.shape, poly, int(min(7, side / 12)))
    p = cv.goodFeaturesToTrack(g, count, 0.01, 5, mask=m, blockSize=5)
    return np.zeros((0, 2), np.float32) if p is None else p.reshape(-1, 2)


def flow(a, b, p):
    """Forward-backward checked LK. -> points of a, points of b"""
    if len(p) == 0:
        return p, p
    p = np.float32(p).reshape(-1, 1, 2)
    q, s1, _ = cv.calcOpticalFlowPyrLK(a, b, p, None, **LK)
    r, s2, _ = cv.calcOpticalFlowPyrLK(b, a, q, None, **LK)
    ok = (s1.ravel() == 1) & (s2.ravel() == 1) & (np.linalg.norm((r - p)[:, 0], axis=1) < 0.7)
    return p[ok][:, 0], q[ok][:, 0]


def refine(g0, g1, poly, M):
    """Matches between two frames for an approximately known pixel pose M: turn g1 back, then LK. -> P, Q in pixels"""
    h, w = g0.shape
    back = cv.warpAffine(g1, M, (w, h), flags=cv.INTER_LINEAR | cv.WARP_INVERSE_MAP, borderMode=cv.BORDER_REPLICATE)
    P, q = flow(g0, back, corners(g0, poly))
    return P, (q @ M[:, :2].T + M[:, 2]) if len(q) else q


# ------------------------------------------------------------------ endpoint measurement
def endpoint(g0, g1, poly, plane):
    """Angle between two frames without the frames in between. -> dict or dict(error=...)"""
    cands, notes = [], []
    sift = cv.SIFT_create(contrastThreshold=0.02)
    k0, d0 = sift.detectAndCompute(g0, polygon_mask(g0.shape, poly, 2))
    k1, d1 = sift.detectAndCompute(g1, None)
    if d0 is not None and d1 is not None and len(k0) >= 4 and len(k1) >= 4:
        good = [m[0] for m in cv.BFMatcher().knnMatch(d0, d1, k=2) if len(m) == 2 and m[0].distance < 0.75 * m[1].distance]
        P = np.float32([k0[m.queryIdx].pt for m in good]).reshape(-1, 2)
        Q = np.float32([k1[m.trainIdx].pt for m in good]).reshape(-1, 2)
        moved = np.linalg.norm(P - Q, axis=1) > 2.0      # texture that did not move is floor inside the box (or the car did not turn)
        for name, sel in (("sift", moved), ("sift-static", ~moved)):
            if sel.sum() >= 5:
                f = rigid(P[sel], Q[sel], plane)
                if f and f["n"] >= 5 and f["n"] >= 0.3 * sel.sum():
                    M = pixel_pose(P[sel][f["inliers"]], Q[sel][f["inliers"]])
                    if M is not None:
                        cands.append((f["n"], name, M))
    if cands:
        cands.sort(key=lambda c: -c[0])
        if len(cands) == 2:
            if cands[0][1] == "sift-static" and cands[1][0] >= 5:
                cands.reverse()
            notes.append("车身框内有一部分画面没有随车转动，框里可能包含地面")
        _, name, M = cands[0]
    else:
        M, score, second = scan(g0, g1, poly)
        name = "scan"
        if M is None or score < 0.6:
            return dict(error=f"首尾帧无法匹配（特征不足，旋转搜索相关度 {score:.2f}）")
        if second > score - 0.08:
            return dict(error=f"首尾帧有两个同样可能的角度（相关度 {score:.2f} 与 {second:.2f}），车顶图案接近对称")
        notes.append("车顶纹理不足，首尾角度由旋转搜索得到")
    P, Q = refine(g0, g1, poly, M)
    f = rigid(P, Q, plane, 1.5)
    if not f or f["n"] < 6:
        return dict(error="首尾帧精确匹配的点不足 6 个")
    f.update(method=name, notes=notes, P=P[f["inliers"]], Q=Q[f["inliers"]])
    if f["n"] < 0.5 * f["total"]:
        notes.append(f"首尾匹配只有 {f['n']}/{f['total']} 个点一致")
    if f["n"] < 12:
        notes.append(f"首尾匹配点较少（{f['n']} 个）")
    if f["radius"] < 12:
        notes.append(f"匹配点集中在半径 {f['radius']:.0f} 像素内，角度分辨率低")
    return f


def scan(g0, g1, poly):
    """Best rotation by masked template matching over 360 deg. -> pixel pose, score, best score at least 20 deg away from it"""
    p = np.float32(poly)
    c = p.mean(0)
    rad = float(np.max(np.linalg.norm(p - c, axis=1))) + 2
    s = min(1.0, 40.0 / rad)
    small = cv.resize(cv.GaussianBlur(g1, (0, 0), 0.5 / s) if s < 1 else g1, None, fx=s, fy=s, interpolation=cv.INTER_AREA)
    src = cv.GaussianBlur(g0, (0, 0), 0.5 / s) if s < 1 else g0
    d = int(2 * rad * s) + 1
    mask0 = polygon_mask(g0.shape, poly, 1)
    if min(small.shape) <= d:
        return None, 0.0, 0.0
    res = []
    for a in np.arange(0, 360, 3.0):
        R = cv.getRotationMatrix2D((float(c[0]), float(c[1])), a, s)
        R[:, 2] += d / 2 - c
        t = cv.warpAffine(src, R, (d, d), flags=cv.INTER_AREA if s < 1 else cv.INTER_LINEAR)
        m = (cv.warpAffine(mask0, R, (d, d)) > 200).astype(np.float32)
        if float(t[m > 0].std()) < 4:
            return None, 0.0, 0.0
        z = cv.matchTemplate(small.astype(np.float32), t.astype(np.float32), cv.TM_CCOEFF_NORMED, mask=m)
        z[~np.isfinite(z)] = -1
        _, v, _, loc = cv.minMaxLoc(np.clip(z, -1, 1))
        res.append((v, a, loc))
    v, a, loc = max(res)
    second = max(r[0] for r in res if abs(wrap(r[1] - a)) > 20)
    M = cv.getRotationMatrix2D((float(c[0]), float(c[1])), a, 1.0)
    M[:, 2] += (np.array(loc) + d / 2) / s - c
    return M, float(v), float(second)


def manual(pairs, plane, click_px=1.5):
    """pairs: [(x0, y0, x1, y1)] the same car points in the first and last frame."""
    a = np.asarray(pairs, np.float64).reshape(-1, 4)
    if len(a) < 2:
        return dict(error="手动对应点不足 2 对")
    f = rigid(a[:, :2], a[:, 2:], plane, 1e9)
    if not f:
        return dict(error="手动对应点重合")
    f.update(notes=[], P=a[:, :2], Q=a[:, 2:])
    f["se"] = math.degrees(math.sqrt(2) * max(click_px, f["rms"]) / (f["radius"] * math.sqrt(len(a))))
    if len(a) == 2:
        f["notes"].append("只有 2 对手动点，点错无法发现")
    if f["rms"] > 4 or abs(f["scale"] - 1) > 0.05:
        return dict(error=f"手动对应点互相矛盾（残差 {f['rms']:.1f} 像素，比例 {f['scale']:.3f}）")
    return f


# ------------------------------------------------------------------ tracking
def track(video, start, end, poly, plane, on_frame=None):
    """Frame-to-frame LK + RANSAC. The next frame is first turned back by the predicted pose, so that patches do not rotate inside the LK
    window and the standing floor around the car cannot pull the result (v0.1 lost 4-9 deg this way in the synthetic test)."""
    img = video.read(start)
    H, W = img.shape[:2]
    poly = visible(poly, W, H)[0]
    if len(poly) < 3:
        return dict(rows=[], reason="车顶框在画面外", gaps=0, first=0, replenished=0)
    size = int(2 * (1.5 * np.max(np.linalg.norm(poly - poly.mean(0), axis=1)) + 30))     # only the surroundings of the car are processed
    prev, op = window(img, poly.mean(0), size)
    A = np.array([[1.0, 0, 0], [0, 1, 0], [0, 0, 1]])        # pixel pose first frame -> current frame
    step, angle = np.eye(3), 0.0
    pts = corners(prev, poly - op) + np.float32(op)
    first = len(pts)
    rows, lost, gaps, replen, reason = [], 0, 0, 0, "complete"
    c0 = poly.mean(0)
    t0 = getattr(video, "t", start / video.fps)
    if first < 8:
        return dict(rows=[], reason=f"车身框内特征太少（{first} 个）", gaps=0, first=first, replenished=0)

    def add(i, t, n, res):
        c = A[:2, :2] @ c0 + A[:2, 2]
        q = plane.to([c])[0]
        rows.append(dict(frame=i, t=t - t0, angle=angle, px=float(c[0]), py=float(c[1]), x=float(q[0]), y=float(q[1]), n=n, residual_px=res))
    add(start, t0, first, 0.0)
    if on_frame:
        on_frame(img, A, pts, rows)
    for i in range(start + 1, end + 1):
        img = video.read(i)
        t = getattr(video, "t", i / video.fps)
        cur, fit = None, None
        for guess in (np.linalg.matrix_power(step, lost + 1), np.eye(3)):      # constant velocity (also over skipped frames), then standstill
            cut, oc = window(img, (guess @ A)[:2, :2] @ c0 + (guess @ A)[:2, 2], size)
            if cut is None:
                continue
            G = shift(-oc) @ guess @ shift(op)
            back = cv.warpAffine(cut, G[:2], (size, size), flags=cv.INTER_LINEAR | cv.WARP_INVERSE_MAP, borderMode=cv.BORDER_REPLICATE)
            P, q = flow(prev, back, pts - np.float32(op))
            P, q = P + np.float32(op), q + np.float32(op)
            Q = q @ guess[:2, :2].T + guess[:2, 2]
            seen = (Q >= 2).all(1) & (Q[:, 0] < W - 2) & (Q[:, 1] < H - 2)      # points that left the picture are not real matches
            P, Q = P[seen], Q[seen]
            if len(P) >= 6:
                f = rigid(P, Q, plane, 1.5)
                if f and f["n"] >= 6 and f["n"] >= 0.5 * len(P) and 0.93 < f["scale"] < 1.07 and abs(f["angle"]) < 40 * (lost + 1):
                    M = pixel_pose(P[f["inliers"]], Q[f["inliers"]])
                    if M is not None and (fit is None or f["n"] > fit[0]["n"]):
                        fit = (f, M, Q[f["inliers"]])
                        cur, ocur = cut, oc
                    if f["n"] >= 0.7 * len(pts):
                        break
        if fit is None:
            lost += 1
            gaps += 1
            if lost > max(4, 0.2 * video.fps):
                reason = f"第 {i - lost + 1} 帧起跟丢（遮挡、模糊或离开画面）"
                break
            continue                                          # keep the last good frame as reference
        f, M, pts = fit
        step = np.vstack([M, [0, 0, 1]]) if not lost else step
        lost = 0
        A = np.vstack([M, [0, 0, 1]]) @ A
        angle += f["angle"]
        prev, op = cur, ocur
        now = poly @ A[:2, :2].T + A[:2, 2]
        if len(pts) < max(20, 0.6 * first):
            new = corners(cur, visible(now, W, H)[0] - op) + np.float32(op)
            far = [p for p in new if len(pts) == 0 or np.min(np.linalg.norm(pts - p, axis=1)) > 4]
            if far:
                pts = np.float32(np.vstack([pts, far]))
                replen += 1
        add(i, t, f["n"], f["rms"])
        if on_frame:
            on_frame(img, A, pts, rows)
    if lost and reason == "complete":
        reason = "最后几帧跟丢"
    return dict(rows=rows, reason=reason, gaps=gaps, first=first, replenished=replen)


def window(img, centre, size):
    """Grey square cut-out around centre (replicated outside the picture) and its origin."""
    o = np.round(np.asarray(centre) - size / 2).astype(int)
    h, w = img.shape[:2]
    x0, y0, x1, y1 = max(0, o[0]), max(0, o[1]), min(w, o[0] + size), min(h, o[1] + size)
    if x1 - x0 < 40 or y1 - y0 < 40:
        return None, o
    c = cv.copyMakeBorder(img[y0:y1, x0:x1], y0 - o[1], o[1] + size - y1, x0 - o[0], o[0] + size - x1, cv.BORDER_REPLICATE)
    return gray(c), o


def shift(v):
    return np.array([[1.0, 0, v[0]], [0, 1, v[1]], [0, 0, 1]])


def calibration_error(cal, P, Q):
    """Standard deviation of the angle (deg) caused by imprecise reference points: every coordinate is moved a little, one after the other."""
    base, total = rigid(P, Q, Plane(cal["H"]), 1e9), 0.0
    for i in range(len(cal["ref"])):
        for k in (0, 1):
            m = cal["ref"].copy()
            m[i, k] += cal["click_px"]
            H, _ = cv.findHomography(m[:, :2], m[:, 2:], 0)
            total += wrap(rigid(P, Q, Plane(H), 1e9)["angle"] - base["angle"]) ** 2
    return math.sqrt(total)


def camera_motion(g0, g1, polys):
    """Movement of the background between two frames in pixels / degrees. None if it cannot be judged."""
    m = np.full(g0.shape, 255, np.uint8)
    for p in polys:
        c = np.float64(p).mean(0)
        cv.circle(m, tuple(int(v) for v in c), int(1.5 * np.max(np.linalg.norm(np.float64(p) - c, axis=1))), 0, -1)
    p = cv.goodFeaturesToTrack(g0, 200, 0.01, 15, mask=m, blockSize=5)
    if p is None:
        return None
    P, Q = flow(g0, g1, p.reshape(-1, 2))
    if len(P) < 8:
        return None
    M, inn = cv.estimateAffinePartial2D(P, Q, method=cv.RANSAC, ransacReprojThreshold=1.0)
    if M is None or inn.sum() < 0.4 * len(P):
        return None
    k = inn.ravel() > 0
    return float(np.median(np.linalg.norm(Q[k] - P[k], axis=1))), abs(math.degrees(math.atan2(M[1, 0], M[0, 0])))


# ------------------------------------------------------------------ one trial
def measure(video, start, end, poly, cal=None, pairs=None, target=None, on_frame=None):
    """All methods for one turn and the verdict. status: OK / WARN / FAIL. angle is None unless a result may be used."""
    cal = cal or calibrate([], (1, 1))
    plane = Plane(cal["H"] if cal["ok"] else None)
    warn = list(cal["warnings"]) if cal["ok"] else [cal["note"] + "：以下是图像角度，不是物理角度"]
    if not 0 <= start < end < video.n:
        raise VisionError(f"起止帧无效：{start}–{end}（视频共 {video.n} 帧）")
    poly = np.float64(poly).reshape(-1, 2)
    g0, g1 = gray(video.read(start)), gray(video.read(end))
    h, w = g0.shape
    part, share = visible(poly, w, h)
    if cv.contourArea(cv.convexHull(np.float32(poly))) < 400:
        raise VisionError("车顶框太小，请重新框选这一段")
    if share < 0.3:
        raise VisionError(f"起始帧中车顶框只有 {100 * share:.0f}% 在画面内，请重新框选这一段")
    if share < 0.98:
        warn.append(f"起始帧中车顶框有 {100 * (1 - share):.0f}% 在画面外，只用画面内的部分；下次请让车离画面边缘远一些")
    poly = part
    blur = [cv.Laplacian(g, cv.CV_64F).var() for g in (g0, g1)]
    ep = endpoint(g0, g1, poly, plane)
    tr = track(video, start, end, poly, plane, on_frame)
    mn = manual(pairs, plane) if pairs else None
    rows = tr["rows"]
    ta = rows[-1]["angle"] if rows and tr["reason"] == "complete" else None
    if tr["reason"] != "complete":
        warn.append("光流追踪未完成：" + tr["reason"])
    elif tr["gaps"]:
        warn.append(f"光流有 {tr['gaps']} 帧未能匹配，已跳过")
    if rows and min(r["n"] for r in rows) < 12:
        warn.append(f"光流最少时只有 {min(r['n'] for r in rows)} 个有效点")

    ref = ta if ta is not None else target                    # number of full turns; two frames alone cannot tell it

    def full(a):
        return a if ref is None else a + 360.0 * round((ref - a) / 360.0)
    ea = None if "error" in ep else full(ep["angle"])
    ma = None if mn is None or "error" in mn else full(mn["angle"])
    for part, name in ((ep, "首尾帧"), (mn, "手动")):
        if part:
            warn += [f"{name}：{x}" for x in ([part["error"]] if "error" in part else part["notes"])]
    if ref is None and (ea is not None or ma is not None):
        warn.append("没有光流和目标角度，无法判断是否转过整圈")
    if ea is not None and cal["ok"] and abs(ep["scale"] - 1) > 0.03:
        warn.append(f"车顶大小变化 {100 * (ep['scale'] - 1):+.1f}%：车顶可能不平行于地面，或标定不准")
    # is the car really standing still at both ends? (needs frames outside the interval)
    M = _pose(ep)
    for name, i, j, g, dirn in (("起始", start, start - 3, g0, 0), ("结束", end, end + 3, g1, 1)):
        j = min(max(j, 0), video.n - 1)
        if j != i:
            p = poly if not dirn else (None if M is None else visible(poly @ M[:, :2].T + M[:, 2], w, h)[0])
            if p is not None and len(p) >= 3:
                P, Q = flow(g, gray(video.read(j)), corners(g, p))
                f = rigid(P, Q, plane, 1.5)
                if f and f["n"] >= 6 and abs(f["angle"]) > 0.3:
                    warn.append(f"{name}帧时车还在转动（3 帧内 {abs(f['angle']):.1f}°），请重新选帧")
    cam = camera_motion(g0, g1, [poly] + ([poly @ M[:, :2].T + M[:, 2]] if M is not None else []))
    if cam is None:
        warn.append("背景特征不足，无法检查相机是否移动")
    elif cam[0] > 1.5 or cam[1] > 0.15:
        warn.append(f"相机可能移动过（背景移动 {cam[0]:.1f} 像素，旋转 {cam[1]:.2f}°）")

    # verdict: the endpoint value (or the manual one) is the result; it needs an independent confirmation
    vals = {"endpoint": ea, "manual": ma, "track": ta}
    have = [k for k in ("endpoint", "manual", "track") if vals[k] is not None]
    main, status, angle = None, "FAIL", None
    if have and have[0] != "track":
        main = have[0]
        if main == "endpoint" and ma is not None and abs(ea - ma) > REJECT_DEG and ta is not None and abs(ma - ta) <= AGREE_DEG:
            main = "manual"                                   # two against one, and the user has looked at it
            warn.append(f"首尾自动值 {ea:.1f}° 与手动、光流都不符，采用手动值")
        others = [k for k in have if k != main]
        diffs = {k: abs(vals[k] - vals[main]) for k in others}
        near = [k for k in others if diffs[k] <= AGREE_DEG]
        far = [k for k in others if diffs[k] > REJECT_DEG]
        if far and not near:
            if any(150 < abs(wrap(vals[a] - vals[b])) for a in have for b in have):
                warn.append("两种方法相差约 180°：车顶图案可能接近对称，请贴不对称的卡片")
            warn.append("各方法互相矛盾（" + "，".join(f"{NAMES[k]} {vals[k]:.1f}°" for k in have) + "）：不给出结果，请手动选点")
        elif not others:
            angle, status = vals[main], "WARN"
            warn.append("只有一种方法有效，没有独立核对；建议补充手动对应点")
        else:
            angle = vals[main]
            status = "OK" if near and not far else "WARN"
            for k in others:
                if diffs[k] > AGREE_DEG:
                    warn.append(f"{NAMES[k]}与结果相差 {diffs[k]:.1f}°")
    elif ta is not None:
        warn.append(f"只有光流累计角度 {ta:.1f}°，没有首尾独立测量：不作为结果，请手动选点")
    bad = ("相机可能移动", "车还在转动", "框里可能包含地面", "车顶大小变化", "几何误差", "请核对参考尺寸")
    if status == "OK" and any(b in x for x in warn for b in bad):
        status = "WARN"
    u = None
    if angle is not None:
        src = ep if main == "endpoint" else mn
        spread = min((abs(vals[k] - angle) for k in have if k != main), default=REJECT_DEG)
        ucal = 2 * calibration_error(cal, src["P"], src["Q"]) if cal["ok"] else 0.0
        u = math.sqrt((2 * src["se"]) ** 2 + spread ** 2 + ucal ** 2 + 0.1 ** 2)
        if ucal > 1.0:
            status = "WARN"
            warn.append(f"地面标定不够精确，可能带来约 ±{ucal:.1f}° 的误差（估计每个参考点偏 {cal['click_px']:.1f} 像素）：压平 A4 纸，重新准确点四个角")
        if target is not None and abs(angle - target) > 15:
            status = "WARN"
            warn.append(f"与目标相差 {angle - target:+.1f}°：检查左右方向、目标角度和起止帧是否对应")
    return dict(status=status, angle=angle, main=main, physical=bool(cal["ok"]), uncertainty=u, endpoint=ea, track=ta, manual=ma, warnings=warn,
                rows=rows, endpoint_n=ep.get("n"), endpoint_method=ep.get("method"), endpoint_se=ep.get("se"), manual_rms=(mn or {}).get("rms"),
                camera=cam, sharpness=blur, pose=None if M is None else M.tolist())


NAMES = dict(endpoint="首尾帧", manual="手动", track="光流")


def _pose(ep):
    """Pixel pose first -> last frame from the endpoint match."""
    if "error" in ep:
        return None
    return pixel_pose(ep["P"], ep["Q"])


# ------------------------------------------------------------------ splitting a run into turns
def split_turns(rows, min_turn=20.0, still_s=0.25, still_deg=0.6):
    """rows of one long track -> [(start frame, end frame, angle)]. Pauses separate movements; a movement below min_turn directly after a
    turn is a correction and belongs to it."""
    t, a = np.array([r["t"] for r in rows]), np.array([r["angle"] for r in rows])
    fr = [r["frame"] for r in rows]
    still = np.zeros(len(t), bool)
    j = 0
    for i in range(len(t)):
        while t[i] - t[j] > still_s:
            j += 1
        if t[i] - t[0] >= still_s and np.ptp(a[j:i + 1]) < still_deg:
            still[j:i + 1] = True
    still[np.logical_and.accumulate(np.abs(a - a[0]) < still_deg / 2)] = True         # the user chose both ends while the car stood still
    still[::-1][np.logical_and.accumulate(np.abs(a[::-1] - a[-1]) < still_deg / 2)] = True
    spans, i = [], 0
    while i < len(t):
        if still[i]:
            k = i
            while k + 1 < len(t) and still[k + 1]:
                k += 1
            spans.append((i, k))
            i = k + 1
        else:
            i += 1
    turns, last = [], None                                  # frames: middle of the pause before and after, away from any movement
    for k, ((a0, a1), (b0, b1)) in enumerate(zip(spans, spans[1:])):
        d = float(np.median(a[b0:b1 + 1]) - np.median(a[a0:a1 + 1]))
        if abs(d) >= min_turn:
            turns.append([fr[(a0 + a1) // 2], fr[(b0 + b1) // 2], d])
            last = k
        elif turns and last == k - 1:                        # correction directly after the turn
            turns[-1][1:] = [fr[(b0 + b1) // 2], turns[-1][2] + d]
            last = k
    return [tuple(t) for t in turns]
