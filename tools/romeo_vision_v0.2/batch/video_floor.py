#!/usr/bin/env python3
"""Video material.   python video_floor.py <work folder> <output folder> [clips] [show]
clips  for every run, same size and frame count: plate_ (stabilised, clean), overlay_ (measured path), trail_ (path only, transparent, ProRes 4444)
show   1920 x 1080 clips with the source code beside the picture, and their layers __plate, __trail, __code (transparent) in the same size and length. The highlight is aligned in post from the measured step times, and says so.
Runs of the letter N are turned by 90 degrees so that the letter stands upright. The path is the measured one: every frame, not smoothed."""
import subprocess
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import cv2 as cv
import numpy as np
from PIL import Image, ImageDraw, ImageFont

import analyse_floor as A
import results_floor as F
from report_floor import source_lines
from review_floor import px

SS = 2                                         # enlargement of the 720p recording, for clean lines
LINE = (255, 178, 36)                          # RGB


def pipe(path, w, h, fps, alpha=False):
    enc = (["-c:v", "prores_ks", "-threads", "4", "-profile:v", "4444", "-pix_fmt", "yuva444p10le", "-vendor", "apl0", "-qscale:v", "11"] if alpha
           else ["-c:v", "libx264", "-threads", "4", "-crf", "16", "-preset", "medium", "-pix_fmt", "yuv420p", "-movflags", "+faststart"])
    return subprocess.Popen(["ffmpeg", "-loglevel", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgba" if alpha else "rgb24", "-s", f"{w}x{h}", "-r", f"{fps:g}", "-i", "-", *enc, str(path)], stdin=subprocess.PIPE)


class Clip:
    def __init__(self, r):
        self.r, R = r, r["R"]
        self.fps, self.upright = R.fps, r["kind"] == "N" or bool(A.CLIPS and not A.GEOM)      # turned so that the first leg points up
        self.left = bool(A.CLIPS and not A.GEOM)                                                # second batch: the car starts to the right in the recording, so it is turned to the left
        x0, y0, x1, y1 = self.roi = R.j["roi"]
        self.h0, self.w0 = y1 - y0, x1 - x0
        self.path = self.place(px(R, r["axle"] * R.sc))
        self.size = (self.h0 * SS, self.w0 * SS) if self.upright else (self.w0 * SS, self.h0 * SS)
        self.plan = self.place(px(R, r["plan"] * R.sc)) if "plan" in r else None

    def place(self, q):
        q = (np.asarray(q) - self.roi[:2] + 0.5) * SS - 0.5
        if self.left:
            return np.stack([q[:, 1], self.w0 * SS - 1 - q[:, 0]], 1)
        return np.stack([self.h0 * SS - 1 - q[:, 1], q[:, 0]], 1) if self.upright else q

    def picture(self, frame):
        x0, y0, x1, y1 = self.roi
        im = cv.resize(frame[y0:y1, x0:x1], None, fx=SS, fy=SS, interpolation=cv.INTER_LANCZOS4)
        return cv.cvtColor(cv.rotate(im, cv.ROTATE_90_COUNTERCLOCKWISE if self.left else cv.ROTATE_90_CLOCKWISE) if self.upright else im, cv.COLOR_BGR2RGB)


def stroke(shape, pts, w):
    m = np.zeros(shape, np.uint8)
    if len(pts) > 1:
        cv.polylines(m, [np.int32(np.round(pts * 16))], False, 255, w, cv.LINE_AA, 4)
    return m


def layer(c, k):
    """RGBA picture of the path up to frame k: dark edge, coloured line, white point."""
    w, h = c.size
    edge, line = stroke((h, w), c.path[:k + 1], 15), stroke((h, w), c.path[:k + 1], 9)
    p = tuple(int(v) for v in np.round(c.path[k]))
    dot, ring = np.zeros((h, w), np.uint8), np.zeros((h, w), np.uint8)
    cv.circle(ring, p, 15, 255, -1, cv.LINE_AA)
    cv.circle(dot, p, 10, 255, -1, cv.LINE_AA)
    out = np.zeros((h, w, 4), np.float32)
    for m, col, o in ((edge, (15, 20, 30), 0.55), (ring, (15, 20, 30), 0.8), (line, LINE, 1.0), (dot, (255, 255, 255), 1.0)):
        a = (m.astype(np.float32) / 255 * o)[..., None]
        out[..., :3] = out[..., :3] * (1 - a) + np.array(col, np.float32) * a
        out[..., 3:] = out[..., 3:] * (1 - a) + 255 * a
    return out                                  # premultiplied


def over(im, lay):
    return (im * (1 - lay[..., 3:] / 255) + lay[..., :3]).clip(0, 255).astype(np.uint8)


def clips(job):
    work, out, n = job
    cv.setNumThreads(2)
    r = F.build(work)["runs"][n]
    c, frames = Clip(r), A.scene.frames(work / f"st_{n}.avi")[0]
    name = f"{n}_{r['kind']}"
    v = [pipe(out / f"plate_{name}.mp4", *c.size, c.fps), pipe(out / f"overlay_{name}.mp4", *c.size, c.fps), pipe(out / f"trail_{name}.mov", *c.size, c.fps, True)]
    for k in range(len(c.path)):
        im, lay = c.picture(frames[k]), layer(c, k)
        v[0].stdin.write(im.tobytes())
        v[1].stdin.write(over(im, lay).tobytes())
        a = np.maximum(lay[..., 3:], 1e-3) / 255
        v[2].stdin.write(np.concatenate([(lay[..., :3] / a).clip(0, 255), lay[..., 3:]], 2).astype(np.uint8).tobytes())
    for x in v:
        x.stdin.close()
        x.wait()
    return n, c.size, len(c.path), [x.returncode for x in v]


# ------------------------------------------------------------------ with source code
def font(name, size):
    return ImageFont.truetype(f"C:/Windows/Fonts/{name}", size)


CODE = {"N": ("letterN()", "fn letterN() {", 7), "square": ("square()", "fn square() {", 8), "splitN": ("letterNsafe()", "fn letterNsafe() {", 9)}


def panel(r, lines, active, done, w, h, final):
    """Right side: the function of the program, the running line, the measured result of every finished step."""
    im = Image.new("RGB", (w, h), (17, 20, 26))
    d = ImageDraw.Draw(im)
    mono, small, title = font("consola.ttf", 29), font("segoeui.ttf", 21), font("seguisb.ttf", 34)
    d.text((44, 40), "Motion Language, running on the Hack CPU", font=font("segoeui.ttf", 23), fill=(150, 160, 175))
    d.text((44, 72), f"final_demo.mo · {CODE[r['kind']][0]}", font=title, fill=(240, 243, 248))
    y = 142
    src = source_lines()[r["kind"]]
    now = src[active][0] if active is not None else None
    for ln, t in lines:
        if ln == now:
            d.rectangle((28, y - 5, w - 28, y + 37), fill=(48, 60, 84))
            d.rectangle((28, y - 5, 34, y + 37), fill=LINE)
        d.text((44, y + 3), f"{ln:3d}", font=font("consola.ttf", 22), fill=(95, 105, 120))
        d.text((100, y), t, font=mono, fill=(245, 247, 250) if ln == now else (170, 180, 195))
        y += 42
    y += 22
    d.line((44, y, w - 44, y), fill=(55, 62, 75), width=2)
    y += 16
    d.text((44, y), "Measured from this video", font=small, fill=(150, 160, 175))
    y += 38
    for i, e in enumerate(r["steps"][:done]):
        a = {"F": "forward", "R": "right", "L": "left"}[e["action"]]
        res = f"{e['length']:.0f} mm" if e["action"] == "F" else f"{abs(e['change']):.1f}°"
        d.text((44, y), f"{i + 1}  {a}", font=font("segoeui.ttf", 25), fill=(225, 230, 238))
        d.text((300, y), res, font=font("seguisb.ttf", 25), fill=(225, 230, 238), anchor="ra")
        d.text((w - 44, y), f"heading {e['heading']:+.1f}°  target {e['target']:+d}°", font=small, fill=(165, 175, 190), anchor="ra")
        y += 38
    if final:
        t = f"End point off by {r['end_offset']:.0f} mm" if r["kind"] != "square" else f"Start to end: {r['gap']:.0f} mm apart"
        d.text((44, h - 122), t, font=font("seguisb.ttf", 30), fill=(255, 255, 255))
        d.text((44, h - 82), "Dashed: target shape, size = mean measured leg", font=small, fill=(165, 175, 190))
    d.text((44, h - 44), "Path and numbers: camera measurement.  Code highlight: aligned in post.", font=font("segoeui.ttf", 19), fill=(125, 135, 150))
    return np.asarray(im)


WINDOW = {"01000001-2": (0.215, 0.03), "01000010-1": (0.0, 0.0), "B2splitN-1": (0.06, 0.0)}        # left / upper edge of the part shown beside the code (keeps a slipper out of the picture)
WIDTH = {"01000001-2": 0.785, "01000010-1": 0.9, "B2splitN-1": 0.853}


def show(job):
    work, out, n = job
    cv.setNumThreads(2)
    r = F.build(work)["runs"][n]
    c, frames = Clip(r), A.scene.frames(work / f"st_{n}.avi")[0]
    t = (A.HERE.parents[2] / "programs" / "motion" / "final_demo.mo").read_text(encoding="utf-8").splitlines()
    first = t.index(CODE[r["kind"]][1])
    lines = [(i + 1, t[i]) for i in range(first, first + CODE[r["kind"]][2])]
    W, H, vw = 1920, 1080, 1160
    x0, y0 = int(WINDOW[n][0] * c.size[0]), int(WINDOW[n][1] * c.size[1])
    cw = int(WIDTH[n] * c.size[0])
    ch = min(int(cw * H / vw), c.size[1] - y0)
    dw, dh = vw, H
    cut = lambda q: cv.resize(q[y0:y0 + ch, x0:x0 + cw], (dw, dh), interpolation=cv.INTER_AREA)
    name, cache = f"showcase_{n}_{r['kind']}", {}
    v = [pipe(out / f"{name}.mp4", W, H, c.fps), pipe(out / f"{name}__plate.mp4", W, H, c.fps), pipe(out / f"{name}__trail.mov", W, H, c.fps, True), pipe(out / f"{name}__code.mov", W, H, c.fps, True)]
    starts = [e["k0"] for e in r["steps"]]

    def write(k, lay, side):
        """Finished picture and its three layers: picture, path (transparent), code panel (transparent). lay: premultiplied RGBA in the size of the recording."""
        plate = np.full((H, W, 3), (17, 20, 26), np.uint8)
        plate[:, :vw] = cut(c.picture(frames[k]))
        small = np.zeros((H, W, 4), np.float32)
        small[:, :vw] = cut(lay)
        im = over(plate, small)
        im[:, vw:] = side
        al = np.maximum(small[..., 3:], 1e-3) / 255
        code = np.zeros((H, W, 4), np.uint8)
        code[:, vw:, :3], code[:, vw:, 3] = side, 255
        for q, x in zip(v, (im, plate, np.concatenate([(small[..., :3] / al).clip(0, 255), small[..., 3:]], 2).astype(np.uint8), code)):
            q.stdin.write(x.tobytes())
        return im
    for k in range(len(c.path)):
        active = max((i for i, q in enumerate(starts) if k >= q), default=None)
        done = sum(k >= e["k1"] for e in r["steps"])
        if active == len(starts) - 1 and k >= r["steps"][-1]["k1"] + 15:
            active = None
        if (active, done) not in cache:
            cache[(active, done)] = panel(r, lines, active, done, W - vw, H, False)
        write(k, layer(c, k), cache[(active, done)])
    # still picture at the end: measured path against the target shape
    k = len(c.path) - 1
    dash = np.zeros((c.size[1], c.size[0]), np.uint8)
    for p, q in zip(c.plan, c.plan[1:]):
        m = max(2, int(np.linalg.norm(q - p) / 16))
        for i in range(0, m, 2):
            cv.line(dash, *(tuple(int(x * 16) for x in p + (q - p) * min(1, j / m)) for j in (i, i + 1)), 255, 5, cv.LINE_AA, 4)
    lay, d = layer(c, k), dash.astype(np.float32)[..., None]
    lay = lay * (1 - d / 255) + np.concatenate([d, d, d, d], 2)
    side = panel(r, lines, None, len(r["steps"]), W - vw, H, True)
    for _ in range(int(3 * c.fps)):
        im = write(k, lay, side)
    for x in v:
        x.stdin.close()
        x.wait()
    (out.parent / "charts").mkdir(exist_ok=True)
    Image.fromarray(im).save(out.parent / "charts" / f"{name}.png")
    return n, [x.returncode for x in v]


def straight(job):
    """Hold off and hold on beside each other, both from standstill, synchronised at the first movement."""
    work, out, (a, b) = job
    cv.setNumThreads(2)
    B = F.build(work)["runs"]
    parts = []
    for n, title in ((a, "Heading hold OFF"), (b, "Heading hold ON")):
        r = B[n]
        e = r["steps"][0]
        parts.append((r, Clip(r), A.scene.frames(work / f"st_{n}.avi")[0], title, e))
    W, H, w = 1920, 1080, 940
    v = pipe(out / f"compare_straight_{a}_vs_{b}.mp4", W, H, 30)
    n = max(p[4]["k1"] for p in parts) - min(p[4]["k0"] for p in parts) + 12
    pre = min(p[4]["k0"] for p in parts)
    for i in range(-pre, n + 60):
        im = np.full((H, W, 3), (17, 20, 26), np.uint8)
        pil = None
        for s, (r, c, fr, title, e) in enumerate(parts):
            k = int(np.clip(e["k0"] + i, 0, min(e["k1"] + 8, len(c.path) - 1)))
            pic = c.picture(fr[k])
            tip = c.place(px(r["R"], (r["rest"][0] + A.rot(r["base"]) @ np.array([0.0, 185.0])) * r["R"].sc))[0]      # wanted direction
            p0 = c.path[0]
            for j in range(0, 24, 2):
                cv.line(pic, *(tuple(int(v * 16) for v in p0 + (tip - p0) * q / 24) for q in (j, j + 1)), (255, 255, 255), 4, cv.LINE_AA, 4)
            pic = over(pic, layer(c, k))
            m = (p0 + tip) / 2
            u, z = int(np.clip(m[0] - 420, 0, c.size[0] - 840)), int(np.clip(m[1] - 350, 0, c.size[1] - 760))
            pic = cv.resize(pic[z:z + 760, u:u + 840], (920, 832), interpolation=cv.INTER_AREA)
            x = 20 + s * (w + 0) + (w - pic.shape[1]) // 2
            im[110:110 + pic.shape[0], x:x + pic.shape[1]] = pic
        pil = Image.fromarray(im)
        d = ImageDraw.Draw(pil)
        for s, (r, c, fr, title, e) in enumerate(parts):
            x = 20 + s * w + w // 2
            d.text((x, 34), title, font=font("seguisb.ttf", 40), fill=(245, 247, 250), anchor="ma")
            if i > e["k1"] - e["k0"]:
                d.text((x, 955), f"heading error {abs(e['error']):.1f}°    sideways {abs(e['sideways']):.0f} mm", font=font("segoeui.ttf", 32), fill=(230, 234, 240), anchor="ma")
        d.text((960, 1050), "Dashed: wanted direction. Same function, same 840 ms, one run each. Averages of all runs: see chart. Measured from the video.", font=font("segoeui.ttf", 20), fill=(130, 140, 155), anchor="ms")
        v.stdin.write(np.asarray(pil).tobytes())
    v.stdin.close()
    v.wait()
    return "straight", v.returncode


if __name__ == "__main__":
    work, out = Path(sys.argv[1]), Path(sys.argv[2]) / "video"
    out.mkdir(parents=True, exist_ok=True)
    todo = sys.argv[3:] or ["clips", "show"]
    only = [n for n in A.IDS if n in todo] or A.IDS                 # names of runs after "clips": only these
    with ProcessPoolExecutor(2) as ex:                              # every process holds a whole recording (about 1.2 GB)
        jobs = []
        if "show" in todo:
            jobs += [ex.submit(show, (work, out, n)) for n in (("B2splitN-1",) if A.CLIPS else ("01000001-2", "01000010-1"))]
        if ("show" in todo or "straight" in todo) and not A.CLIPS:
            jobs += [ex.submit(straight, (work, out, ("01001010-2", "01000010-2")))]
        if "clips" in todo:
            jobs += [ex.submit(clips, (work, out, n)) for n in only]
        for j in jobs:
            print(j.result(), flush=True)
