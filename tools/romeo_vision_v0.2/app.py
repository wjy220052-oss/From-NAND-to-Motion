"""Romeo Vision v0.2 window (tkinter). All measuring is done in vision_core.py / project.py; this file only collects clicks."""
import os
import queue
import threading
import tkinter as tk
from pathlib import Path
from tkinter import filedialog, messagebox, simpledialog, ttk

import cv2 as cv
import numpy as np
from PIL import Image, ImageTk

import project as P
import vision_core as V


BOX_TEXT = "拖出一个矩形；车是斜的就依次点车顶的 4 个角。只框车顶，不要包含地面。Esc 取消"


class App:
    def __init__(self, root, project_path=None):
        self.root, self.p, self.path = root, P.new(), None
        self.video = self.img = None
        self.frame = self.start = self.end = 0
        self.start = self.end = None
        self.box = self.box_end = None                        # polygon of the car top in frame self.start / where it is in self.end
        self.mode, self.clicks, self.scale = None, [], 1.0    # mode: None, box, ref, extra, pairs
        self.active, self.pairs, self.grab, self.corner = None, ([], []), None, None      # turn being edited, its points in the first / last frame
        self.busy, self.q = False, queue.Queue()
        root.title("Romeo Vision v0.2")
        z = self.z = max(1.0, root.winfo_fpixels("1i") / 96)       # Windows display scaling
        w, h = min(int(1360 * z), root.winfo_screenwidth() - 20), min(int(860 * z), root.winfo_screenheight() - 90)
        root.geometry(f"{w}x{h}+5+5")
        ttk.Style(root).configure("Treeview", rowheight=int(22 * z))
        self.build()
        root.protocol("WM_DELETE_WINDOW", self.quit)
        root.after(100, self.poll)
        if project_path:
            self.open_project(project_path)

    # ---------------- layout
    def build(self):
        right = ttk.Frame(self.root, padding=8)
        right.pack(side="right", fill="y")
        left = ttk.Frame(self.root)
        left.pack(side="left", fill="both", expand=True)
        self.hint = tk.StringVar(value="第 1 步：打开视频，或打开已有项目")
        top = ttk.Frame(left)
        top.pack(fill="x")
        ttk.Label(top, textvariable=self.hint, font=("Microsoft YaHei", 12), padding=6, wraplength=int(880 * self.z)).pack(side="left", fill="x", expand=True)
        self.tools = ttk.Frame(left, padding=4)               # only while picking points
        for text, cmd in (("切换首帧/末帧（Tab）", self.flip), ("完成（回车）", self.pairs_done), ("取消（Esc）", lambda: self.set_mode(None, "已取消，没有保存"))):
            ttk.Button(self.tools, text=text, command=self.guard(cmd)).pack(side="left", padx=2)
        self.canvas = tk.Canvas(left, bg="#222", highlightthickness=0, cursor="crosshair")
        self.canvas.pack(fill="both", expand=True)
        self.canvas.bind("<Configure>", lambda e: self.show())
        self.canvas.bind("<ButtonPress-1>", self.press)
        self.canvas.bind("<B1-Motion>", self.drag)
        self.canvas.bind("<ButtonRelease-1>", self.release)
        self.canvas.bind("<Motion>", self.loupe)
        self.canvas.bind("<Button-3>", lambda e: self.undo())
        bar = ttk.Frame(left, padding=4)
        bar.pack(fill="x")
        for text, d in (("−1 秒", "-s"), ("−10", -10), ("−1 帧", -1), ("+1 帧", 1), ("+10", 10), ("+1 秒", "s")):
            ttk.Button(bar, text=text, width=6, command=lambda d=d: self.step(d)).pack(side="left")
        self.slider = ttk.Scale(bar, from_=0, to=1, command=lambda v: self.goto(int(float(v)), False))
        self.slider.pack(side="left", fill="x", expand=True, padx=6)
        self.info = tk.StringVar()
        ttk.Label(bar, textvariable=self.info, width=24).pack(side="left")
        for key, d in (("<Left>", -1), ("<Right>", 1), ("<Prior>", "-s"), ("<Next>", "s")):
            self.root.bind(key, lambda e, d=d: self.step(d))
        self.root.bind("<Escape>", lambda e: self.set_mode(None))
        self.root.bind("<Tab>", lambda e: (self.guard(self.flip)(), "break")[1])
        self.root.bind("<Return>", lambda e: self.guard(self.pairs_done)() if self.mode == "pairs" else None)

        def group(title, *buttons):
            f = ttk.LabelFrame(right, text=title, padding=5)
            f.pack(fill="x", pady=3)
            for i, (text, cmd) in enumerate(buttons):
                ttk.Button(f, text=text, command=self.guard(cmd)).grid(row=i // 2, column=i % 2, sticky="ew", padx=2, pady=2)
            f.columnconfigure((0, 1), weight=1)
        group("1  文件", ("打开视频…", self.ask_video), ("打开项目…", self.ask_project), ("保存项目", self.save), ("另存为…", lambda: self.save(True)))
        group("2  地面标定（可选，强烈建议）", ("点矩形的 4 个角…", self.ref_rect), ("补充参考点…", self.ref_extra), ("清除标定", self.ref_clear))
        self.cal = tk.StringVar(value="未标定：只能得到图像角度")
        self.cal_label = ttk.Label(right, textvariable=self.cal, wraplength=int(400 * self.z), foreground="#a33")
        self.cal_label.pack(fill="x")
        group("3  选取转向", ("设为起始帧", self.set_start), ("设为结束帧", self.set_end), ("框选车顶", self.pick_box), ("添加这一次转向…", self.add_one),
              ("自动分出多次转向…", self.auto_split), ("整段轨迹（N／正方形）…", self.whole_run))
        cols = ("id", "frames", "target", "imu", "man", "res")
        self.tree = ttk.Treeview(right, columns=cols, show="headings", height=8)
        for c, text, w in zip(cols, ("编号", "帧", "目标°", "IMU°", "手动", "结果"), (80, 86, 58, 58, 40, 104)):
            self.tree.heading(c, text=text)
            self.tree.column(c, width=int(w * self.z), anchor="center")
        self.tree.pack(fill="both", expand=True, pady=4)
        self.tree.bind("<Double-1>", lambda e: self.guard(self.edit)())
        self.tree.bind("<<TreeviewSelect>>", lambda e: self.guard(self.jump)())
        group("4  数据（双击一行可修改）", ("修改选中…", self.edit), ("删除选中", self.delete), ("重新框选这一段", self.rebox), ("手动选对应点", self.pick_pairs),
              ("看首帧/末帧（Tab）", self.flip), ("导入目标/IMU CSV…", self.ask_csv))
        ttk.Button(right, text="5  开始分析并打开报告", command=self.guard(self.run)).pack(fill="x", ipady=6, pady=4)
        self.G = int(130 * self.z)
        row = ttk.Frame(right)
        row.pack()
        self.glass, self.model = (tk.Canvas(row, width=self.G, height=self.G, bg="#222", highlightthickness=0) for _ in range(2))
        self.glass.pack(side="left", padx=3)
        self.model.pack(side="left", padx=3)                  # the point of the first frame that has to be found in the last frame
        self.model_text = tk.StringVar()
        ttk.Label(right, textvariable=self.model_text, foreground="#666").pack()

    def guard(self, f):
        def g(*a):
            if self.busy:
                self.hint.set("正在计算，请稍候…")
                return
            try:
                f(*a)
            except (V.VisionError, OSError, ValueError, cv.error) as e:
                messagebox.showerror("Romeo Vision", str(e), parent=self.root)
        return g

    # ---------------- files
    def ask_video(self):
        f = filedialog.askopenfilename(parent=self.root, filetypes=[("视频", "*.mp4 *.mov *.avi *.mkv *.m4v"), ("全部", "*.*")])
        if f:
            self.open_video(f)

    def open_video(self, f):
        v = V.Video(f)
        if self.video:
            self.video.close()
        self.video, self.start, self.end, self.box, self.box_end = v, None, None, None, None
        self.slider.configure(to=v.n - 1)
        self.set_mode(None)
        self.goto(0)
        self.show_cal()
        self.hint.set("第 2 步：标定地面。没有参考矩形可跳过。第 3 步：找到车静止、手已离开的一帧，点“设为起始帧”")

    def ask_project(self):
        f = filedialog.askopenfilename(parent=self.root, filetypes=[("Romeo Vision 项目", "*.json")])
        if f:
            self.open_project(f)

    def open_project(self, f):
        self.p, self.path = P.load(f), Path(f)
        self.fill()
        if self.p["trials"]:
            self.open_video(self.p["trials"][0]["video"])

    def save(self, other=False):
        if other or not self.path:
            f = filedialog.asksaveasfilename(parent=self.root, defaultextension=".json", filetypes=[("Romeo Vision 项目", "*.json")])
            if not f:
                return False
            self.path = Path(f)
        P.save(self.p, self.path)
        self.hint.set(f"已保存：{self.path}")
        return True

    # ---------------- picture
    def step(self, d):
        if self.video and not self.busy:
            d = {"s": round(self.video.fps), "-s": -round(self.video.fps)}.get(d, d)
            self.goto(self.frame + d)

    def goto(self, i, move=True, force=False):
        if not self.video or self.busy:
            return
        if self.mode in ("pairs", "box") and not force and i != self.frame:
            if not move:
                self.slider.set(self.frame)
            self.hint.set("正在选取，不能换到其他帧。" + ("按 Tab 在首帧和末帧之间切换，" if self.mode == "pairs" else "") + "按 Esc 取消")
            return
        i = min(max(0, i), self.video.n - 1)
        if self.img is not None and i == self.frame and not move:
            return
        try:
            self.img = self.video.read(i)
        except V.VisionError as e:
            self.hint.set(str(e))
            return
        self.frame = i
        if move:
            self.slider.set(i)
        self.info.set(f"帧 {i} / {self.video.n - 1}   {i / self.video.fps:.2f} s")
        self.show()

    def show(self):
        c = self.canvas
        c.delete("all")
        if self.img is None:
            return
        h, w = self.img.shape[:2]
        self.scale = min(max(50, c.winfo_width()) / w, max(50, c.winfo_height()) / h)
        rgb = cv.cvtColor(cv.resize(self.img, (int(w * self.scale), int(h * self.scale)), interpolation=cv.INTER_AREA), cv.COLOR_BGR2RGB)
        self.photo = ImageTk.PhotoImage(Image.fromarray(rgb))
        c.create_image(0, 0, image=self.photo, anchor="nw")
        s = self.scale

        def marks(pts, color):
            for i, (x, y) in enumerate(pts, 1):
                x, y = x * s, y * s
                c.create_line(x - 8, y, x + 8, y, fill=color)
                c.create_line(x, y - 8, x, y + 8, fill=color)
                c.create_text(x + 11, y - 9, text=str(i), fill=color, font=("Arial", 12, "bold"))
        if self.video:
            ref = (self.p["videos"].get(self.video.path) or {}).get("ref") or []
            if self.mode is None:
                marks([r[:2] for r in ref], "#ffb000")
        for box, at, dash in ((self.box, self.start, None), (self.box_end, self.end, (6, 4))):
            if box is not None and self.frame == at:
                c.create_polygon(*[v * s for p in box for v in p], outline="#30e060", fill="", width=2, dash=dash)
        marks(self.pairs[self.side()] if self.mode == "pairs" else self.clicks, "#00d0ff")       # each frame shows only its own points

    def loupe(self, e):
        if self.img is None:
            return
        x, y = e.x / self.scale, e.y / self.scale
        h, w = self.img.shape[:2]
        if not (0 <= x < w and 0 <= y < h):
            return
        self.gphoto = self.zoom(self.glass, self.img, (x, y), 32)

    def zoom(self, canvas, img, at, size, turn=0.0):
        """Enlarged surroundings of a point with a cross, optionally turned."""
        g = self.G
        M = cv.getRotationMatrix2D((float(at[0]), float(at[1])), turn, g / size)
        M[:, 2] += g / 2 - np.array(at)
        big = cv.cvtColor(cv.warpAffine(img, M, (g, g), flags=cv.INTER_NEAREST if not turn else cv.INTER_LINEAR), cv.COLOR_BGR2RGB)
        photo = ImageTk.PhotoImage(Image.fromarray(big))
        canvas.delete("all")
        canvas.create_image(0, 0, image=photo, anchor="nw")
        canvas.create_line(g / 2, 0, g / 2, g, fill="#00d0ff")
        canvas.create_line(0, g / 2, g, g / 2, fill="#00d0ff")
        return photo

    # ---------------- clicking
    def set_mode(self, m, text=None):
        if self.mode == "box" and m is None and self.active is not None:
            self.box = self.active["poly"]                    # cancelled: the stored box is unchanged
            self.active = None
        self.mode, self.clicks, self.corner, self.grab = m, [], None, None
        if m == "pairs":
            self.tools.pack(fill="x", before=self.canvas)
        else:
            self.tools.pack_forget()
            self.model.delete("all")
            self.model_text.set("")
        if text:
            self.hint.set(text)
        self.show()

    def pos(self, e):
        h, w = self.img.shape[:2]
        return min(max(e.x / self.scale, 0), w - 1), min(max(e.y / self.scale, 0), h - 1)

    def press(self, e):
        if self.img is None or self.busy or self.mode is None:
            return
        if self.mode == "box":
            self.corner = self.pos(e)
            return
        if self.mode == "pairs":                              # take hold of a point that is already there, otherwise set the next one
            pts, q = self.pairs[self.side()], np.array(self.pos(e))
            d = [np.linalg.norm(q - p) * self.scale for p in pts]
            if d and min(d) < 9 * self.z:
                self.grab = int(np.argmin(d))
            else:
                pts.append(tuple(q))
                self.grab = len(pts) - 1
            self.show()
            return
        self.clicks.append(self.pos(e))
        self.show()
        self.guard(self.clicked)()

    def drag(self, e):
        self.loupe(e)
        if self.mode == "pairs" and self.grab is not None:
            self.pairs[self.side()][self.grab] = self.pos(e)
            self.show()
        elif self.mode == "box" and self.corner and not self.clicks:
            (x0, y0), (x1, y1) = self.corner, self.pos(e)
            if max(abs(x1 - x0), abs(y1 - y0)) * self.scale > 8:
                self.box = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
                self.show()

    def release(self, e):
        if self.mode == "pairs":
            self.grab = None
            self.ask_next()
        elif self.mode == "box" and self.corner:
            (x0, y0), (x1, y1) = self.corner, self.pos(e)
            self.corner = None
            if max(abs(x1 - x0), abs(y1 - y0)) * self.scale > 8 and not self.clicks:
                self.guard(self.box_done)([(x0, y0), (x1, y0), (x1, y1), (x0, y1)])
                return
            self.box = None                                   # a click: corner of a box in any direction
            self.clicks.append((x0, y0))
            self.show()
            if len(self.clicks) == 4:
                self.guard(self.box_done)([tuple(map(float, q)) for q in cv.convexHull(np.float32(self.clicks))[:, 0]])

    def box_done(self, poly):
        t = self.active
        if len(poly) < 3 or cv.contourArea(np.float32(poly)) < 400:
            self.set_mode(None)
            raise V.VisionError("车顶框太小或四个角连成一线，没有保存，请重新框选")
        self.box, self.active = [tuple(q) for q in poly], None
        if t is None:
            self.set_mode(None, "框好了（框内只能有车顶，不要包含地面和晃动的线）。单次转向：再设结束帧。一段视频多次转向：点“自动分出多次转向”")
            return
        t["poly"] = [list(q) for q in self.box]
        t.pop("poly_end", None)
        t.pop("result", None)
        self.box_end = None
        self.set_mode(None)
        self.fill(t["id"])
        self.root.update_idletasks()
        self.root.after(200, lambda: self.hint.set(f"{t['id']} 已单独更新车顶框，其他各段不变。重新分析后生效"))

    def undo(self):
        pts = self.pairs[self.side()] if self.mode == "pairs" else self.clicks
        if pts and self.mode in ("ref", "pairs", "box"):
            pts.pop()
            self.show()
            if self.mode == "pairs":
                self.ask_next()

    def clicked(self):
        if self.mode == "ref" and len(self.clicks) == 4:
            w, h = self.size
            ref = [(x, y, X, Y) for (x, y), (X, Y) in zip(self.clicks, ((0, 0), (w, 0), (w, h), (0, h)))]
            self.p["videos"].setdefault(self.video.path, {})["ref"] = ref
            self.set_mode(None, "已记录 4 个角。结果见右侧；地面上还有其他已知点时，可以补充参考点来检验")
            self.show_cal()
        elif self.mode == "extra":
            s = simpledialog.askstring("补充参考点", "这个点的坐标（mm），以第 1 个角为原点，1→2 为 X，1→4 为 Y。\n格式：X,Y", parent=self.root)
            pt = self.clicks[0]
            self.set_mode(None)
            if s:
                X, Y = (float(v) for v in s.replace("，", ",").split(","))
                self.p["videos"][self.video.path]["ref"].append((*pt, X, Y))
                self.show_cal()

    # ---------------- calibration
    def need_video(self):
        if not self.video:
            raise V.VisionError("请先打开视频")

    def ref_rect(self, size=None):
        self.need_video()
        if size is None:
            s = simpledialog.askstring("地面参考矩形", "平放在地面上的矩形尺寸（mm）：第 1→2 角的边长, 第 2→3 角的边长\nA4 纸横放为 297,210", initialvalue="297,210", parent=self.root)
            if not s:
                return
            size = [float(v) for v in s.replace("，", ",").replace("x", ",").split(",")]
        if len(size) != 2 or min(size) <= 0:
            raise V.VisionError("请输入两个正数，例如 297,210")
        self.size = size
        self.set_mode("ref", f"依次点矩形的 4 个角，从任意角开始，按画面中的逆时针方向。第 1→2 边长 {size[0]:g} mm。右键撤销，Esc 取消")

    def ref_extra(self):
        self.need_video()
        if len((self.p["videos"].get(self.video.path) or {}).get("ref") or []) < 4:
            raise V.VisionError("请先点矩形的 4 个角")
        self.set_mode("extra", "点一个地面上的已知点")

    def ref_clear(self):
        self.need_video()
        self.p["videos"].pop(self.video.path, None)
        self.show_cal()

    def show_cal(self):
        h, w = self.img.shape[:2]
        c = P.calibration(self.p, self.video.path, (w, h))
        self.cal.set((f"{c['note']}；推算相机倾斜 {c['tilt']:.0f}°" + "".join("\n" + x for x in c["warnings"])) if c["ok"] else c["note"] + "\n→ 只能得到图像角度")
        self.cal_label.configure(foreground="#a33" if not c["ok"] or c["warnings"] else "#2a6a2a")
        self.show()
        return c

    # ---------------- trials
    def set_start(self):
        self.need_video()
        self.set_mode(None)
        self.start, self.end, self.box, self.box_end = self.frame, None, None, None
        self.pick_box()

    def pick_box(self):
        self.need_video()
        if self.start is None:
            raise V.VisionError("请先设起始帧")
        self.set_mode(None)
        self.goto(self.start)
        self.set_mode("box", f"起始帧 {self.start}。{BOX_TEXT}")

    def rebox(self):
        t = self.selected()
        self.set_mode(None)
        self.jump(t["start"])
        self.set_mode("box", f"{t['id']} 的首帧 {t['start']}：只为这一段重新框选。{BOX_TEXT}")
        self.active = t

    def set_end(self):
        self.need_video()
        if self.start is None or self.frame <= self.start:
            raise V.VisionError("结束帧必须在起始帧之后")
        self.end = self.frame
        self.hint.set(f"起始帧 {self.start}，结束帧 {self.end}。点“添加这一次转向”，或“自动分出多次转向”")

    def ready(self):
        self.need_video()
        if self.start is None or self.box is None:
            raise V.VisionError("请先设起始帧并框选车顶")
        if self.end is None:
            raise V.VisionError("请先设结束帧（车已停稳，手还没有伸入）")

    def add_one(self):
        self.ready()
        d = self.dialog(dict(id=f"T{len(self.p['trials']) + 1:02d}", target="", imu=""))
        if d:
            P.add_trial(self.p, d["id"], self.video.path, self.start, self.end, self.box, d["target"], d["imu"])
            self.fill(d["id"])

    def auto_split(self, targets=None, prefix=None):
        self.ready()
        if targets is None:
            targets = simpledialog.askstring("自动分段", "这一段里依次转了多少度？左转为正，右转为负。\n不知道可以留空。", initialvalue="90,-90,45,-45", parent=self.root)
            if targets is None:
                return
            prefix = simpledialog.askstring("自动分段", "这次运行的编号，例如 R1（自动得到 R1-1、R1-2…）", initialvalue=f"R{len({t['id'].split('-')[0] for t in self.p['trials']}) + 1}",
                                            parent=self.root)
        if not prefix:
            return
        tg = [float(x) for x in targets.replace("，", ",").split(",") if x.strip()]
        args = (self.video.path, self.start, self.end, self.box, tg, prefix)

        def done(res):
            trials, msg, _ = res
            for t in trials:
                P.add_trial(self.p, t["id"], args[0], t["start"], t["end"], t["poly"], t["target"])["poly_end"] = t["poly_end"]
            self.fill()
            self.hint.set(f"分出 {len(trials)} 次转向，请逐行点选，核对结束帧。" + "；".join(msg))
            if msg:
                messagebox.showwarning("自动分段", "\n".join(msg), parent=self.root)
        self.work("正在追踪并分段…", lambda say: P.split_run(*args), done)

    def whole_run(self, shape=None, heights=None, headings=None, show=True):
        """Path of a complete run between the start and the end frame."""
        self.ready()
        if shape is None:
            a = simpledialog.askstring("整段轨迹", "这一段走的是什么？\nN = 字母 N，Q = 正方形，S = 单段直行，其他 = 只画轨迹", initialvalue="N", parent=self.root)
            if a is None:
                return
            shape = {"N": "N", "Q": "square", "S": "leg"}.get(a.strip().upper(), "none")
            h = simpledialog.askstring("整段轨迹", "车顶高度, 相机高度（mm，都从地面量起），用来修正长度。\n例如 120,1500；不知道就留空。", parent=self.root)
            o = simpledialog.askstring("整段轨迹", "OLED 结果页上每一步的实际航向（> 后面的数），用逗号分开。\n例如 +0.6,-134.7,-135.2,+0.8,+0.3；可以留空。", parent=self.root)
            heights, headings = ([float(x) for x in (z or "").replace("，", ",").split(",") if x.strip()] or None for z in (h, o))
        if heights and len(heights) != 2:
            raise V.VisionError("高度要填两个数：车顶, 相机")
        if self.path is None and not self.save():
            return
        import runpath
        args = (self.p, self.video.path, self.start, self.end, self.box, shape, self.path.parent, heights, headings)

        def done(res):
            self.last, r = res
            self.hint.set(f"轨迹完成：{self.last}" + (f"；提示 {len(r['warnings'])} 条，见报告" if r["warnings"] else ""))
            if show:
                os.startfile(self.last / "report.html")
        self.work("正在分析整段轨迹…", lambda say: runpath.analyse(*args, say=say), done)

    def fill(self, select=None):
        self.tree.delete(*self.tree.get_children())
        f = lambda v: "" if v is None else f"{v:g}"
        for t in self.p["trials"]:
            self.tree.insert("", "end", iid=t["id"], values=(t["id"], f"{t['start']}–{t['end']}", f(t["target"]), f(t["imu"]), len(t["manual"]) or "", t.get("result", "")))
        if select:
            self.tree.selection_set(select)

    def selected(self):
        s = self.tree.selection()
        if not s:
            raise V.VisionError("请先在表格中选一行")
        return next(t for t in self.p["trials"] if t["id"] == s[0])

    def jump(self, frame=None):
        if self.tree.selection() and self.mode is None:
            t = self.selected()
            if self.video is None or self.video.path != t["video"]:
                self.open_video(t["video"])
            self.start, self.end, self.box, self.box_end = t["start"], t["end"], t["poly"], t.get("poly_end")
            self.goto(t["end"] if frame is None else frame)
            if self.frame == self.end:
                self.hint.set(f"{t['id']} 的末帧 {t['end']}：车应当已停稳，且没有被手挡住。虚线框是程序推算的车顶位置。按 Tab 看首帧")
            else:
                self.hint.set(f"{t['id']} 的首帧 {t['start']}：绿框应当正好框住车顶。不对就点“重新框选这一段”")

    def flip(self):
        """First <-> last frame of the selected turn."""
        if self.mode == "pairs":
            self.goto(self.active["end"] if self.frame == self.active["start"] else self.active["start"], force=True)
            self.ask_next()
        elif self.mode is None:
            t = self.selected()
            self.jump(t["start"] if self.frame == t["end"] else t["end"])

    def edit(self):
        t = self.selected()
        d = self.dialog(dict(id=t["id"], target=t["target"], imu=t["imu"], start=t["start"], end=t["end"]))
        if d:
            if d["id"] != t["id"] and (not d["id"] or d["id"] in [x["id"] for x in self.p["trials"]]):
                raise V.VisionError("编号为空或重复")
            s, e = int(d["start"]), int(d["end"])
            if not 0 <= s < e < V.Video(t["video"]).n:
                raise V.VisionError("起止帧无效")
            moved = s != t["start"]
            if moved or e != t["end"]:
                t["manual"] = []                              # clicked in the old frames
                t.pop("poly_end", None)
            t.update(id=d["id"], target=d["target"], imu=d["imu"], start=s, end=e)
            t.pop("result", None)
            self.fill(t["id"])
            if moved:                                         # the box belongs to the old first frame
                self.root.update_idletasks()
                self.root.after(200, self.guard(self.rebox))

    def dialog(self, init):
        names = dict(id="编号", target="目标角度（左正右负）", imu="IMU 最终角度（可空）", start="起始帧", end="结束帧")
        w, out = tk.Toplevel(self.root), {}
        w.title("转向数据")
        w.transient(self.root)
        entries = {}
        for i, (k, v) in enumerate(init.items()):
            ttk.Label(w, text=names[k], padding=6).grid(row=i, column=0, sticky="e")
            entries[k] = ttk.Entry(w, width=18)
            entries[k].insert(0, "" if v is None else str(v))
            entries[k].grid(row=i, column=1, padx=8)

        def ok(*_):
            try:
                r = {k: e.get().strip() if k == "id" else P.number(e.get()) for k, e in entries.items()}
            except ValueError:
                messagebox.showerror("转向数据", "角度和帧号必须是数字", parent=w)
                return
            out.update(r)
            w.destroy()
        ttk.Button(w, text="确定", command=ok).grid(row=9, column=0, columnspan=2, pady=8)
        w.bind("<Return>", ok)
        w.grab_set()
        entries["target" if "start" not in init else "imu"].focus_set()
        self.root.wait_window(w)
        return out

    def delete(self):
        t = self.selected()
        if messagebox.askyesno("删除", f"从项目中删除 {t['id']}？视频文件不受影响。", parent=self.root):
            self.p["trials"].remove(t)
            self.fill()

    def ask_csv(self):
        f = filedialog.askopenfilename(parent=self.root, filetypes=[("CSV", "*.csv")])
        if f:
            n, missing = P.import_angles(self.p, f)
            self.fill()
            messagebox.showinfo("导入", f"已更新 {n} 次试验。" + (f"\nCSV 中有 {len(missing)} 个编号不在项目里：" + "，".join(missing[:10]) if missing else ""), parent=self.root)

    # ---------------- manual pairs
    def side(self):
        return 0 if self.frame == self.active["start"] else 1

    def pick_pairs(self):
        t = self.selected()
        self.set_mode(None)
        self.jump(t["start"])
        self.active = t
        self.pairs = ([tuple(q[:2]) for q in t["manual"]], [tuple(q[2:]) for q in t["manual"]])
        self.first_img = self.img
        self.set_mode("pairs")
        self.ask_next()

    def ask_next(self):
        """Say what to click next; in the last frame show the wanted point as it looked in the first frame."""
        a, b = self.pairs
        self.model.delete("all")
        self.model_text.set("")
        if self.side() == 0:
            self.hint.set(f"首帧：点车顶上清楚、容易辨认的点，至少 2 个，建议 4 个，尽量分散（已有 {len(a)} 个）。可拖动修正，右键删除最后一个。点完按 Tab 到末帧")
        elif len(b) < len(a):
            k, turn = len(b), self.active["target"] or 0.0
            self.mphoto = self.zoom(self.model, self.first_img, a[k], 64, turn)
            self.model_text.set(f"右图：首帧第 {k + 1} 点" + ("（已按目标角度转好）" if turn else ""))
            self.hint.set(f"末帧：找到首帧第 {k + 1} 点的同一个物理位置（见右下角小图），点它。车转了，点的位置也会跟着转，不是屏幕上的老位置")
        else:
            self.hint.set("末帧：点数够了。可拖动修正，按 Tab 对照首帧，按回车完成" if len(a) == len(b) else f"末帧多了 {len(b) - len(a)} 个点，按右键删除")

    def pairs_done(self):
        if self.mode != "pairs":
            return
        t, (a, b) = self.active, self.pairs
        if not a and not b:
            t["manual"], self.active = [], None
            t.pop("result", None)
            self.set_mode(None, f"{t['id']} 的手动点已清除")
            self.fill(t["id"])
            return
        if len(a) != len(b) or len(a) < 2:
            raise V.VisionError(f"首帧 {len(a)} 个点，末帧 {len(b)} 个点：两帧的点数必须相同，至少 2 个")
        m = [[*map(float, p), *map(float, q)] for p, q in zip(a, b)]
        h, w = self.img.shape[:2]
        cal = P.calibration(self.p, t["video"], (w, h))
        r = V.manual(m, V.Plane(cal["H"] if cal["ok"] else None))
        if "error" in r:
            raise V.VisionError(r["error"] + "\n\n两帧中同一编号必须是车上的同一个点。请按 Tab 对照，拖动修正。")
        if t["target"] and abs(V.wrap(r["angle"] - t["target"])) > 15 and not messagebox.askyesno(
                "核对手动点", f"手动点算得 {r['angle']:+.1f}°，目标是 {t['target']:+g}°。\n\n常见原因：末帧点的是相同的屏幕位置，或方形芯片的角认错了，不是同一个物理点。\n\n仍然保存？",
                default="no", parent=self.root):
            return
        t["manual"] = m
        t.pop("result", None)
        self.set_mode(None)
        self.active = None
        self.fill(t["id"])
        self.root.update_idletasks()
        self.root.after(200, lambda: self.hint.set(f"{t['id']} 的 {len(m)} 对手动点已保存：{r['angle']:+.1f}°，残差 {r['rms']:.1f} 像素"))

    # ---------------- analysis
    def run(self, folder=None, show=True):
        if not self.p["trials"]:
            raise V.VisionError("还没有添加转向")
        if not self.path and folder is None and not self.save():
            return
        if self.path:
            P.save(self.p, self.path)
        root = folder or self.path.parent

        def done(res):
            out, rows = res
            for t, r in zip(self.p["trials"], rows):
                t["result"] = f"{r['status']} {r['vision_deg']:+.1f}" if r["vision_deg"] is not None else r["status"]
                if r.get("_poly_end"):
                    t["poly_end"] = r["_poly_end"]
            self.fill()
            bad = [r["trial_id"] for r in rows if r["status"] != "OK"]
            self.last = out
            self.hint.set(f"完成：{out}" + (f"；需要查看：{'，'.join(bad)}" if bad else ""))
            if show:
                os.startfile(out / "report.html")
        self.work("正在分析…", lambda say: P.analyse(self.p, root, say), done)

    def work(self, text, job, done):
        self.busy = True
        self.hint.set(text)

        def go():
            try:
                self.q.put(("done", done, job(lambda s: self.q.put(("say", s, None)))))
            except Exception as e:                            # shown to the user, nothing is hidden
                self.q.put(("error", f"{type(e).__name__}: {e}" if not isinstance(e, V.VisionError) else str(e), None))
        threading.Thread(target=go, daemon=True).start()

    def poll(self):
        try:
            while True:
                kind, a, b = self.q.get_nowait()
                if kind == "say":
                    self.hint.set("正在分析  " + a)
                else:
                    self.busy = False
                    if kind == "done":
                        self.guard(a)(b)
                    else:
                        self.hint.set("失败：" + a)
                        messagebox.showerror("Romeo Vision", a, parent=self.root)
        except queue.Empty:
            pass
        self.root.after(100, self.poll)

    def quit(self):
        if self.p["trials"]:
            a = messagebox.askyesnocancel("退出", "保存项目后退出？", parent=self.root)
            if a is None or (a and not self.save()):
                return
        self.root.destroy()


def main(project=None):
    try:
        from ctypes import windll
        windll.shcore.SetProcessDpiAwareness(1)
    except (ImportError, AttributeError, OSError):
        pass
    root = tk.Tk()
    App(root, project)
    root.mainloop()
