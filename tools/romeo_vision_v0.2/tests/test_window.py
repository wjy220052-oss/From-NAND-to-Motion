#!/usr/bin/env python3
"""Drives the real window with synthetic clicks (it appears on the screen for some seconds). Boxes and manual points of single turns."""
import copy
import sys
import tempfile
import time
import tkinter as tk
from pathlib import Path
from tkinter import messagebox
from types import SimpleNamespace as E

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent)]
import numpy as np  # noqa: E402

import app  # noqa: E402
import project as P  # noqa: E402
import synth  # noqa: E402
import vision_core as V  # noqa: E402

errors, questions, fails = [], [], 0
messagebox.showerror = lambda *a, **k: errors.append(a[1])
messagebox.askyesno = lambda *a, **k: (questions.append(a[1]), False)[1]


def check(name, ok):
    global fails
    print(("PASS " if ok else "FAIL ") + name, flush=True)
    fails += not ok


def main():
    with tempfile.TemporaryDirectory(prefix="romeo_window_", ignore_cleanup_errors=True) as folder:
        d = synth.make(Path(folder) / "e.mp4", [-90, 90, -90, 90], at=(-600.0, 40.0), heading=90.0, shift=(0.0, 0.0), fps=30)
        root = tk.Tk()
        a = app.App(root)

        def pump(s=0.3):
            t = time.time()
            while time.time() - t < s or a.busy:
                root.update()
                time.sleep(0.01)

        def ev(q):
            return E(x=q[0] * a.scale, y=q[1] * a.scale)

        def click(q):
            a.press(ev(q))
            a.release(ev(q))
            pump(0.03)
        pump()
        a.open_video(d["path"])
        a.goto(3)
        a.set_start()
        [click(q) for q in d["turns"][0]["poly"]]
        a.goto(a.video.n - 3)
        a.set_end()
        a.auto_split("-90,90,-90,90", "R1")
        pump()
        T = a.p["trials"]
        check("四角点选车顶，自动分出 4 段", len(T) == 4 and T[1]["target"] == 90 and not errors)
        old = copy.deepcopy(T)
        a.tree.selection_set("R1-2")
        pump()
        a.flip()
        check("Tab：末帧 → 首帧，框显示在车上", a.frame == T[1]["start"] and a.box == T[1]["poly"])
        a.rebox()
        a.press(ev((100, 100)))
        a.drag(ev((200, 200)))
        a.set_mode(None)
        check("取消重新框选：什么都没变", T == old and a.box == old[1]["poly"])
        a.rebox()
        a.press(ev((5, 270)))
        a.drag(ev((90, 370)))
        a.release(ev((90, 370)))
        pump()
        check("重新框选只改变这一段", np.allclose(T[1]["poly"], [[5, 270], [90, 270], [90, 370], [5, 370]], atol=2) and all(T[i] == old[i] for i in (0, 2, 3)))
        T[1]["poly"] = old[1]["poly"]
        F = [(15, 308), (78, 309), (72, 329), (24, 327)]                # still inside the picture after the turn
        v = V.Video(d["path"])
        M = np.array(V.measure(v, T[1]["start"], T[1]["end"], T[1]["poly"], target=90)["pose"])
        v.close()
        a.pick_pairs()
        [click(q) for q in F]
        a.flip()
        check("末帧不显示首帧的点，点数独立", a.frame == T[1]["end"] and len(a.pairs[1]) == 0 and len(a.pairs[0]) == 4)
        a.goto(0)
        check("选点时不能误换到其他帧", a.frame == T[1]["end"])
        [click(q) for q in F]
        a.pairs_done()
        check("末帧点了相同屏幕位置：提醒并且不保存", len(questions) == 1 and not T[1]["manual"] and a.mode == "pairs")
        while a.pairs[1]:
            a.undo()
        W = [M[:, :2] @ q + M[:, 2] for q in F]
        [click(q) for q in W[:3]]
        a.guard(a.pairs_done)()
        check("两帧点数不同：说明原因，不保存", len(errors) == 1 and not T[1]["manual"])
        click(W[3] + 30)
        a.press(ev(W[3] + 30))
        a.drag(ev(W[3]))
        a.release(ev(W[3]))
        a.pairs_done()
        pump()
        r = V.manual(T[1]["manual"], V.Plane())
        check(f"同一物理点，拖动修正后保存（{r['angle']:+.1f}°），其他段不受影响", abs(r["angle"] - 90) < 1 and all(not T[i]["manual"] for i in (0, 2, 3)))
        keep = T[1]["manual"]
        a.pick_pairs()
        [a.undo() for _ in range(4)]
        a.flip()
        [a.undo() for _ in range(4)]
        a.pairs_done()
        check("两帧都删空后完成：清除手动点", T[1]["manual"] == [] and a.mode is None)
        T[1]["manual"] = keep
        pump()
        a.run(Path(folder), show=False)
        pump()
        check("重新分析后 4 段都有角度", all(t.get("result", "FAIL")[:2] in ("OK", "WA") for t in T))
        P.save(a.p, Path(folder) / "p.json")
        a.path = Path(folder) / "p.json"
        a.goto(3)
        a.set_start()
        [click(q) for q in d["turns"][0]["poly"]]
        a.goto(a.video.n - 3)
        a.set_end()
        n = len(errors)
        a.whole_run("none", [60.0, 1500.0], [-90.0, 0.0], show=False)
        pump()
        check("整段轨迹：从窗口完成，结果文件齐全", len(errors) == n and {"path.csv", "steps.csv", "path.png", "overlay.mp4", "trail_black.mp4", "final.jpg", "report.html"}
              <= {q.name for q in a.last.iterdir()})
        a.p["trials"] = []
        a.video.close()
        root.destroy()
    print("RESULT:", "ALL PASS" if not fails else f"{fails} FAILURES")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    sys.exit(main())
