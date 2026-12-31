#!/usr/bin/env python3
"""Romeo Vision v0.2 - one entry for everything.
  romeo_vision.py                                window (same as double-clicking start.bat)
  romeo_vision.py analyse project.json           analyse a saved project without the window
  romeo_vision.py card [folder]                  printable car card and floor sheet
  romeo_vision.py test                           algorithm tests with synthetic videos (2-3 minutes)
  romeo_vision.py imu archive|analyze|compare    IMU log tools of v0.1, unchanged ('recycle' erases board memory and is not offered here)"""
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))


def card(folder):
    """Asymmetric high-contrast card for the car top (A5 landscape) with two crosses exactly 160 mm apart, as PNG at 300 dpi."""
    import numpy as np
    from PIL import Image, ImageDraw
    rng = np.random.default_rng(20261226)
    k = 300 / 25.4
    img = Image.new("RGB", (round(210 * k), round(148 * k)), "white")
    d = ImageDraw.Draw(img)
    for _ in range(70):
        x, y, w, h = rng.uniform(12, 180), rng.uniform(20, 112), rng.uniform(5, 20), rng.uniform(5, 16)
        g = int(rng.choice([0, 0, 60, 130]))
        (d.rectangle if rng.random() < 0.6 else d.ellipse)([x * k, y * k, (x + w) * k, (y + h) * k], fill=(g, g, g))
    d.polygon([(105 * k, 4 * k), (98 * k, 16 * k), (112 * k, 16 * k)], fill="black")
    for x in (25, 185):
        d.ellipse([(x - 6) * k, (140 - 6) * k, (x + 6) * k, (140 + 6) * k], fill="white")
        d.line([(x - 6) * k, 140 * k, (x + 6) * k, 140 * k], fill="black", width=5)
        d.line([x * k, 134 * k, x * k, 146 * k], fill="black", width=5)
    path = Path(folder) / "car_card_A5.png"
    if path.exists():
        raise SystemExit(f"已存在，不覆盖：{path}")
    Path(folder).mkdir(parents=True, exist_ok=True)
    img.save(path, dpi=(300, 300))
    print("已生成", path, "\n按 100% 比例打印，裁到车顶大小，用双面胶平整贴牢。地面参考直接用一张平放的 A4 纸（297 x 210 mm）。")


def main(a):
    if not a or a[0].endswith(".json"):
        import app
        return app.main(a[0] if a else None)
    if a[0] in ("analyse", "analyze") and len(a) >= 2:
        import project
        out, rows = project.analyse(project.load(a[1]), Path(a[1]).resolve().parent, print)
        for r in rows:
            print(r["trial_id"], r["status"], r["vision_deg"], "物理角度" if r["angle_type"] == "physical" else "图像角度", r["warnings"])
        print("报告：", out / "report.html")
        return 0 if all(r["status"] == "OK" for r in rows) else 2
    if a[0] == "card":
        return card(a[1] if len(a) > 1 else ".")
    if a[0] == "test":
        return subprocess.call([sys.executable, str(HERE / "tests" / "run_tests.py")])
    if a[0] == "imu" and len(a) > 1 and a[1] in ("archive", "analyze", "compare"):
        return subprocess.call([sys.executable, "-X", "utf8", str(HERE / "imu_v01" / "lab.py"), *a[1:]])
    print(__doc__)
    return 1


if __name__ == "__main__":
    for s in (sys.stdout, sys.stderr):
        if s:
            s.reconfigure(encoding="utf-8", errors="replace")
    try:
        sys.exit(main(sys.argv[1:]))
    except (ValueError, OSError) as e:
        sys.exit(f"停止：{e}")
