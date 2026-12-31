"""Small helpers for the diagrams and covers: SVG text in the colours and type of the film; PNG and PDF are rendered from the SVG by Microsoft Edge."""
import math
from pathlib import Path
from xml.sax.saxutils import escape

INK, DIM, FAINT, PAPER, CARD = "#191919", "#5d6673", "#dfe4ea", "#ffffff", "#f6f8fa"
GOLD, BLUE, PURPLE, GREEN, ORANGE, RED = "#b86e00", "#257de0", "#7a4fc9", "#00875f", "#d9561a", "#c62f3b"
FONT = "'Segoe UI', 'Open Sans', Arial, sans-serif"
MONO = "Consolas, 'DejaVu Sans Mono', monospace"


class Svg:
    def __init__(self, w, h, bg=PAPER, title="", desc=""):
        self.w, self.h, self.marks = w, h, set()
        self.o = [f'<title>{escape(title)}</title><desc>{escape(desc)}</desc>', f'<rect width="{w}" height="{h}" fill="{bg}"/>']

    def raw(self, s):
        self.o.append(s)

    def text(self, x, y, s, size=20, c=INK, w=400, a="start", font=FONT, extra=""):
        self.o.append(f'<text x="{x}" y="{y}" font-family="{font}" font-size="{size}" font-weight="{w}" fill="{c}" text-anchor="{a}" {extra}>{escape(s)}</text>')

    def box(self, x, y, w, h, stroke=DIM, fill=PAPER, r=10, lw=2, dash=""):
        self.o.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="{r}" fill="{fill}" stroke="{stroke}" stroke-width="{lw}"' + (f' stroke-dasharray="{dash}"' if dash else "") + "/>")

    def node(self, x, y, w, h, head, lines=(), c=DIM, size=21, sub=16, fill=PAPER):
        """box with a heading and smaller lines, centred"""
        self.o.append(f'<g id="{escape(head).replace(" ", "_").replace("&amp;", "and")}">')
        self.box(x, y, w, h, c, fill, lw=2.5)
        n = len(lines)
        y0 = y + h / 2 - (n * (sub + 5)) / 2 + size * 0.36
        self.text(x + w / 2, y0, head, size, INK, 600, "middle")
        for i, s in enumerate(lines):
            self.text(x + w / 2, y0 + (i + 1) * (sub + 5) + 1, s, sub, DIM, 400, "middle")
        self.o.append("</g>")

    def line(self, pts, c=DIM, lw=3, dash="", end=True, start=False):
        m = ""
        for on, which in ((end, "end"), (start, "start")):
            if on:
                self.marks.add(c)
                m += f' marker-{which}="url(#a{c[1:]})"'
        self.o.append(f'<path d="M' + " L".join(f"{x} {y}" for x, y in pts) + f'" fill="none" stroke="{c}" stroke-width="{lw}" stroke-linejoin="round"' + (f' stroke-dasharray="{dash}"' if dash else "") + m + "/>")

    def bridged(self, wires, lw=4, r=9):
        """wires = [(points, colour)], right angles only. Where two wires cross without a connection, the horizontal one jumps over the vertical one."""
        vert = [(i, x0, min(y0, y1), max(y0, y1)) for i, (p, _) in enumerate(wires) for (x0, y0), (x1, y1) in zip(p, p[1:]) if x0 == x1]
        for i, (p, c) in enumerate(wires):
            d = f"M{p[0][0]} {p[0][1]}"
            for (x0, y0), (x1, y1) in zip(p, p[1:]):
                if y0 == y1:
                    k = 1 if x1 > x0 else -1
                    for x in sorted((x for j, x, a, b in vert if j != i and a < y0 < b and min(x0, x1) < x < max(x0, x1)), reverse=k < 0):
                        d += f" L{x - k * r} {y0} A{r} {r} 0 0 {1 if k > 0 else 0} {x + k * r} {y0}"
                d += f" L{x1} {y1}"
            self.o.append(f'<path d="{d}" fill="none" stroke="{c}" stroke-width="{lw}" stroke-linejoin="round"/>')

    def tag(self, x, y, s, c, size=15, a="middle", bg=PAPER):
        """label on a line, with a background"""
        w = len(s) * size * 0.54 + 10
        x0 = x - w / 2 if a == "middle" else x
        self.o.append(f'<rect x="{x0}" y="{y - size}" width="{w}" height="{size + 7}" fill="{bg}"/>')
        self.text(x0 + w / 2, y, s, size, c, 600, "middle")

    def save(self, path):
        d = "".join(f'<marker id="a{c[1:]}" viewBox="0 0 10 10" refX="8.5" refY="5" markerWidth="5" markerHeight="5" orient="auto-start-reverse"><path d="M0 0L10 5L0 10z" fill="{c}"/></marker>' for c in sorted(self.marks))
        Path(path).write_text(f'<svg xmlns="http://www.w3.org/2000/svg" xmlns:xlink="http://www.w3.org/1999/xlink" viewBox="0 0 {self.w} {self.h}" width="{self.w}" height="{self.h}"><defs>{d}</defs>\n' + "\n".join(self.o) + "\n</svg>\n", encoding="utf-8")


def render(jobs):
    """jobs: (svg path, w, h, [(png path, scale)], pdf path or None)"""
    from playwright.sync_api import sync_playwright
    with sync_playwright() as p:
        b = p.chromium.launch(channel="msedge")
        for svg, w, h, pngs, pdf in jobs:
            url = Path(svg).resolve().as_uri()
            html = f'<style>@page{{size:{w}px {h}px;margin:0}}*{{margin:0}}img{{display:block;width:{w}px;height:{h}px}}</style>' + Path(svg).read_text(encoding="utf-8")
            for png, s in pngs:
                q = b.new_page(viewport=dict(width=w, height=h), device_scale_factor=s)
                q.goto(url)
                q.screenshot(path=str(png))
                q.close()
            if pdf:
                q = b.new_page()
                q.set_content(html)
                q.pdf(path=str(pdf), width=f"{w}px", height=f"{h}px", print_background=True, page_ranges="1")
                q.close()
        b.close()
