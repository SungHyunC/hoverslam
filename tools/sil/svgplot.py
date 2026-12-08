"""Minimal SVG plotting for the SIL campaign tools (standard library only).

Enough for line/marker charts with range bars and for equal-aspect map views:
linear axes with "nice" ticks, polylines, markers, circles, text and a legend.
The output is a self-contained SVG that GitHub renders inline in markdown.
"""

from __future__ import annotations

import math
from html import escape
from typing import Iterable, Sequence

# Colour-blind-safe categorical palette (Okabe-Ito order), and neutral greys.
PALETTE = ("#0072B2", "#D55E00", "#009E73", "#CC79A7", "#E69F00", "#56B4E9", "#F0E442", "#000000")
INK, MUTED, GRID = "#222222", "#666666", "#e3e3e3"
FONT = "font-family:system-ui,-apple-system,'Segoe UI',Helvetica,Arial,sans-serif"


def nice_ticks(lo: float, hi: float, target: int = 5) -> list[float]:
    """Round tick values covering [lo, hi]."""
    if hi <= lo:
        hi = lo + 1.0
    raw = (hi - lo) / max(target, 1)
    mag = 10 ** math.floor(math.log10(raw))
    step = next(m * mag for m in (1, 2, 2.5, 5, 10) if m * mag >= raw)
    start = math.ceil(lo / step - 1e-9) * step
    ticks = []
    v = start
    while v <= hi + step * 1e-9:
        ticks.append(round(v, 10))
        v += step
    return ticks


def _fmt_tick(v: float) -> str:
    return f"{v:g}" if abs(v) >= 1e-9 else "0"


class Canvas:
    """An SVG document of fixed pixel size."""

    def __init__(self, width: int, height: int) -> None:
        self.width, self.height = width, height
        self.parts: list[str] = []
        self.clips = 0  # clip-path ids, unique within the document

    def add(self, s: str) -> None:
        self.parts.append(s)

    def text(self, x: float, y: float, s: str, size: float = 12, anchor: str = "start", color: str = INK,
             weight: str = "normal", rotate: float | None = None) -> None:
        tr = f' transform="rotate({rotate} {x:.1f} {y:.1f})"' if rotate is not None else ""
        self.add(
            f'<text x="{x:.1f}" y="{y:.1f}" font-size="{size}" text-anchor="{anchor}" fill="{color}" '
            f'font-weight="{weight}" style="{FONT}"{tr}>{escape(s)}</text>'
        )

    def svg(self) -> str:
        return (
            f'<svg xmlns="http://www.w3.org/2000/svg" width="{self.width}" height="{self.height}" '
            f'viewBox="0 0 {self.width} {self.height}">\n'
            f'<rect width="100%" height="100%" fill="#ffffff"/>\n' + "\n".join(self.parts) + "\n</svg>\n"
        )


class Axes:
    """A plot area on a canvas with linear x and y scales."""

    def __init__(self, canvas: Canvas, x: float, y: float, w: float, h: float,
                 xlim: tuple[float, float], ylim: tuple[float, float], equal: bool = False) -> None:
        self.c = canvas
        self.x0, self.y0, self.w, self.h = x, y, w, h
        self.xlim, self.ylim = list(xlim), list(ylim)
        if equal:
            # Widen one range so one metre is the same number of pixels on both axes.
            sx = w / (xlim[1] - xlim[0])
            sy = h / (ylim[1] - ylim[0])
            s = min(sx, sy)
            cx, cy = (xlim[0] + xlim[1]) / 2, (ylim[0] + ylim[1]) / 2
            self.xlim = [cx - w / s / 2, cx + w / s / 2]
            self.ylim = [cy - h / s / 2, cy + h / s / 2]
        # A counter, not id(self): Python reuses the id of a collected Axes, and two panels
        # sharing a clip-path id clip one to the other's rectangle.
        canvas.clips += 1
        self.clip_id = f"clip{canvas.clips}"
        canvas.add(f'<defs><clipPath id="{self.clip_id}"><rect x="{x}" y="{y}" width="{w}" height="{h}"/></clipPath></defs>')

    def px(self, v: float) -> float:
        return self.x0 + (v - self.xlim[0]) / (self.xlim[1] - self.xlim[0]) * self.w

    def py(self, v: float) -> float:
        return self.y0 + self.h - (v - self.ylim[0]) / (self.ylim[1] - self.ylim[0]) * self.h

    def scale(self) -> float:
        """Pixels per x unit."""
        return self.w / (self.xlim[1] - self.xlim[0])

    def frame(self, xlabel: str = "", ylabel: str = "", title: str = "", xticks: Sequence[float] | None = None,
              yticks: Sequence[float] | None = None, grid: bool = True) -> None:
        c = self.c
        xt = list(xticks) if xticks is not None else nice_ticks(*self.xlim)
        yt = list(yticks) if yticks is not None else nice_ticks(*self.ylim)
        for v in xt:
            if self.xlim[0] - 1e-9 <= v <= self.xlim[1] + 1e-9:
                X = self.px(v)
                if grid:
                    c.add(f'<line x1="{X:.1f}" y1="{self.y0}" x2="{X:.1f}" y2="{self.y0 + self.h}" stroke="{GRID}"/>')
                c.text(X, self.y0 + self.h + 15, _fmt_tick(v), 11, "middle", MUTED)
        for v in yt:
            if self.ylim[0] - 1e-9 <= v <= self.ylim[1] + 1e-9:
                Y = self.py(v)
                if grid:
                    c.add(f'<line x1="{self.x0}" y1="{Y:.1f}" x2="{self.x0 + self.w}" y2="{Y:.1f}" stroke="{GRID}"/>')
                c.text(self.x0 - 6, Y + 4, _fmt_tick(v), 11, "end", MUTED)
        c.add(f'<rect x="{self.x0}" y="{self.y0}" width="{self.w}" height="{self.h}" fill="none" stroke="#999"/>')
        if xlabel:
            c.text(self.x0 + self.w / 2, self.y0 + self.h + 33, xlabel, 12, "middle", INK)
        if ylabel:
            c.text(self.x0 - 42, self.y0 + self.h / 2, ylabel, 12, "middle", INK, rotate=-90)
        if title:
            c.text(self.x0, self.y0 - 10, title, 13, "start", INK, "bold")

    def _clip(self) -> str:
        return f' clip-path="url(#{self.clip_id})"'

    def line(self, xs: Iterable[float], ys: Iterable[float], color: str = PALETTE[0], width: float = 1.5,
             dash: str | None = None, opacity: float = 1.0) -> None:
        pts = " ".join(f"{self.px(x):.1f},{self.py(y):.1f}" for x, y in zip(xs, ys))
        d = f' stroke-dasharray="{dash}"' if dash else ""
        self.c.add(
            f'<polyline points="{pts}" fill="none" stroke="{color}" stroke-width="{width}" '
            f'stroke-opacity="{opacity}" stroke-linejoin="round"{d}{self._clip()}/>'
        )

    def marker(self, x: float, y: float, color: str = PALETTE[0], r: float = 3.5, shape: str = "o",
               filled: bool = True, opacity: float = 1.0) -> None:
        draw_marker(self.c, self.px(x), self.py(y), color, r, shape, filled, opacity)

    def vbar(self, x: float, lo: float, hi: float, color: str, width: float = 1.5, cap: float = 4.0) -> None:
        X, Ylo, Yhi = self.px(x), self.py(lo), self.py(hi)
        self.c.add(f'<line x1="{X:.1f}" y1="{Ylo:.1f}" x2="{X:.1f}" y2="{Yhi:.1f}" stroke="{color}" stroke-width="{width}"/>')
        for Y in (Ylo, Yhi):
            self.c.add(f'<line x1="{X - cap:.1f}" y1="{Y:.1f}" x2="{X + cap:.1f}" y2="{Y:.1f}" stroke="{color}" stroke-width="{width}"/>')

    def hline(self, y: float, color: str = MUTED, dash: str = "5 4", label: str = "") -> None:
        Y = self.py(y)
        self.c.add(f'<line x1="{self.x0}" y1="{Y:.1f}" x2="{self.x0 + self.w}" y2="{Y:.1f}" stroke="{color}" stroke-dasharray="{dash}"/>')
        if label:
            self.c.text(self.x0 + self.w - 4, Y - 4, label, 10.5, "end", color)

    def circle(self, x: float, y: float, r_units: float, color: str = MUTED, fill: str = "none",
               dash: str | None = None, width: float = 1.2, fill_opacity: float = 1.0) -> None:
        d = f' stroke-dasharray="{dash}"' if dash else ""
        self.c.add(
            f'<circle cx="{self.px(x):.1f}" cy="{self.py(y):.1f}" r="{r_units * self.scale():.1f}" fill="{fill}" '
            f'fill-opacity="{fill_opacity}" stroke="{color}" stroke-width="{width}"{d}{self._clip()}/>'
        )

    def label(self, x: float, y: float, s: str, dx: float = 6, dy: float = -6, size: float = 11,
              color: str = INK, anchor: str = "start") -> None:
        self.c.text(self.px(x) + dx, self.py(y) + dy, s, size, anchor, color)


def legend(c: Canvas, x: float, y: float, items: Sequence[tuple[str, str, str]]) -> None:
    """items: (label, colour, kind) with kind 'line', 'dash', 'o', 's', 'x', '^' or 'circle'."""
    for i, (label, color, kind) in enumerate(items):
        Y = y + i * 17
        if kind in ("line", "dash"):
            d = ' stroke-dasharray="5 4"' if kind == "dash" else ""
            c.add(f'<line x1="{x}" y1="{Y - 4}" x2="{x + 20}" y2="{Y - 4}" stroke="{color}" stroke-width="2"{d}/>')
        elif kind == "circle":
            c.add(f'<circle cx="{x + 10}" cy="{Y - 4}" r="6" fill="none" stroke="{color}" stroke-width="1.3"/>')
        else:
            draw_marker(c, x + 10, Y - 4, color, 4, kind)
        c.text(x + 27, Y, label, 11.5, "start", INK)


def draw_marker(c: Canvas, X: float, Y: float, color: str, r: float = 3.5, shape: str = "o",
                filled: bool = True, opacity: float = 1.0) -> None:
    """A marker at pixel position (X, Y): 'o' circle, 's' square, 'x' cross, '^' triangle."""
    fill = color if filled else "#ffffff"
    style = f'fill="{fill}" stroke="{color}" stroke-width="1.3" fill-opacity="{opacity}"'
    if shape == "s":
        c.add(f'<rect x="{X - r:.1f}" y="{Y - r:.1f}" width="{2 * r:.1f}" height="{2 * r:.1f}" {style}/>')
    elif shape == "x":
        c.add(
            f'<path d="M{X - r:.1f},{Y - r:.1f}L{X + r:.1f},{Y + r:.1f}M{X - r:.1f},{Y + r:.1f}L{X + r:.1f},{Y - r:.1f}" '
            f'stroke="{color}" stroke-width="1.6" stroke-opacity="{opacity}"/>'
        )
    elif shape == "^":
        c.add(f'<path d="M{X:.1f},{Y - r * 1.15:.1f}L{X + r:.1f},{Y + r * 0.85:.1f}L{X - r:.1f},{Y + r * 0.85:.1f}Z" {style}/>')
    else:
        c.add(f'<circle cx="{X:.1f}" cy="{Y:.1f}" r="{r}" {style}/>')
