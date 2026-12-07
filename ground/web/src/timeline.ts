// Flight-mode timeline: one colored band per mode segment along MET.

import type { FlightMode } from "./types";

export const MODE_COLORS: Record<FlightMode, string> = {
  BOOT: "#4b5563",
  IDLE: "#6b7280",
  ARMED: "#d29922",
  ASCENT: "#4ea1ff",
  HOVER: "#3fb950",
  DESCENT: "#b48cff",
  LANDED: "#8b98a5",
  ABORT: "#f85149",
};

interface Segment {
  mode: FlightMode;
  start: number;
  end: number;
}

export class ModeTimeline {
  private segments: Segment[] = [];
  private readonly canvas: HTMLCanvasElement;

  constructor(canvas: HTMLCanvasElement) {
    this.canvas = canvas;
    new ResizeObserver(() => this.draw()).observe(canvas);
  }

  clear(): void {
    this.segments = [];
    this.draw();
  }

  /** Records the mode seen at `met` (seconds). */
  add(mode: FlightMode, met: number): void {
    const last = this.segments[this.segments.length - 1];
    if (last && met < last.end) {
      // MET went backwards: the vehicle restarted. Start a fresh timeline.
      if (met < last.start) this.segments = [];
    }
    const cur = this.segments[this.segments.length - 1];
    if (cur && cur.mode === mode) {
      cur.end = Math.max(cur.end, met);
    } else {
      if (cur) cur.end = met;
      this.segments.push({ mode, start: met, end: met });
    }
  }

  draw(): void {
    const c = this.canvas;
    const dpr = window.devicePixelRatio || 1;
    const w = c.clientWidth;
    const h = 64;
    if (c.width !== Math.round(w * dpr)) {
      c.width = Math.round(w * dpr);
      c.height = Math.round(h * dpr);
    }
    const g = c.getContext("2d");
    if (!g) return;
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    g.clearRect(0, 0, w, h);
    if (this.segments.length === 0) {
      g.fillStyle = "#8b98a5";
      g.font = "12px system-ui, sans-serif";
      g.fillText("waiting for telemetry", 8, 24);
      return;
    }
    const t0 = this.segments[0].start;
    const t1 = Math.max(this.segments[this.segments.length - 1].end, t0 + 1);
    const x = (t: number) => ((t - t0) / (t1 - t0)) * (w - 2) + 1;
    g.font = "11px system-ui, sans-serif";
    g.textBaseline = "middle";
    for (const s of this.segments) {
      const x0 = x(s.start);
      const x1 = Math.max(x(s.end), x0 + 1);
      g.fillStyle = MODE_COLORS[s.mode];
      g.fillRect(x0, 4, x1 - x0, 30);
      const label = s.mode;
      if (x1 - x0 > g.measureText(label).width + 6) {
        g.fillStyle = "#0d1117";
        g.fillText(label, x0 + 4, 19);
      }
    }
    // MET ticks.
    g.fillStyle = "#8b98a5";
    g.strokeStyle = "#26313d";
    const span = t1 - t0;
    const step = [1, 2, 5, 10, 20, 30, 60, 120, 300].find((s) => span / s <= 12) ?? 600;
    for (let t = Math.ceil(t0 / step) * step; t <= t1; t += step) {
      const px = x(t);
      g.beginPath();
      g.moveTo(px, 36);
      g.lineTo(px, 42);
      g.stroke();
      g.fillText(`${t.toFixed(0)} s`, px + 2, 52);
    }
  }
}
