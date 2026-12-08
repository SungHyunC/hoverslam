// Top-down (east-north) divert map: pads and landing zones, the active
// target, the vehicle track from navigation and from sim truth, the planned
// trajectory of the latest GuidancePlan and the predicted touchdown point.
// Positions are of the base center, the point that touches down (the plan
// and the prediction are defined on it too). Drawn on a canvas only when
// something changed, at display rate.

import { Track, addPoint, addTrack, emptyBox, fit, gridStep, toPx, type View } from "./mapmath";
import type { PadInfo, PlanMsg } from "./types";

const C = {
  grid: "#1f2933",
  gridText: "#5c6b7a",
  pad: "#8b98a5",
  target: "#3fb950",
  nav: "#4ea1ff",
  truth: "#d6dde4",
  plan: "#e3b341",
  predicted: "#ff6b9a",
  invalid: "#f85149",
};

export class DivertMap {
  private readonly canvas: HTMLCanvasElement;
  private readonly legend: HTMLElement;
  readonly nav = new Track();
  readonly truth = new Track();
  pads: PadInfo[] = [];
  launchPadId = 0;
  targetPadId = 0;
  plan: PlanMsg | null = null;
  predicted: [number, number] | null = null;
  /** The estimate must not be used: drawn struck through. */
  navInvalid = false;
  private dirty = true;

  constructor(canvas: HTMLCanvasElement, legend: HTMLElement) {
    this.canvas = canvas;
    this.legend = legend;
    new ResizeObserver(() => {
      this.dirty = true;
      this.draw();
    }).observe(canvas);
  }

  touch(): void {
    this.dirty = true;
  }

  clearTracks(): void {
    this.nav.clear();
    this.truth.clear();
    this.plan = null;
    this.predicted = null;
    this.targetPadId = 0;
    this.dirty = true;
  }

  draw(): void {
    if (!this.dirty) return;
    this.dirty = false;
    const c = this.canvas;
    const dpr = window.devicePixelRatio || 1;
    const w = c.clientWidth;
    const h = c.clientHeight;
    if (w === 0 || h === 0) return;
    if (c.width !== Math.round(w * dpr) || c.height !== Math.round(h * dpr)) {
      c.width = Math.round(w * dpr);
      c.height = Math.round(h * dpr);
    }
    const g = c.getContext("2d");
    if (!g) return;
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    g.clearRect(0, 0, w, h);

    const box = emptyBox();
    for (const p of this.pads) addPoint(box, p.position_m[0], p.position_m[1], p.landing_zone_radius_m + 2);
    addTrack(box, this.nav);
    addTrack(box, this.truth);
    if (this.plan) for (const q of this.plan.points) addPoint(box, q.position_m[0], q.position_m[1]);
    if (this.predicted) addPoint(box, this.predicted[0], this.predicted[1], 1);
    const v = fit(box, w, h);

    this.drawGrid(g, v);
    for (const p of this.pads) this.drawPad(g, v, p);
    this.drawTrack(g, v, this.truth, C.truth, [3, 3], 1.2);
    this.drawTrack(g, v, this.nav, this.navInvalid ? C.invalid : C.nav, [], 2);
    this.drawPlan(g, v);
    if (this.predicted) {
      const [x, y] = toPx(v, this.predicted[0], this.predicted[1]);
      g.strokeStyle = C.predicted;
      g.lineWidth = 2;
      g.beginPath();
      g.moveTo(x - 6, y - 6);
      g.lineTo(x + 6, y + 6);
      g.moveTo(x + 6, y - 6);
      g.lineTo(x - 6, y + 6);
      g.stroke();
    }
    this.drawHead(g, v, this.truth.head, C.truth, false);
    this.drawHead(g, v, this.nav.head, this.navInvalid ? C.invalid : C.nav, true);
    this.drawNorth(g, w);
    this.renderLegend();
  }

  private drawGrid(g: CanvasRenderingContext2D, v: View): void {
    const step = gridStep(v.scale);
    const e0 = v.cx - v.w / 2 / v.scale;
    const e1 = v.cx + v.w / 2 / v.scale;
    const n0 = v.cy - v.h / 2 / v.scale;
    const n1 = v.cy + v.h / 2 / v.scale;
    g.lineWidth = 1;
    g.strokeStyle = C.grid;
    g.fillStyle = C.gridText;
    g.font = "10px system-ui, sans-serif";
    g.textBaseline = "top";
    for (let e = Math.ceil(e0 / step) * step; e <= e1; e += step) {
      const [x] = toPx(v, e, 0);
      g.beginPath();
      g.moveTo(x, 0);
      g.lineTo(x, v.h);
      g.stroke();
      g.fillText(`E ${fmtM(e)}`, x + 2, v.h - 12);
    }
    for (let n = Math.ceil(n0 / step) * step; n <= n1; n += step) {
      const [, y] = toPx(v, 0, n);
      g.beginPath();
      g.moveTo(0, y);
      g.lineTo(v.w, y);
      g.stroke();
      g.fillText(`N ${fmtM(n)}`, 2, y + 2);
    }
  }

  private drawPad(g: CanvasRenderingContext2D, v: View, p: PadInfo): void {
    const [x, y] = toPx(v, p.position_m[0], p.position_m[1]);
    const target = p.id === this.targetPadId;
    const color = target ? C.target : C.pad;
    g.strokeStyle = color;
    g.lineWidth = target ? 2.5 : 1.5;
    g.setLineDash(target ? [] : [4, 3]);
    g.beginPath();
    g.arc(x, y, Math.max(p.landing_zone_radius_m * v.scale, 4), 0, 2 * Math.PI);
    g.stroke();
    g.setLineDash([]);
    if (target) {
      g.fillStyle = "rgba(63,185,80,0.12)";
      g.fill();
    }
    g.beginPath();
    g.moveTo(x - 4, y);
    g.lineTo(x + 4, y);
    g.moveTo(x, y - 4);
    g.lineTo(x, y + 4);
    g.stroke();
    g.fillStyle = color;
    g.font = `${target ? 700 : 400} 11px system-ui, sans-serif`;
    g.textBaseline = "bottom";
    const tag = p.id === this.launchPadId ? " (launch)" : target ? " TARGET" : "";
    g.fillText(`${p.name} #${p.id}${tag}`, x + 6, y - 6);
  }

  private drawTrack(g: CanvasRenderingContext2D, v: View, t: Track, color: string, dash: number[], width: number): void {
    if (t.length === 0) return;
    g.strokeStyle = color;
    g.lineWidth = width;
    g.setLineDash(dash);
    g.beginPath();
    let [x, y] = toPx(v, t.e[0], t.n[0]);
    g.moveTo(x, y);
    for (let i = 1; i < t.length; i++) {
      [x, y] = toPx(v, t.e[i], t.n[i]);
      g.lineTo(x, y);
    }
    if (t.head) {
      [x, y] = toPx(v, t.head[0], t.head[1]);
      g.lineTo(x, y);
    }
    g.stroke();
    g.setLineDash([]);
  }

  private drawPlan(g: CanvasRenderingContext2D, v: View): void {
    const p = this.plan;
    if (!p || p.points.length < 2) return;
    g.strokeStyle = C.plan;
    g.fillStyle = C.plan;
    g.lineWidth = 1.5;
    g.setLineDash([6, 4]);
    g.beginPath();
    p.points.forEach((q, i) => {
      const [x, y] = toPx(v, q.position_m[0], q.position_m[1]);
      if (i === 0) g.moveTo(x, y);
      else g.lineTo(x, y);
    });
    g.stroke();
    g.setLineDash([]);
    for (const q of p.points) {
      const [x, y] = toPx(v, q.position_m[0], q.position_m[1]);
      g.fillRect(x - 1.5, y - 1.5, 3, 3);
    }
  }

  private drawHead(g: CanvasRenderingContext2D, v: View, head: [number, number] | null, color: string, filled: boolean): void {
    if (!head) return;
    const [x, y] = toPx(v, head[0], head[1]);
    g.strokeStyle = color;
    g.fillStyle = color;
    g.lineWidth = 2;
    g.beginPath();
    g.arc(x, y, 5, 0, 2 * Math.PI);
    if (filled) g.fill();
    else g.stroke();
  }

  private drawNorth(g: CanvasRenderingContext2D, w: number): void {
    const x = w - 18;
    g.strokeStyle = C.gridText;
    g.fillStyle = C.gridText;
    g.lineWidth = 1.5;
    g.beginPath();
    g.moveTo(x, 34);
    g.lineTo(x, 14);
    g.lineTo(x - 4, 20);
    g.moveTo(x, 14);
    g.lineTo(x + 4, 20);
    g.stroke();
    g.font = "10px system-ui, sans-serif";
    g.textBaseline = "top";
    g.fillText("N", x - 3, 2);
  }

  private legendHtml = "";
  private renderLegend(): void {
    const item = (color: string, label: string, style = "solid") =>
      `<span><i style="border-top:2px ${style} ${color}"></i>${label}</span>`;
    const html = [
      item(this.navInvalid ? C.invalid : C.nav, this.navInvalid ? "navigation (INVALID)" : "navigation"),
      item(C.truth, "truth (sim)", "dashed"),
      item(C.plan, `plan${this.plan ? ` #${this.plan.plan_id} (${this.plan.status})` : ": none"}`, "dashed"),
      item(C.predicted, this.predicted ? "predicted touchdown" : "predicted touchdown: none"),
      item(C.target, "target pad"),
    ].join("");
    if (html !== this.legendHtml) {
      this.legendHtml = html;
      this.legend.innerHTML = html;
    }
  }
}

function fmtM(v: number): string {
  return Math.abs(v) < 1e-9 ? "0" : `${Number(v.toFixed(1))}`;
}
