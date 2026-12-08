// Thin wrapper around uPlot for live line charts on a MET x-axis.

import uPlot from "uplot";
import "uplot/dist/uPlot.min.css";

import type { Series } from "./series";

export interface LineSpec {
  label: string;
  color: string;
  scale?: string;
  dash?: number[];
  width?: number;
}

export interface ChartSpec {
  title: string;
  lines: LineSpec[];
  yLabel: string;
  y2Label?: string;
  yRange?: [number, number];
  /** Auto y range, but always covering at least ±yMinHalf around zero (so a
   * constant error does not get a meaningless axis). */
  yMinHalf?: number;
  y2Range?: [number, number];
  /** Plot height, px (default 210). */
  height?: number;
  /** Hide the legend (small multiples). */
  noLegend?: boolean;
}

const AXIS = {
  stroke: "#8b98a5",
  grid: { stroke: "#26313d", width: 1 },
  ticks: { stroke: "#26313d", width: 1 },
  font: "11px system-ui, sans-serif",
  labelFont: "11px system-ui, sans-serif",
};

function minHalfRange(h: number): uPlot.Range.Function {
  return (_u, min, max) => {
    const lo = Math.min(Number.isFinite(min) ? min : 0, -h);
    const hi = Math.max(Number.isFinite(max) ? max : 0, h);
    const pad = 0.05 * (hi - lo);
    return [lo - pad, hi + pad];
  };
}

export class LiveChart {
  readonly plot: uPlot;
  private readonly el: HTMLElement;
  private readonly height: number;

  constructor(el: HTMLElement, spec: ChartSpec, data: Series) {
    this.el = el;
    this.height = spec.height ?? 210;
    const opts: uPlot.Options = {
      title: spec.title,
      width: Math.max(300, el.clientWidth),
      height: this.height,
      scales: {
        x: { time: false },
        y: spec.yRange
          ? { range: spec.yRange }
          : spec.yMinHalf != null
            ? { range: minHalfRange(spec.yMinHalf) }
            : { auto: true },
        y2: spec.y2Range ? { range: spec.y2Range } : { auto: true },
      },
      axes: [
        { ...AXIS, label: "MET (s)" },
        { ...AXIS, label: spec.yLabel, scale: "y" },
        ...(spec.y2Label
          ? [{ ...AXIS, label: spec.y2Label, scale: "y2", side: 1 as const, grid: { show: false } }]
          : []),
      ],
      legend: { show: !spec.noLegend, live: true },
      cursor: { drag: { x: false, y: false } },
      series: [
        { label: "MET", value: (_u, v) => (v == null ? "-" : v.toFixed(2)) },
        ...spec.lines.map((l) => ({
          label: l.label,
          stroke: l.color,
          width: l.width ?? 1.5,
          dash: l.dash,
          scale: l.scale ?? "y",
          points: { show: false },
          value: (_u: uPlot, v: number | null) => (v == null ? "-" : v.toFixed(2)),
        })),
      ],
    };
    this.plot = new uPlot(opts, data.columns as uPlot.AlignedData, el);
    new ResizeObserver(() => this.resize()).observe(el);
  }

  update(data: Series): void {
    this.plot.setData(data.columns as uPlot.AlignedData);
  }

  private resize(): void {
    const w = Math.max(300, this.el.clientWidth);
    if (Math.abs(w - this.plot.width) > 2) this.plot.setSize({ width: w, height: this.height });
  }
}
