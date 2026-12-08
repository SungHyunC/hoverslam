// Geometry for the top-down divert map, without DOM access so it runs under
// plain Node (test/mapmath.test.ts).
//
// Tracks arrive at 50 Hz. A point is kept only if it moved at least
// `minStep` from the last kept one (always the newest point is drawn), and
// the oldest points are dropped beyond `maxPoints`, so drawing cost stays
// bounded however long the session runs.

export type EN = [number, number];

export class Track {
  readonly e: number[] = [];
  readonly n: number[] = [];
  private readonly minStep: number;
  private readonly maxPoints: number;
  /** The newest point, kept or not. */
  head: EN | null = null;

  constructor(minStep = 0.05, maxPoints = 20_000) {
    this.minStep = minStep;
    this.maxPoints = maxPoints;
  }

  get length(): number {
    return this.e.length;
  }

  /** Adds a point; true if it was kept (moved at least minStep), so the
   * map needs a redraw. */
  push(e: number, n: number): boolean {
    if (!Number.isFinite(e) || !Number.isFinite(n)) return false;
    this.head = [e, n];
    const k = this.e.length - 1;
    if (k >= 0 && Math.hypot(e - this.e[k], n - this.n[k]) < this.minStep) return false;
    this.e.push(e);
    this.n.push(n);
    if (this.e.length > this.maxPoints) {
      const drop = this.e.length - this.maxPoints;
      this.e.splice(0, drop);
      this.n.splice(0, drop);
    }
    return true;
  }

  clear(): void {
    this.e.length = 0;
    this.n.length = 0;
    this.head = null;
  }
}

export interface Box {
  minE: number;
  maxE: number;
  minN: number;
  maxN: number;
}

export function emptyBox(): Box {
  return { minE: Infinity, maxE: -Infinity, minN: Infinity, maxN: -Infinity };
}

export function addPoint(b: Box, e: number, n: number, r = 0): void {
  if (!Number.isFinite(e) || !Number.isFinite(n)) return;
  b.minE = Math.min(b.minE, e - r);
  b.maxE = Math.max(b.maxE, e + r);
  b.minN = Math.min(b.minN, n - r);
  b.maxN = Math.max(b.maxN, n + r);
}

export function addTrack(b: Box, t: Track): void {
  for (let i = 0; i < t.length; i++) addPoint(b, t.e[i], t.n[i]);
  if (t.head) addPoint(b, t.head[0], t.head[1]);
}

/** World (east, north, m) to canvas pixels with north up and equal scales. */
export interface View {
  scale: number; // px per m
  cx: number; // world center east
  cy: number; // world center north
  w: number;
  h: number;
}

/**
 * Fits `b` into a `w` x `h` canvas with `margin` px around it, equal scale
 * on both axes, at least `minSpan` m across (so a vehicle on the pad does not
 * zoom in to millimetres).
 */
export function fit(b: Box, w: number, h: number, margin = 24, minSpan = 20): View {
  let { minE, maxE, minN, maxN } = b;
  if (!(minE <= maxE && minN <= maxN)) {
    minE = minN = -minSpan / 2;
    maxE = maxN = minSpan / 2;
  }
  const cx = (minE + maxE) / 2;
  const cy = (minN + maxN) / 2;
  const spanE = Math.max(maxE - minE, minSpan);
  const spanN = Math.max(maxN - minN, minSpan);
  const scale = Math.min((w - 2 * margin) / spanE, (h - 2 * margin) / spanN);
  return { scale: Math.max(scale, 1e-6), cx, cy, w, h };
}

export function toPx(v: View, e: number, n: number): EN {
  return [v.w / 2 + (e - v.cx) * v.scale, v.h / 2 - (n - v.cy) * v.scale];
}

/** A "nice" grid step (1, 2, 5 x 10^k m) giving roughly `target` px. */
export function gridStep(scale: number, target = 60): number {
  const raw = target / scale;
  const p = 10 ** Math.floor(Math.log10(raw));
  for (const m of [1, 2, 5, 10]) if (m * p >= raw) return m * p;
  return 10 * p;
}
