// Is the navigation filter consistent? For each error component (estimate
// minus truth, from hs-ground's nav_error messages) the share of recent
// samples inside the filter's own ±3 sigma. A consistent filter keeps about
// 99.7 % inside; far fewer means the covariance is too optimistic. Yaw is
// not observable (docs/nav.md section 7.5): it is plotted against its sigma
// but never judged. No DOM access (test/navcheck.test.ts).

export type Verdict = "consistent" | "marginal" | "inconsistent" | "no sigma" | "no data" | "not judged";

export interface Component {
  /** Key into NavErrorMsg: which vector. */
  vec: "position_m" | "velocity_mps" | "attitude_rad";
  sigma: "position_sigma_m" | "velocity_sigma_mps" | "attitude_sigma_rad";
  index: 0 | 1 | 2;
  label: string;
  unit: string;
  /** Display scale from SI. */
  scale: number;
  /** Unobservable: shown, not judged. */
  informational: boolean;
}

const vec = (
  v: Component["vec"],
  s: Component["sigma"],
  axes: [string, string, string],
  unit: string,
  scale: number,
  prefix: string,
): Component[] =>
  axes.map((a, i) => ({
    vec: v,
    sigma: s,
    index: i as 0 | 1 | 2,
    label: `${prefix} ${a}`,
    unit,
    scale,
    informational: v === "attitude_rad" && i === 2,
  }));

/** The nine components, row by row: position, velocity, attitude. */
export const COMPONENTS: Component[] = [
  ...vec("position_m", "position_sigma_m", ["E", "N", "U"], "m", 1, "position"),
  ...vec("velocity_mps", "velocity_sigma_mps", ["E", "N", "U"], "m/s", 1, "velocity"),
  ...vec("attitude_rad", "attitude_sigma_rad", ["x (tilt)", "y (tilt)", "z (yaw)"], "mrad", 1000, "attitude"),
];

/** Samples judged: 30 s at 50 Hz. */
export const WINDOW = 1500;
/** Fewer judged samples than this give "no data". */
export const MIN_SAMPLES = 50;

/** Inside-3-sigma bookkeeping for one component over the last WINDOW samples. */
export class Consistency {
  private readonly ring: (boolean | null)[] = [];
  private inside = 0;
  private judged = 0;

  /** Adds a sample; `sigma` null means "not provided". */
  add(err: number, sigma: number | null): void {
    const v = sigma == null || !Number.isFinite(err) ? null : Math.abs(err) <= 3 * sigma;
    this.ring.push(v);
    if (v != null) {
      this.judged++;
      if (v) this.inside++;
    }
    if (this.ring.length > WINDOW) {
      const old = this.ring.shift();
      if (old != null) {
        this.judged--;
        if (old) this.inside--;
      }
    }
  }

  clear(): void {
    this.ring.length = 0;
    this.inside = 0;
    this.judged = 0;
  }

  get samples(): number {
    return this.ring.length;
  }

  /** Share inside ±3 sigma, or null without judged samples. */
  get fraction(): number | null {
    return this.judged > 0 ? this.inside / this.judged : null;
  }

  verdict(informational = false): Verdict {
    if (this.ring.length === 0) return "no data";
    if (this.judged === 0) return "no sigma";
    if (informational) return "not judged";
    if (this.judged < MIN_SAMPLES) return "no data";
    const f = this.inside / this.judged;
    if (f >= 0.97) return "consistent";
    if (f >= 0.9) return "marginal";
    return "inconsistent";
  }
}

/** Overall verdict over the judged (observable) components. */
export function overall(verdicts: Verdict[]): Verdict {
  const judged = verdicts.filter((v) => v !== "not judged");
  if (judged.includes("inconsistent")) return "inconsistent";
  if (judged.includes("marginal")) return "marginal";
  if (judged.length > 0 && judged.every((v) => v === "consistent")) return "consistent";
  if (judged.some((v) => v === "no sigma")) return "no sigma";
  return "no data";
}

/** A counter's increase over the last `windowS` seconds of MET. */
export class RecentDelta {
  private readonly samples: [number, number][] = [];
  private readonly windowS: number;

  constructor(windowS = 10) {
    this.windowS = windowS;
  }

  add(met: number, value: number): void {
    const last = this.samples[this.samples.length - 1];
    if (last && (met < last[0] || value < last[1])) this.samples.length = 0; // restart
    this.samples.push([met, value]);
    while (this.samples.length > 1 && met - this.samples[0][0] > this.windowS) this.samples.shift();
  }

  get delta(): number {
    const n = this.samples.length;
    return n < 2 ? 0 : this.samples[n - 1][1] - this.samples[0][1];
  }

  clear(): void {
    this.samples.length = 0;
  }
}

/** One INVALID episode, in MET seconds; `end` is null while it lasts. */
export interface Episode {
  start: number;
  end: number | null;
}

/**
 * Latches INVALID episodes until an operator acknowledges them. An episode
 * can be as short as one GNSS reset (a few seconds), so the live badge alone
 * is easy to miss; the latch keeps it on screen until someone has seen it.
 */
export class InvalidLatch {
  /** Episodes since the last acknowledgement, oldest first. */
  readonly episodes: Episode[] = [];

  onStatus(met: number, status: string): void {
    const last = this.episodes[this.episodes.length - 1];
    const open = last != null && last.end == null;
    if (status === "INVALID") {
      if (!open) this.episodes.push({ start: met, end: null });
    } else if (open) {
      last.end = met;
    }
  }

  get active(): boolean {
    const last = this.episodes[this.episodes.length - 1];
    return last != null && last.end == null;
  }

  /** Episodes that ended and are not yet acknowledged. */
  get unacknowledged(): Episode[] {
    return this.episodes.filter((e) => e.end != null);
  }

  /** Clears the ended episodes; an ongoing one stays. */
  acknowledge(): void {
    const keep = this.active ? this.episodes[this.episodes.length - 1] : null;
    this.episodes.length = 0;
    if (keep) this.episodes.push(keep);
  }

  clear(): void {
    this.episodes.length = 0;
  }
}
