// Is the navigation filter consistent? hs-ground pairs each state with sim
// truth (nav_error messages: estimate minus truth and the filter's sigmas).
// The verdict is a normalized estimation error squared (NEES) pooled over the
// eight observable components: the mean of (error / sigma)^2 over the last
// 30 s of samples taken while nav was NOMINAL or DEGRADED. A consistent
// filter gives about 1; a covariance that is too optimistic gives more (1.43x
// too small a sigma gives about 2).
//
// Telemetry carries per-axis sigmas only, so this is the diagonal NEES: it
// ignores the cross-correlations that docs/nav.md's full-covariance NEES
// (tools/nav/check_flight.py) uses. Yaw is not observable (docs/nav.md
// section 7.5): it is plotted against its sigma but never judged.
//
// Why pooled and not "worst of eight": the errors are correlated over
// seconds, so a 30 s window holds only a few independent samples per
// component, and taking the worst of eight channels flagged a perfectly
// consistent filter much of the time (review of PR #10). Pooling the eight
// components gives the window enough independent samples to judge, and a
// downgrade is shown only after it has held for HOLD_S.
//
// No DOM access (test/navcheck.test.ts).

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

/** Judged samples kept: 30 s at 50 Hz. */
export const WINDOW = 1500;
/** Fewer judged samples than this (10 s) give "no data". */
export const MIN_SAMPLES = 500;
/** A worse verdict is shown only after it has held this long, s of MET. */
export const HOLD_S = 2.5;
/** Pooled NEES per component at or below this: consistent. On the ten
 * healthy SIL runs the window never went above 1.30; a sigma 0.7x too small
 * gives about 2. */
export const CONSISTENT_MAX = 1.6;
/** Above CONSISTENT_MAX and at or below this: marginal; above: inconsistent. */
export const MARGINAL_MAX = 3.0;

/** Statuses whose samples are judged: in the others the estimate is not
 * meaningful (UNINITIALIZED, ALIGNING) or known to be wrong (INVALID). */
export function judgedStatus(status: string): boolean {
  return status === "NOMINAL" || status === "DEGRADED";
}

/** One component over the last WINDOW judged samples: share inside ±3σ and
 * mean (error / sigma)^2, for display and for the pooled NEES. */
export class ComponentWindow {
  private readonly ring: (number | null)[] = [];
  private inside = 0;
  private judged = 0;
  private sumSq = 0;

  /** Adds a sample; `sigma` null means "not provided". */
  add(err: number, sigma: number | null): void {
    const q = sigma == null || !(sigma > 0) || !Number.isFinite(err) ? null : (err / sigma) ** 2;
    this.ring.push(q);
    if (q != null) {
      this.judged++;
      this.sumSq += q;
      if (q <= 9) this.inside++;
    }
    if (this.ring.length > WINDOW) {
      const old = this.ring.shift();
      if (old != null) {
        this.judged--;
        this.sumSq -= old;
        if (old <= 9) this.inside--;
      }
    }
  }

  clear(): void {
    this.ring.length = 0;
    this.inside = 0;
    this.judged = 0;
    this.sumSq = 0;
  }

  /** Samples in the window (with or without a sigma). */
  get samples(): number {
    return this.ring.length;
  }

  /** Samples with a sigma. */
  get judgedSamples(): number {
    return this.judged;
  }

  /** Share inside ±3 sigma, or null without a sigma. */
  get fraction(): number | null {
    return this.judged > 0 ? this.inside / this.judged : null;
  }

  /** Sum of (error / sigma)^2 over the window. */
  get sumSquares(): number {
    return Math.max(this.sumSq, 0);
  }

  /** Mean (error / sigma)^2, or null without a sigma. */
  get meanSquare(): number | null {
    return this.judged > 0 ? this.sumSquares / this.judged : null;
  }
}

const RANK: Record<Verdict, number> = {
  consistent: 3,
  marginal: 2,
  inconsistent: 1,
  "no sigma": 0,
  "no data": 0,
  "not judged": 0,
};

/** Shows a better verdict at once and a worse one only after it has held for
 * HOLD_S, so a brief excursion does not flash "marginal". */
export class VerdictHold {
  private shown: Verdict = "no data";
  private pending: Verdict | null = null;
  private since = 0;

  update(raw: Verdict, met: number): Verdict {
    const worse = RANK[raw] > 0 && RANK[this.shown] > 0 && RANK[raw] < RANK[this.shown];
    if (!worse) {
      this.shown = raw;
      this.pending = null;
      return raw;
    }
    // Worse than shown: start (or continue) the hold, then show the current
    // raw verdict once the downgrade has lasted HOLD_S.
    if (this.pending == null || met < this.since) this.since = met;
    this.pending = raw;
    if (met - this.since >= HOLD_S) {
      this.shown = raw;
      this.pending = null;
    }
    return this.shown;
  }

  get verdict(): Verdict {
    return this.shown;
  }

  clear(): void {
    this.shown = "no data";
    this.pending = null;
  }
}

/** One paired sample, as the nav_error message carries it. */
export interface NavSample {
  met_s: number;
  nav_status: string;
  /** The nine errors, COMPONENTS order, SI. */
  errors: number[];
  /** The nine sigmas, null where not provided. */
  sigmas: (number | null)[];
}

/** The verdict over all components (see the file comment). */
export class NavConsistency {
  readonly components = COMPONENTS.map(() => new ComponentWindow());
  private readonly hold = new VerdictHold();
  private lastStatus: string | null = null;
  private frames = 0;

  /** Adds a sample. Samples outside NOMINAL and DEGRADED are not judged, and
   * leaving INVALID starts over: the filter was re-initialised, and what it
   * did while INVALID says nothing about it now. */
  add(m: NavSample): Verdict {
    if (this.lastStatus === "INVALID" && m.nav_status !== "INVALID") this.restart();
    this.lastStatus = m.nav_status;
    if (judgedStatus(m.nav_status)) {
      COMPONENTS.forEach((_, i) => this.components[i].add(m.errors[i], m.sigmas[i]));
      this.frames = Math.min(this.frames + 1, WINDOW);
    }
    return this.hold.update(this.raw(), m.met_s);
  }

  /** NAV_RESET (or a GNSS reset seen in the counters): start over. */
  restart(): void {
    this.components.forEach((c) => c.clear());
    this.frames = 0;
    this.hold.clear();
  }

  clear(): void {
    this.restart();
    this.lastStatus = null;
  }

  /** Judged frames in the window. */
  get samples(): number {
    return this.frames;
  }

  /** Pooled NEES per component over the window, or null without a sigma. */
  get ratio(): number | null {
    let sum = 0;
    let n = 0;
    COMPONENTS.forEach((c, i) => {
      if (c.informational) return;
      const w = this.components[i];
      sum += w.sumSquares;
      n += w.judgedSamples;
    });
    return n > 0 ? sum / n : null;
  }

  /** The verdict without the hold. */
  raw(): Verdict {
    if (this.frames === 0) return "no data";
    const r = this.ratio;
    if (r == null) return "no sigma";
    if (this.frames < MIN_SAMPLES) return "no data";
    if (r <= CONSISTENT_MAX) return "consistent";
    if (r <= MARGINAL_MAX) return "marginal";
    return "inconsistent";
  }

  /** The verdict shown (with the hold). */
  get verdict(): Verdict {
    return this.hold.verdict;
  }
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
