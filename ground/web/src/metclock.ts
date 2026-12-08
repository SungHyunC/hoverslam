// Keeps chart time (MET) monotonic. uPlot needs strictly increasing x data:
// a state that repeats or goes slightly back in MET (backlog overlap on
// connect, a reordered packet) is skipped, and a large step back means fsw
// or the sim restarted while hs-ground kept running (the normal SIL loop),
// so the charts start over.

/** MET going back by more than this (s) is a restart, not reordering. */
export const RESTART_BACKSTEP_S = 1.0;

export type MetVerdict = "append" | "skip" | "reset";

export class MetClock {
  private lastRx = -Infinity;
  private lastMet = -Infinity;

  /** Classifies a state received at `rxS` (station time) with MET `metS`. */
  next(rxS: number, metS: number): MetVerdict {
    if (rxS <= this.lastRx) return "skip";
    this.lastRx = rxS;
    if (metS > this.lastMet) {
      this.lastMet = metS;
      return "append";
    }
    if (metS < this.lastMet - RESTART_BACKSTEP_S) {
      this.lastMet = metS;
      return "reset";
    }
    return "skip";
  }

  clear(): void {
    this.lastRx = -Infinity;
    this.lastMet = -Infinity;
  }
}
