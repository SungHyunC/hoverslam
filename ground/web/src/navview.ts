// Navigation views: the nine estimate-minus-truth charts against ±3 sigma,
// the consistency verdict, the bias estimates, the per-sensor accept,
// reject and late counts, and the status badge and banner that make
// INVALID impossible to miss.

import { LiveChart } from "./charts";
import { COMPONENTS, HOLD_S, MIN_SAMPLES, NavConsistency, RecentDelta, type Verdict } from "./navcheck";
import { Series } from "./series";
import type { NavEpisode, NavErrorMsg, StateMsg } from "./types";

/** Error chart points: 5 minutes at 50 Hz. */
const ERR_POINTS = 15_000;
const BIAS_POINTS = 30_000;

function $(id: string): HTMLElement {
  const el = document.getElementById(id);
  if (!el) throw new Error(`missing #${id}`);
  return el;
}

function cls(v: Verdict): string {
  return `verdict v-${v.replace(" ", "-")}`;
}

interface ErrCard {
  series: Series;
  chart: LiveChart;
  cap: HTMLElement;
}

const SENSORS: { label: string; acc: "gnss_pos" | "gnss_vel" | "altimeter" | "zupt"; late: 0 | 1 | null }[] = [
  { label: "GNSS position", acc: "gnss_pos", late: 0 },
  { label: "GNSS velocity", acc: "gnss_vel", late: null },
  { label: "altimeter", acc: "altimeter", late: 1 },
  { label: "ZUPT", acc: "zupt", late: null },
];

const metRange = (e: NavEpisode) =>
  `MET ${e.start_met_s.toFixed(1)}–${e.end_met_s == null ? "now" : `${e.end_met_s.toFixed(1)}`} s${e.ended_by_restart ? " (fsw restarted)" : ""}`;

/** Sigma of the horizontal error, or null unless both axes are provided. */
function horiz(v: [number, number, number]): number | null {
  return v[0] > 0 && v[1] > 0 ? Math.hypot(v[0], v[1]) : null;
}

export class NavPanel {
  private readonly cards: ErrCard[] = [];
  private readonly check = new NavConsistency();
  private readonly accel = new Series(4, BIAS_POINTS);
  private readonly gyro = new Series(4, BIAS_POINTS);
  readonly biasCharts: LiveChart[];
  private lastErrMet = -Infinity;
  private lastBiasMet = -Infinity;
  private lastResets: number | null = null;
  private state: StateMsg | null = null;
  private lastError: NavErrorMsg | null = null;
  private readonly rejRecent = SENSORS.map(() => new RecentDelta());
  private readonly lateRecent = [new RecentDelta(), new RecentDelta()];
  private dirty = false;
  /** NAV_INVALID episodes as the station keeps them (hello and nav_episodes):
   * only an acknowledgement (POST /api/nav-ack) removes one, never a reload,
   * a reconnect or clear(). */
  private episodes: NavEpisode[] = [];
  private ackError: string | null = null;
  private bannerHtml: string | null = null;

  constructor() {
    $("nav-banner").addEventListener("click", (e) => {
      if ((e.target as HTMLElement).id !== "nav-ack") return;
      void this.acknowledge();
    });
    const grid = $("errgrid");
    for (const c of COMPONENTS) {
      const card = document.createElement("div");
      card.className = `errcard${c.informational ? " info" : ""}`;
      const cap = document.createElement("div");
      cap.className = "cap";
      const plot = document.createElement("div");
      card.append(cap, plot);
      if (c.informational) {
        const note = document.createElement("div");
        note.className = "note";
        note.textContent =
          "Yaw is not observable (docs/nav.md §7.5): its sigma stays at the alignment prior. Shown for completeness, not a health signal.";
        card.append(note);
      }
      grid.append(card);
      const series = new Series(4, ERR_POINTS);
      const chart = new LiveChart(
        plot,
        {
          title: "",
          yLabel: c.unit,
          height: 140,
          noLegend: true,
          // m, m/s: ±0.1; mrad: ±1.
          yMinHalf: c.unit === "mrad" ? 1 : 0.1,
          lines: [
            { label: "error", color: c.informational ? "#8b98a5" : "#4ea1ff", width: 1.5 },
            { label: "+3σ", color: c.informational ? "#5c6b7a" : "#d29922", dash: [4, 3] },
            { label: "−3σ", color: c.informational ? "#5c6b7a" : "#d29922", dash: [4, 3] },
          ],
        },
        series,
      );
      this.cards.push({ series, chart, cap });
    }
    this.biasCharts = [
      new LiveChart(
        $("chart-abias"),
        {
          title: "Accelerometer bias estimate (body)",
          yLabel: "mm/s²",
          height: 150,
          lines: [
            { label: "x", color: "#ff6b9a" },
            { label: "y", color: "#5fd38d" },
            { label: "z", color: "#4ea1ff" },
          ],
        },
        this.accel,
      ),
      new LiveChart(
        $("chart-gbias"),
        {
          title: "Gyro bias estimate (body)",
          yLabel: "mrad/s",
          height: 150,
          lines: [
            { label: "x", color: "#ff6b9a" },
            { label: "y", color: "#5fd38d" },
            { label: "z (unobservable)", color: "#8b98a5", dash: [3, 3] },
          ],
        },
        this.gyro,
      ),
    ];
    this.renderCaptions();
  }

  /** Charts and counters only: the INVALID episodes belong to the station. */
  clear(): void {
    for (const c of this.cards) c.series.clear();
    this.check.clear();
    this.accel.clear();
    this.gyro.clear();
    this.lastErrMet = -Infinity;
    this.lastBiasMet = -Infinity;
    this.lastResets = null;
    this.lastError = null;
    this.rejRecent.forEach((r) => r.clear());
    this.lateRecent.forEach((r) => r.clear());
    this.dirty = true;
  }

  /** The station's episode list (hello.nav_episodes, nav_episodes). */
  setEpisodes(list: NavEpisode[]): void {
    this.episodes = list;
    this.ackError = null;
    this.dirty = true;
  }

  /** NAV_RESET (event, or the reset counter went up): judge afresh. */
  onNavReset(): void {
    this.check.restart();
    this.dirty = true;
  }

  private async acknowledge(): Promise<void> {
    try {
      const r = await fetch("/api/nav-ack", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: "{}",
      });
      if (!r.ok) throw new Error(`${r.status} ${await r.text()}`);
      this.setEpisodes((await r.json()) as NavEpisode[]);
    } catch (e) {
      this.ackError = `acknowledge failed: ${e instanceof Error ? e.message : String(e)}`;
      this.dirty = true;
    }
  }

  /** Every TelemetryState (already filtered to monotonic MET by the caller). */
  onState(s: StateMsg): void {
    this.state = s;
    const n = s.nav;
    if (this.lastResets != null && n.resets > this.lastResets) this.onNavReset();
    this.lastResets = n.resets;
    if (s.met_s > this.lastBiasMet) {
      this.lastBiasMet = s.met_s;
      this.accel.push([s.met_s, ...n.accel_bias_mps2.map((v) => v * 1000)]);
      this.gyro.push([s.met_s, ...n.gyro_bias_radps.map((v) => v * 1000)]);
    }
    SENSORS.forEach((x, i) => this.rejRecent[i].add(s.met_s, n[x.acc][1]));
    this.lateRecent[0].add(s.met_s, n.late[0]);
    this.lateRecent[1].add(s.met_s, n.late[1]);
    this.dirty = true;
  }

  onNavError(m: NavErrorMsg): void {
    if (m.met_s < this.lastErrMet - 1.0) {
      // fsw/sim restarted under a running station.
      for (const c of this.cards) c.series.clear();
      this.check.clear();
    } else if (m.met_s <= this.lastErrMet) {
      return;
    }
    this.lastErrMet = m.met_s;
    this.lastError = m;
    // Every sample is plotted; NavConsistency judges only NOMINAL/DEGRADED.
    COMPONENTS.forEach((c, i) => {
      const err = m[c.vec][c.index];
      const sigma = m[c.sigma][c.index];
      const b = sigma == null ? NaN : 3 * sigma * c.scale;
      this.cards[i].series.push([m.met_s, err * c.scale, b, -b]);
    });
    this.check.add({
      met_s: m.met_s,
      nav_status: m.nav_status,
      errors: COMPONENTS.map((c) => m[c.vec][c.index]),
      sigmas: COMPONENTS.map((c) => m[c.sigma][c.index]),
    });
    this.dirty = true;
  }

  /** Redraws at display rate; `range` is the shared MET window. */
  frame(range: { min: number; max: number }): void {
    if (!this.dirty) return;
    this.dirty = false;
    for (const c of this.cards) {
      c.chart.update(c.series);
      c.chart.plot.setScale("x", range);
    }
    this.biasCharts[0].update(this.accel);
    this.biasCharts[1].update(this.gyro);
    for (const ch of this.biasCharts) ch.plot.setScale("x", range);
    this.renderCaptions();
    this.renderStatus();
    this.renderCounts();
  }

  private renderCaptions(): void {
    COMPONENTS.forEach((c, i) => {
      const card = this.cards[i];
      const w = this.check.components[i];
      const n = card.series.length;
      const last = n > 0 ? card.series.columns[1][n - 1] : null;
      const sig = n > 0 ? card.series.columns[2][n - 1] : null;
      const parts: string[] = [];
      // Yaw: error and bound only; its share inside a prior-sized sigma
      // would read as a health signal.
      if (!c.informational && w.fraction != null) {
        parts.push(`${(100 * w.fraction).toFixed(1)} % in ±3σ`, `(e/σ)² ${(w.meanSquare ?? 0).toFixed(2)}`);
      }
      if (last != null) {
        parts.push(`err ${last.toFixed(2)} ${c.unit}`);
        parts.push(sig == null || Number.isNaN(sig) ? "σ not provided" : `3σ ${sig.toFixed(2)}`);
      }
      card.cap.innerHTML = `<b>${c.label}</b><span>${parts.join(" · ")}</span>`;
    });
    const v = this.check.verdict;
    const r = this.check.ratio;
    const el = $("nav-verdict");
    el.className = cls(v);
    const nees = r == null ? "" : ` · NEES/comp ${r.toFixed(2)}`;
    el.textContent =
      v === "consistent"
        ? `filter consistent${nees}`
        : v === "no data"
          ? this.lastError
            ? `judging: ${this.check.samples}/${MIN_SAMPLES} samples`
            : "no truth"
          : `${v}${nees}`;
    const info = $("naverr-info");
    const m = this.lastError;
    info.textContent = m
      ? `last pair MET ${m.met_s.toFixed(2)} s${m.truth_offset_ticks ? `, truth interpolated ±${m.truth_offset_ticks} ms` : ""}; ` +
        `verdict: mean (error/σ)² over the 8 judged components, last 30 s of NOMINAL/DEGRADED, ` +
        `diagonal only (ignores cross-correlations), worse verdicts held ${HOLD_S} s; yaw not judged`
      : "needs sim truth (TruthState); none received";
  }

  private renderStatus(): void {
    const s = this.state;
    const status = s?.nav.status ?? null;
    const badge = $("nav-status");
    if (status) {
      badge.textContent = `nav ${status}`;
      badge.className = `badge nav-${status.replace(/[()]/g, "")}`;
    }
    const banner = $("nav-banner");
    // Ended episodes not yet acknowledged; the ongoing one is the red banner.
    const past = this.episodes.filter((e) => e.end_met_s != null);
    const ongoing = this.episodes.some((e) => e.end_met_s == null) || status === "INVALID";
    const btn = ' <button id="nav-ack" type="button">acknowledge</button>';
    const err = this.ackError ? ` <span class="latched">${this.ackError}</span>` : "";
    badge.classList.toggle("latched", past.length > 0 && !ongoing);
    let html: string | null = null;
    let kind = "";
    if (ongoing) {
      kind = "nav-banner";
      html =
        "NAVIGATION INVALID: the estimate must not be used (NAV_INVALID). Airborne: fsw aborts; on the pad: LAUNCH is refused. " +
        "Positions and errors shown are not trustworthy until a GNSS reset." +
        (past.length ? ` <span class="latched">Earlier: INVALID ${past.map(metRange).join(", ")}.</span>${btn}` : "") +
        err;
    } else if (past.length) {
      // Latched in the station: an episode can last only a few seconds.
      const e = past[past.length - 1];
      const dur = (e.end_met_s ?? e.start_met_s) - e.start_met_s;
      kind = "nav-banner latched";
      html =
        `NAVIGATION WAS INVALID for ${dur.toFixed(1)} s (${metRange(e)}` +
        `${past.length > 1 ? `; ${past.length} episodes` : ""})${status ? `; now ${status}` : ""}. ` +
        `Check the events and the error view, then${btn}${err}`;
    } else if (status === "DEGRADED") {
      kind = "nav-banner warn";
      html = "Navigation DEGRADED: no GNSS position accepted recently; the estimate is drifting on the IMU.";
    }
    banner.hidden = html == null;
    banner.className = kind || "nav-banner";
    // Rewrite only on change: replacing the button between mousedown and
    // mouseup would swallow the click.
    if (html != null && html !== this.bannerHtml) banner.innerHTML = html;
    this.bannerHtml = html;
    if (!s) return;
    const n = s.nav;
    const ph = horiz(n.position_sigma_m);
    const vh = horiz(n.velocity_sigma_mps);
    const up = (v: number, d: number) => (v > 0 ? v.toFixed(d) : "not provided");
    const rows: [string, string][] = [
      ["status", n.status],
      ["GNSS resets", String(n.resets)],
      ["σ position (horiz / up)", `${ph == null ? "not provided" : ph.toFixed(2)} / ${up(n.position_sigma_m[2], 2)} m`],
      ["σ velocity (horiz / up)", `${vh == null ? "not provided" : vh.toFixed(3)} / ${up(n.velocity_sigma_mps[2], 3)} m/s`],
      [
        "σ tilt (x / y)",
        `${up(n.attitude_sigma_rad[0] * 1000, 1)} / ${up(n.attitude_sigma_rad[1] * 1000, 1)} mrad`,
      ],
      ["σ yaw (unobservable)", n.attitude_sigma_rad[2] > 0 ? `${(n.attitude_sigma_rad[2] * 1000).toFixed(0)} mrad` : "not provided"],
    ];
    $("nav-summary").innerHTML = rows.map(([k, v]) => `<div><span>${k}</span><b>${v}</b></div>`).join("");
  }

  private renderCounts(): void {
    const s = this.state;
    if (!s) return;
    const n = s.nav;
    const body = SENSORS.map((x, i) => {
      const [acc, rej] = n[x.acc];
      const late = x.late == null ? null : n.late[x.late];
      const total = acc + rej;
      const pct = total > 0 ? `${((100 * rej) / total).toFixed(1)} %` : "-";
      const rr = this.rejRecent[i].delta;
      const lr = x.late == null ? null : this.lateRecent[x.late].delta;
      return (
        `<tr><td>${x.label}</td><td class="num">${acc}</td>` +
        `<td class="num${rr > 0 ? " hot" : ""}">${rej}${rr > 0 ? ` (+${rr})` : ""}</td><td class="num">${pct}</td>` +
        `<td class="num late">${late == null ? "n/a" : `${late}${lr ? ` (+${lr})` : ""}`}</td></tr>`
      );
    }).join("");
    $("nav-counts").innerHTML =
      `<thead><tr><th>sensor</th><th class="num">accepted</th><th class="num">rejected (gate)</th>` +
      `<th class="num">rej %</th><th class="num">late (timing)</th></tr></thead><tbody>${body}</tbody>` +
      `<tfoot><tr><td colspan="5" class="muted">(+n): in the last 10 s. Rejected: failed the innovation gate; late: arrived when the filter could not use it.</td></tr></tfoot>`;
  }
}
