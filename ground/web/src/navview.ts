// Navigation views: the nine estimate-minus-truth charts against ±3 sigma,
// the consistency verdicts, the bias estimates, the per-sensor accept,
// reject and late counts, and the status badge and banner that make
// INVALID impossible to miss.

import { LiveChart } from "./charts";
import { COMPONENTS, Consistency, InvalidLatch, RecentDelta, overall, type Verdict } from "./navcheck";
import { Series } from "./series";
import type { NavErrorMsg, StateMsg } from "./types";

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
  check: Consistency;
  cap: HTMLElement;
}

const SENSORS: { label: string; acc: "gnss_pos" | "gnss_vel" | "altimeter" | "zupt"; late: 0 | 1 | null }[] = [
  { label: "GNSS position", acc: "gnss_pos", late: 0 },
  { label: "GNSS velocity", acc: "gnss_vel", late: null },
  { label: "altimeter", acc: "altimeter", late: 1 },
  { label: "ZUPT", acc: "zupt", late: null },
];

export class NavPanel {
  private readonly cards: ErrCard[] = [];
  private readonly accel = new Series(4, BIAS_POINTS);
  private readonly gyro = new Series(4, BIAS_POINTS);
  readonly biasCharts: LiveChart[];
  private lastErrMet = -Infinity;
  private lastBiasMet = -Infinity;
  private state: StateMsg | null = null;
  private lastError: NavErrorMsg | null = null;
  private readonly rejRecent = SENSORS.map(() => new RecentDelta());
  private readonly lateRecent = [new RecentDelta(), new RecentDelta()];
  private dirty = false;
  private readonly latch = new InvalidLatch();
  private bannerHtml: string | null = null;

  constructor() {
    $("nav-banner").addEventListener("click", (e) => {
      if ((e.target as HTMLElement).id !== "nav-ack") return;
      this.latch.acknowledge();
      this.dirty = true;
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
          lines: [
            { label: "error", color: c.informational ? "#8b98a5" : "#4ea1ff", width: 1.5 },
            { label: "+3σ", color: c.informational ? "#5c6b7a" : "#d29922", dash: [4, 3] },
            { label: "−3σ", color: c.informational ? "#5c6b7a" : "#d29922", dash: [4, 3] },
          ],
        },
        series,
      );
      this.cards.push({ series, chart, check: new Consistency(), cap });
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

  clear(): void {
    for (const c of this.cards) {
      c.series.clear();
      c.check.clear();
    }
    this.accel.clear();
    this.gyro.clear();
    this.lastErrMet = -Infinity;
    this.lastBiasMet = -Infinity;
    this.lastError = null;
    this.rejRecent.forEach((r) => r.clear());
    this.lateRecent.forEach((r) => r.clear());
    this.latch.clear();
    this.dirty = true;
  }

  /** Every TelemetryState (already filtered to monotonic MET by the caller). */
  onState(s: StateMsg): void {
    this.state = s;
    const n = s.nav;
    this.latch.onStatus(s.met_s, n.status);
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
      for (const c of this.cards) {
        c.series.clear();
        c.check.clear();
      }
    } else if (m.met_s <= this.lastErrMet) {
      return;
    }
    this.lastErrMet = m.met_s;
    this.lastError = m;
    COMPONENTS.forEach((c, i) => {
      const err = m[c.vec][c.index];
      const sigma = m[c.sigma][c.index];
      const card = this.cards[i];
      const b = sigma == null ? NaN : 3 * sigma * c.scale;
      card.series.push([m.met_s, err * c.scale, b, -b]);
      card.check.add(err, sigma);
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
    const verdicts: Verdict[] = [];
    COMPONENTS.forEach((c, i) => {
      const card = this.cards[i];
      const v = card.check.verdict(c.informational);
      verdicts.push(v);
      const f = card.check.fraction;
      const share = f == null ? "" : `${(100 * f).toFixed(1)} % in ±3σ · `;
      const last = card.series.length > 0 ? card.series.columns[1][card.series.length - 1] : null;
      const sig = card.series.length > 0 ? card.series.columns[2][card.series.length - 1] : null;
      const now = last == null ? "" : `err ${last.toFixed(c.unit === "m" ? 2 : 2)} ${c.unit}`;
      const bound = sig == null ? " · σ not provided" : ` · 3σ ${sig.toFixed(2)}`;
      card.cap.innerHTML = `<b>${c.label}</b><span>${share}${now}${last == null ? "" : bound} <span class="${cls(v)}">${v}</span></span>`;
    });
    const all = overall(verdicts);
    const el = $("nav-verdict");
    el.className = cls(all);
    el.textContent = all === "consistent" ? "filter consistent" : all === "no data" ? "no truth" : all;
    const info = $("naverr-info");
    const m = this.lastError;
    info.textContent = m
      ? `last pair MET ${m.met_s.toFixed(2)} s${m.truth_offset_ticks ? `, truth interpolated ±${m.truth_offset_ticks} ms` : ""}; verdict over the last 30 s, yaw not judged`
      : "needs sim truth (TruthState); none received";
  }

  private renderStatus(): void {
    const s = this.state;
    if (!s) return;
    const status = s.nav.status;
    const badge = $("nav-status");
    badge.textContent = `nav ${status}`;
    badge.className = `badge nav-${status.replace(/[()]/g, "")}`;
    const banner = $("nav-banner");
    const past = this.latch.unacknowledged;
    const ack = past.length
      ? ` <span class="latched">Earlier: INVALID ${past
          .map((e) => `MET ${e.start.toFixed(1)}–${(e.end ?? e.start).toFixed(1)} s`)
          .join(", ")}.</span> <button id="nav-ack" type="button">acknowledge</button>`
      : "";
    badge.classList.toggle("latched", past.length > 0 && status !== "INVALID");
    let html: string | null = null;
    let kind = "";
    if (status === "INVALID") {
      kind = "nav-banner";
      html =
        "NAVIGATION INVALID: the estimate must not be used (NAV_INVALID). fsw aborts; positions and errors shown are not trustworthy until a GNSS reset." +
        ack;
    } else if (past.length) {
      // Latched: an episode can last only a few seconds; keep it up until seen.
      const e = past[past.length - 1];
      kind = "nav-banner latched";
      html =
        `NAVIGATION WAS INVALID for ${((e.end ?? e.start) - e.start).toFixed(1)} s (MET ${e.start.toFixed(1)}–${(e.end ?? e.start).toFixed(1)} s` +
        `${past.length > 1 ? `, ${past.length} episodes` : ""}); now ${status}. Check the events and the error view, then` +
        " <button id=\"nav-ack\" type=\"button\">acknowledge</button>";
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
    const n = s.nav;
    const sigmaProvided = n.position_sigma_m.some((v) => v > 0);
    const h = Math.hypot(n.position_sigma_m[0], n.position_sigma_m[1]);
    const rows: [string, string][] = [
      ["status", status],
      ["GNSS resets", String(n.resets)],
      ["σ position (horiz / up)", sigmaProvided ? `${h.toFixed(2)} / ${n.position_sigma_m[2].toFixed(2)} m` : "not provided"],
      [
        "σ velocity (horiz / up)",
        n.velocity_sigma_mps.some((v) => v > 0)
          ? `${Math.hypot(n.velocity_sigma_mps[0], n.velocity_sigma_mps[1]).toFixed(3)} / ${n.velocity_sigma_mps[2].toFixed(3)} m/s`
          : "not provided",
      ],
      [
        "σ tilt (x / y)",
        n.attitude_sigma_rad[0] > 0
          ? `${(n.attitude_sigma_rad[0] * 1000).toFixed(1)} / ${(n.attitude_sigma_rad[1] * 1000).toFixed(1)} mrad`
          : "not provided",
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
