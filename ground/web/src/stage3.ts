// Stage-3 views as HTML: the Sensors view (SensorHealth), the Navigation
// view's bias, monitor and trim block (SensorHealth) and the Voter view
// (VoterStatus), docs/fdir.md section 8. Pure functions of the messages, no
// DOM access, so test/stage3.test.ts runs them under plain Node. Every enum
// arrives as a name or "UNKNOWN(n)" (docs/icd.md section 7): a name these
// tables do not know gets the "unknown" tone and is shown as received.

import type { SensorHealthMsg, SensorUnit, VoterChannel, VoterMsg } from "./types";

export type Tone = "ok" | "warn" | "bad" | "muted" | "unknown";

/** FDIR-18: a healthy replica's answer time stays below 100 ms. */
export const ANSWER_TIME_LIMIT_US = 100_000;
/** FDIR-18: its planner wait stays below 1 s. */
export const PLANNER_WAIT_LIMIT_US = 1_000_000;

const UNIT_TONES: Record<string, Tone> = {
  NOT_MANAGED: "muted",
  OK: "ok",
  NO_SAMPLE: "muted",
  IMPLAUSIBLE: "warn",
  SUSPECT: "warn",
  ISOLATED: "bad",
};
const SET_TONES: Record<string, Tone> = {
  NOT_MANAGED: "muted",
  TRIPLEX: "ok",
  DUPLEX: "warn",
  DUPLEX_DISAGREE: "bad",
  SIMPLEX: "bad",
  NONE: "bad",
};
const CHANNEL_TONES: Record<string, Tone> = {
  OFFLINE: "muted",
  LIVE: "ok",
  ISOLATED: "bad",
  CATCHING_UP: "warn",
};
const VOTE_TONES: Record<string, Tone> = {
  UNANIMOUS: "ok",
  MAJORITY: "warn",
  DUPLEX_AGREE: "warn",
  SINGLE: "warn",
  NO_MAJORITY: "bad",
};

function tone(table: Record<string, Tone>, name: string): Tone {
  return Object.prototype.hasOwnProperty.call(table, name) ? table[name] : "unknown";
}

/** Tone of a UnitHealth name. */
export const unitTone = (health: string): Tone => tone(UNIT_TONES, health);
/** Tone of a SensorSetStatus name. */
export const setTone = (status: string): Tone => tone(SET_TONES, status);
/** Tone of a ChannelState name. */
export const channelTone = (state: string): Tone => tone(CHANNEL_TONES, state);
/** Tone of a VoteResult name. */
export const voteTone = (result: string): Tone => tone(VOTE_TONES, result);

export function esc(s: string): string {
  return s.replace(/[&<>"]/g, (c) => `&#${c.charCodeAt(0)};`);
}

function num(v: number, digits: number): string {
  return Number.isFinite(v) ? v.toFixed(digits) : "-";
}

/** A rad value in mrad; "-" when not finite (JSON null for NaN). */
export function mrad(v: number | null, digits: number): string {
  return v != null && Number.isFinite(v) ? (v * 1000).toFixed(digits) : "-";
}

/** Microseconds for display: "850 µs", "12.3 ms", "1.20 s". */
export function fmtUs(us: number): string {
  if (us >= 1_000_000) return `${(us / 1e6).toFixed(2)} s`;
  if (us >= 1000) return `${(us / 1000).toFixed(1)} ms`;
  return `${us} µs`;
}

function badge(text: string, t: Tone): string {
  return `<span class="s3-badge t-${t}">${esc(text)}</span>`;
}

/** Age of the latest message, for the panel header: stale past 1 s. */
export function ageText(ageS: number | null): { text: string; stale: boolean } {
  if (ageS == null) return { text: "", stale: false };
  const stale = ageS > 1.0;
  return { text: stale ? `stale: last ${ageS.toFixed(1)} s ago` : "", stale };
}

/**
 * The test statistic cell: the value (a fraction of the threshold) and a bar
 * with the threshold marked at 1. Not compared (0, or management off): "-".
 */
export function statCell(u: SensorUnit, managed: boolean): { html: string; hot: boolean } {
  const s = u.test_statistic;
  if (!managed || !(s > 0) || u.health === "ISOLATED") return { html: '<span class="muted">-</span>', hot: false };
  const hot = s >= 1;
  const width = Math.min(s / 2, 1) * 100;
  return {
    hot,
    html:
      `<span class="s3-stat${hot ? " hot" : ""}">${num(s, 2)}</span>` +
      `<span class="s3-bar" title="statistic / threshold; the line is the threshold"><i style="width:${width.toFixed(0)}%"></i><b></b></span>`,
  };
}

const KIND_LABEL: Record<string, string> = { IMU: "IMU", GNSS: "GNSS receiver", ALTIMETER: "altimeter" };

/** The Sensors view (docs/fdir.md section 8). */
export function sensorsHtml(h: SensorHealthMsg): string {
  const managed = h.management_enabled;
  const rows = h.kinds
    .map((k) => {
      return k.units
        .map((u, i) => {
          const st = statCell(u, managed);
          const cal =
            k.kind === "GNSS"
              ? h.gnss_calibrated
                ? (h.gnss_calibration_m[i] ?? [0, 0, 0]).map((v) => num(v, 2)).join(" / ")
                : '<span class="muted">not calibrated</span>'
              : "";
          const kindCell =
            i === 0
              ? `<td rowspan="${k.units.length}" class="s3-kind"><b>${esc(KIND_LABEL[k.kind] ?? k.kind)}</b><br>${badge(k.set_status, setTone(k.set_status))}</td>`
              : "";
          const iso = u.isolation === "NONE" ? '<span class="muted">-</span>' : badge(u.isolation, u.isolation.startsWith("UNKNOWN") ? "unknown" : "bad");
          return (
            `<tr class="${i === 0 ? "s3-first" : ""}">${kindCell}<td>${esc(u.unit)}</td>` +
            `<td>${badge(u.health, unitTone(u.health))}</td><td>${iso}</td>` +
            `<td class="num s3-statcell">${st.html}</td><td class="num">${u.excluded}</td><td class="num">${cal}</td></tr>`
          );
        })
        .join("");
    })
    .join("");
  const legs = h.legs
    .map((l) => {
      const t: Tone = l.disqualified ? "bad" : l.beyond_leg_count ? "unknown" : l.contact ? "ok" : "muted";
      const label = `${l.contact ? "closed" : "open"}${l.disqualified ? ", disqualified" : ""}${l.beyond_leg_count ? ", not a leg" : ""}`;
      return `<div class="s3-leg t-${t}" title="leg ${l.leg}: ${label}"><span>leg ${l.leg}</span><b>${label}</b></div>`;
    })
    .join("");
  const note = managed
    ? ""
    : `<div class="s3-note">Measurement management off (nav.toml management.enabled = false): ` +
      `unit A only, as in stage 2; health reads NOT_MANAGED. Legs, biases and trim are live.</div>`;
  return (
    note +
    `<table class="s3-table"><thead><tr><th>kind / set</th><th>unit</th><th>health</th><th>isolation</th>` +
    `<th class="num">test statistic (1 = threshold)</th><th class="num">excluded</th><th class="num">calibration E / N / U m</th></tr></thead>` +
    `<tbody>${rows}</tbody></table>` +
    `<div class="s3-legs"><div class="s3-legsum"><span>legs (debounced closed, qualified)</span>` +
    `<b>${h.legs_closed} of ${h.leg_count}</b></div>${legs}</div>`
  );
}

function pm(v: number, s: number, digits: number, unit: string): string {
  return `${num(v, digits)} <span class="muted">± ${num(s, digits)}</span> ${unit}`;
}

/** The Navigation view's stage-3 block: b_p and b_h with their sigmas, the
 * monitor flags and the gimbal trim (SensorHealth). */
export function navBiasHtml(h: SensorHealthMsg): string {
  const bp = h.gnss_bias_m;
  const sp = h.gnss_bias_sigma_m;
  const monitors = h.monitors.length
    ? h.monitors.map((m) => badge(m, m.startsWith("BIT(") ? "unknown" : "warn")).join(" ")
    : badge("none", "ok");
  const rows: [string, string][] = [
    ["GNSS bias b_p E", pm(bp[0], sp[0], 2, "m")],
    ["GNSS bias b_p N", pm(bp[1], sp[1], 2, "m")],
    ["GNSS bias b_p U", pm(bp[2], sp[2], 2, "m")],
    ["altimeter bias b_h", pm(h.altimeter_bias_m, h.altimeter_bias_sigma_m, 3, "m")],
    ["monitors", `${monitors}${h.monitor_flags ? ` <span class="muted">(0x${h.monitor_flags.toString(16)})</span>` : ""}`],
    ["gimbal trim x / y", `${mrad(h.gimbal_trim_rad[0], 2)} / ${mrad(h.gimbal_trim_rad[1], 2)} mrad`],
  ];
  return rows.map(([k, v]) => `<div><span>${k}</span><b>${v}</b></div>`).join("");
}

function counter(v: number, hot: boolean): string {
  return `<td class="num${hot && v > 0 ? " hot" : ""}">${v}</td>`;
}

function channelRow(c: VoterChannel, relaying: boolean): string {
  const answerHot = c.answer_time_max_us >= ANSWER_TIME_LIMIT_US;
  const waitHot = c.planner_wait_max_us >= PLANNER_WAIT_LIMIT_US;
  return (
    `<tr><td><b>${esc(c.channel)}</b>${relaying ? ' <span class="muted" title="relayed downlink">⇢ tm</span>' : ""}</td>` +
    `<td>${badge(c.state, channelTone(c.state))}</td>` +
    `<td>${c.fault === "NONE" ? '<span class="muted">-</span>' : badge(c.fault, c.fault.startsWith("UNKNOWN") ? "unknown" : "bad")}</td>` +
    // The tick alone: MET carries the time so the ground never needs the
    // tick rate (docs/icd.md section 5).
    `<td class="num">${c.isolated_tick ? String(c.isolated_tick) : '<span class="muted">-</span>'}</td>` +
    counter(c.miscompares, true) +
    counter(c.omissions, true) +
    counter(c.retransmissions, false) +
    counter(c.rejoins, false) +
    counter(c.lag_frames, c.state === "LIVE") +
    `<td class="num${answerHot ? " hot" : ""}">${fmtUs(c.answer_time_max_us)}</td>` +
    `<td class="num">${c.last_stamp_acked}</td>` +
    `<td class="num${c.loop_overrun ? " hot" : ""}">${c.loop_overruns}${c.loop_overrun ? " (now)" : ""}</td>` +
    `<td class="num${waitHot ? " hot" : ""}">${fmtUs(c.planner_wait_max_us)}</td></tr>`
  );
}

/** The Voter view (docs/fdir.md sections 5.7 and 8). */
export function voterHtml(v: VoterMsg): string {
  const summary: [string, string][] = [
    ["last vote", badge(v.last_vote, voteTone(v.last_vote))],
    ["votes", String(v.votes)],
    ["no majority", v.no_majority_votes ? `<span class="hot">${v.no_majority_votes}</span>` : "0"],
    ["relaying", esc(v.telemetry_channel)],
    ["host overruns", String(v.host_overruns)],
    ["pacing", badge(v.pacing, v.pacing.startsWith("UNKNOWN") ? "unknown" : "muted")],
  ];
  return (
    `<div class="s3-summary">${summary.map(([k, x]) => `<div><span>${k}</span><b>${x}</b></div>`).join("")}</div>` +
    `<table class="s3-table"><thead><tr><th>ch</th><th>state</th><th>reason</th><th class="num">isolated at tick</th>` +
    `<th class="num">miscompares</th><th class="num">omissions</th><th class="num">retransmissions</th><th class="num">rejoins</th>` +
    `<th class="num">lag frames</th><th class="num">answer max</th><th class="num">stamp acked</th>` +
    `<th class="num">loop overruns</th><th class="num">planner wait max</th></tr></thead>` +
    `<tbody>${v.channels.map((c) => channelRow(c, c.channel === v.telemetry_channel)).join("")}</tbody>` +
    `<tfoot><tr><td colspan="13" class="muted">Answer max and planner wait are host measurements; ` +
    `FDIR-18 bounds them below ${fmtUs(ANSWER_TIME_LIMIT_US)} and ${fmtUs(PLANNER_WAIT_LIMIT_US)}. ` +
    `Host overruns count real-time votes every live channel missed; they isolate nobody.</td></tr></tfoot></table>`
  );
}
