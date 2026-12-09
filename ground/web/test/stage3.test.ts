// The stage-3 views (Sensors, Voter, the Navigation view's bias block) from
// SensorHealth and VoterStatus messages as hs-ground sends them, including
// enum values the dashboard does not define. Run with `npm test`.

import assert from "node:assert/strict";
import { test } from "node:test";

import {
  ageText,
  channelTone,
  fmtUs,
  navBiasHtml,
  sensorsHtml,
  setTone,
  statCell,
  unitTone,
  voteTone,
  voterHtml,
} from "../src/stage3.ts";
import type { SensorHealthMsg, SensorUnit, VoterChannel, VoterMsg } from "../src/types.ts";

const unit = (u: "A" | "B" | "C", health: string, isolation = "NONE", stat = 0.2, excluded = 0): SensorUnit => ({
  unit: u,
  health,
  isolation,
  test_statistic: stat,
  excluded,
});

/** As hs-ground's stage-3 fake sends it after receiver C's isolation. */
function health(): SensorHealthMsg {
  return {
    type: "sensor_health",
    rx_s: 12.3,
    seq: 120,
    tick: 12_030,
    met_s: 12.03,
    management_enabled: true,
    kinds: [
      { kind: "IMU", set_status: "TRIPLEX", units: [unit("A", "OK"), unit("B", "OK"), unit("C", "OK")] },
      {
        kind: "GNSS",
        set_status: "DUPLEX",
        units: [unit("A", "OK", "NONE", 0.31), unit("B", "OK", "NONE", 1.3), unit("C", "ISOLATED", "CROSS_COMPARE", 0, 57)],
      },
      { kind: "ALTIMETER", set_status: "TRIPLEX", units: [unit("A", "OK"), unit("B", "NO_SAMPLE"), unit("C", "OK")] },
    ],
    gnss_calibrated: true,
    gnss_calibration_m: [
      [0.12, -0.08, 0.21],
      [-0.31, 0.17, -0.44],
      [0.19, -0.09, 0.23],
    ],
    legs: [0, 1, 2, 3].map((leg) => ({ leg, contact: leg !== 3, disqualified: leg === 3, beyond_leg_count: false })),
    legs_closed: 3,
    leg_count: 4,
    monitor_flags: 1,
    monitors: ["GNSS_BIAS"],
    gnss_bias_m: [0.18, -0.07, 0.31],
    gnss_bias_sigma_m: [0.09, 0.09, 0.18],
    altimeter_bias_m: 0.012,
    altimeter_bias_sigma_m: 0.004,
    gimbal_trim_rad: [0.0012, -0.0007],
    unknown_enum_values: 0,
  };
}

const channel = (c: "A" | "B" | "C", state: string, fault = "NONE", extra: Partial<VoterChannel> = {}): VoterChannel => ({
  channel: c,
  state,
  fault,
  isolated_tick: 0,
  miscompares: 0,
  omissions: 0,
  retransmissions: 0,
  rejoins: 0,
  lag_frames: 0,
  answer_time_max_us: 850,
  last_stamp_acked: 4,
  loop_overrun: false,
  loop_overruns: 0,
  planner_wait_max_us: 31_000,
  ...extra,
});

function voter(): VoterMsg {
  return {
    type: "voter",
    rx_s: 12.3,
    seq: 121,
    tick: 12_070,
    met_s: 12.07,
    channels: [
      channel("A", "LIVE"),
      channel("B", "ISOLATED", "EXITED", { isolated_tick: 9_000, lag_frames: 307 }),
      channel("C", "LIVE", "NONE", { retransmissions: 2, loop_overrun: true, loop_overruns: 1 }),
    ],
    telemetry_channel: "A",
    last_vote: "DUPLEX_AGREE",
    votes: 1207,
    no_majority_votes: 0,
    pacing: "REALTIME",
    host_overruns: 0,
    loop_overrun_mask: 4,
    unknown_enum_values: 0,
  };
}

/** The text of the HTML, tags removed. */
const text = (html: string) => html.replace(/<[^>]*>/g, " ").replace(/\s+/g, " ");

/** The text of each body row of the first table, in order. */
const bodyRows = (html: string) =>
  (html.split("<tbody>")[1] ?? "")
    .split("</tbody>")[0]
    .split("</tr>")
    .filter((r) => r.includes("<tr"))
    .map((r) => text(r).trim());

test("tones for every defined name, and UNKNOWN(n)", () => {
  assert.equal(unitTone("OK"), "ok");
  assert.equal(unitTone("SUSPECT"), "warn");
  assert.equal(unitTone("ISOLATED"), "bad");
  assert.equal(unitTone("NOT_MANAGED"), "muted");
  assert.equal(unitTone("UNKNOWN(9)"), "unknown");
  assert.equal(unitTone("toString"), "unknown");
  assert.equal(setTone("TRIPLEX"), "ok");
  assert.equal(setTone("DUPLEX"), "warn");
  assert.equal(setTone("DUPLEX_DISAGREE"), "bad");
  assert.equal(setTone("UNKNOWN(6)"), "unknown");
  assert.equal(channelTone("LIVE"), "ok");
  assert.equal(channelTone("CATCHING_UP"), "warn");
  assert.equal(channelTone("UNKNOWN(4)"), "unknown");
  assert.equal(voteTone("UNANIMOUS"), "ok");
  assert.equal(voteTone("NO_MAJORITY"), "bad");
  assert.equal(voteTone("UNKNOWN(5)"), "unknown");
});

test("Sensors view: set status, unit health, isolation, statistic, excluded, calibration, legs", () => {
  const html = sensorsHtml(health());
  const t = text(html);
  assert.match(html, /class="s3-badge t-warn">DUPLEX</);
  assert.match(html, /class="s3-badge t-bad">ISOLATED</);
  assert.match(html, /class="s3-badge t-bad">CROSS_COMPARE</);
  // Receiver B's pair is over its threshold.
  assert.match(html, /class="s3-stat hot">1.30</);
  assert.match(t, / 57 /);
  // Each receiver's row carries its own calibration offsets; other kinds none.
  const rows = bodyRows(html);
  assert.equal(rows.length, 9);
  assert.match(rows[3], /^GNSS receiver DUPLEX A OK .* 0\.12 \/ -0\.08 \/ 0\.21$/);
  assert.match(rows[4], /^B OK .* -0\.31 \/ 0\.17 \/ -0\.44$/);
  assert.match(rows[5], /^C ISOLATED CROSS_COMPARE .* 0\.19 \/ -0\.09 \/ 0\.23$/);
  for (const i of [0, 1, 2, 6, 7, 8]) assert.doesNotMatch(rows[i], /\//, `row ${i}`);
  assert.match(t, /legs \(debounced closed, qualified\) 3 of 4/);
  assert.match(html, /s3-leg t-bad" title="leg 3: open, disqualified"/);
  assert.match(html, /s3-leg t-ok" title="leg 0: closed"/);
  assert.doesNotMatch(t, /management off/);
});

test("Sensors view with management off says so", () => {
  const h = health();
  h.management_enabled = false;
  for (const k of h.kinds) {
    k.set_status = "NOT_MANAGED";
    k.units = k.units.map((u) => unit(u.unit, "NOT_MANAGED", "NONE", 0));
  }
  const html = sensorsHtml(h);
  assert.match(text(html), /Measurement management off/);
  assert.doesNotMatch(html, /class="s3-stat[ "]/, "no statistic without management");
  assert.match(html, /t-muted">NOT_MANAGED</);
});

test("Sensors view shows enum values it does not define as received", () => {
  const h = health();
  h.kinds[0].set_status = "UNKNOWN(6)";
  h.kinds[1].units[0] = unit("A", "UNKNOWN(99)", "UNKNOWN(7)");
  h.legs.push({ leg: 6, contact: true, disqualified: false, beyond_leg_count: true });
  const html = sensorsHtml(h);
  assert.match(html, /t-unknown">UNKNOWN\(6\)</);
  assert.match(html, /t-unknown">UNKNOWN\(99\)</);
  assert.match(html, /t-unknown">UNKNOWN\(7\)</);
  assert.match(html, /s3-leg t-unknown" title="leg 6: closed, not a leg"/);
});

test("statistic cell: threshold at 1, nothing when not compared", () => {
  assert.equal(statCell(unit("A", "OK", "NONE", 0.5), true).hot, false);
  assert.equal(statCell(unit("A", "OK", "NONE", 1.0), true).hot, true);
  assert.match(statCell(unit("A", "OK", "NONE", 3), true).html, /width:100%/);
  assert.match(statCell(unit("A", "OK", "NONE", 0.5), true).html, /width:25%/);
  assert.match(statCell(unit("A", "OK", "NONE", 0), true).html, /muted">-</);
  assert.match(statCell(unit("A", "ISOLATED", "IMPLAUSIBLE", 2), true).html, /muted">-</);
  assert.match(statCell(unit("A", "OK", "NONE", 0.5), false).html, /muted">-</);
});

test("Navigation block: b_p and b_h with sigmas, monitors, trim", () => {
  const t = text(navBiasHtml(health()));
  assert.match(t, /GNSS bias b_p E 0.18 ± 0.09 m/);
  assert.match(t, /GNSS bias b_p U 0.31 ± 0.18 m/);
  assert.match(t, /altimeter bias b_h 0.012 ± 0.004 m/);
  assert.match(t, /monitors GNSS_BIAS \(0x1\)/);
  assert.match(t, /gimbal trim x \/ y 1.20 \/ -0.70 mrad/);
  // A NaN trim arrives as JSON null: "-", not 0.00.
  const nan = health();
  nan.gimbal_trim_rad = [null as unknown as number, 0.001];
  assert.match(text(navBiasHtml(nan)), /gimbal trim x \/ y - \/ 1.00 mrad/);
  const h = health();
  h.monitor_flags = 0;
  h.monitors = [];
  assert.match(navBiasHtml(h), /t-ok">none</);
  h.monitor_flags = 0x11;
  h.monitors = ["GNSS_BIAS", "BIT(4)"];
  assert.match(navBiasHtml(h), /t-unknown">BIT\(4\)</);
});

test("Voter view: per channel state, reason, tick, counters; vote summary", () => {
  const html = voterHtml(voter());
  const t = text(html);
  assert.match(html, /t-warn">DUPLEX_AGREE</);
  assert.match(html, /t-bad">ISOLATED</);
  assert.match(html, /t-bad">EXITED</);
  // The isolation tick as sent: no tick rate assumed (docs/icd.md section 5).
  assert.match(t, / 9000 /);
  assert.doesNotMatch(t, /9.00 s/);
  assert.match(t, /votes 1207/);
  assert.match(t, /relaying A/);
  assert.match(t, /host overruns 0/);
  assert.match(t, /REALTIME/);
  assert.match(t, /1 \(now\)/, "C's latest cycle overran");
  assert.match(t, /850 µs/);
  assert.match(t, /31.0 ms/);
  // B's lag behind the live tick is expected once it is out: not hot.
  assert.doesNotMatch(html, /class="num hot">307</);
});

test("Voter view flags what FDIR-18 bounds, and unknown names", () => {
  const v = voter();
  v.channels[0].answer_time_max_us = 150_000;
  v.channels[2].planner_wait_max_us = 1_200_000;
  v.channels[0].lag_frames = 3;
  v.no_majority_votes = 2;
  v.last_vote = "UNKNOWN(5)";
  v.pacing = "UNKNOWN(2)";
  v.channels[1].state = "UNKNOWN(4)";
  const html = voterHtml(v);
  assert.match(html, /num hot">150.0 ms</);
  assert.match(html, /num hot">1.20 s</);
  assert.match(html, /num hot">3</);
  assert.match(html, /class="hot">2</);
  assert.match(html, /t-unknown">UNKNOWN\(5\)</);
  assert.match(html, /t-unknown">UNKNOWN\(2\)</);
  assert.match(html, /t-unknown">UNKNOWN\(4\)</);
});

test("names are escaped", () => {
  const v = voter();
  v.telemetry_channel = "<b>";
  assert.doesNotMatch(voterHtml(v), /<b><\/b>|relaying <b>/);
});

test("formatting helpers", () => {
  assert.equal(fmtUs(850), "850 µs");
  assert.equal(fmtUs(12_345), "12.3 ms");
  assert.equal(fmtUs(1_200_000), "1.20 s");
  assert.deepEqual(ageText(null), { text: "", stale: false });
  assert.deepEqual(ageText(0.3), { text: "", stale: false });
  assert.equal(ageText(2.5).stale, true);
  assert.equal(ageText(2.5).text, "stale: last 2.5 s ago");
});
