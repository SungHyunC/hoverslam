// Filter consistency verdicts and counter deltas for the navigation views.

import assert from "node:assert/strict";
import { test } from "node:test";

import {
  COMPONENTS,
  ComponentWindow,
  HOLD_S,
  MIN_SAMPLES,
  NavConsistency,
  type NavSample,
  RecentDelta,
  VerdictHold,
  WINDOW,
} from "../src/navcheck.ts";

const DT = 0.02; // 50 Hz telemetry

/** Deterministic Gauss-Markov errors (tau 4 s, unit variance), one per component. */
function errors(seed: number) {
  let s = seed >>> 0;
  const rnd = () => {
    s = (s + 0x6d2b79f5) >>> 0;
    let t = s;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
  const gauss = () => Math.sqrt(-2 * Math.log(rnd() || 1e-12)) * Math.cos(2 * Math.PI * rnd());
  const a = Math.exp(-DT / 4);
  const b = Math.sqrt(1 - a * a);
  const x = COMPONENTS.map(() => gauss());
  return () => x.map((v, i) => (x[i] = a * v + b * gauss()));
}

const sample = (met: number, status: string, e: number[], sigma: number | null): NavSample => ({
  met_s: met,
  nav_status: status,
  errors: e,
  sigmas: e.map(() => sigma),
});

test("nine components; only yaw is informational", () => {
  assert.equal(COMPONENTS.length, 9);
  const info = COMPONENTS.filter((c) => c.informational);
  assert.equal(info.length, 1);
  assert.equal(info[0].vec, "attitude_rad");
  assert.equal(info[0].index, 2);
});

test("a consistent filter stays consistent; a 1.43x optimistic one is flagged", () => {
  const good = new NavConsistency();
  const bad = new NavConsistency();
  const next = errors(7);
  let goodFlagged = 0;
  let badFlagged = 0;
  const n = 20 * 60 * 50; // 20 min
  for (let k = 0; k < n; k++) {
    const e = next();
    const g = good.add(sample(k * DT, "NOMINAL", e, 1));
    const b = bad.add(sample(k * DT, "NOMINAL", e, 0.7));
    if (g === "marginal" || g === "inconsistent") goodFlagged++;
    if (b === "marginal" || b === "inconsistent") badFlagged++;
  }
  assert.equal(goodFlagged, 0);
  assert.ok(badFlagged / n > 0.7, `optimistic flagged ${badFlagged / n}`);
});

test("no data before MIN_SAMPLES; no sigma when none is provided", () => {
  const c = new NavConsistency();
  assert.equal(c.verdict, "no data");
  for (let k = 0; k < MIN_SAMPLES - 1; k++) c.add(sample(k * DT, "NOMINAL", Array(9).fill(0), 1));
  assert.equal(c.verdict, "no data");
  c.add(sample(MIN_SAMPLES * DT, "NOMINAL", Array(9).fill(0), 1));
  assert.equal(c.verdict, "consistent");

  const none = new NavConsistency();
  for (let k = 0; k < 600; k++) none.add(sample(k * DT, "NOMINAL", Array(9).fill(0.1), null)); // stage-1 fsw
  assert.equal(none.verdict, "no sigma");
  assert.equal(none.components[0].fraction, null);
});

test("yaw is never judged, however far outside", () => {
  const c = new NavConsistency();
  for (let k = 0; k < 600; k++) {
    const e = Array(9).fill(0);
    e[8] = 1; // yaw 100 sigma off
    c.add(sample(k * DT, "NOMINAL", e, 0.01));
  }
  assert.equal(c.verdict, "consistent");
  assert.equal(c.ratio, 0);
});

test("samples outside NOMINAL/DEGRADED are not judged; leaving INVALID starts over", () => {
  // The reviewer's case: healthy, then an INVALID stretch with huge errors,
  // then NOMINAL again. The verdict after INVALID must not carry the stretch.
  const c = new NavConsistency();
  const next = errors(3);
  let t = 0;
  for (let k = 0; k < 600; k++, t += DT) c.add(sample(t, "NOMINAL", next(), 1));
  assert.equal(c.verdict, "consistent");
  for (let k = 0; k < 150; k++, t += DT) c.add(sample(t, "INVALID", Array(9).fill(50), 1));
  assert.equal(c.samples, 600, "INVALID samples are not counted");
  c.add(sample(t, "NOMINAL", next(), 1));
  t += DT;
  assert.equal(c.samples, 1, "leaving INVALID cleared the window");
  assert.equal(c.verdict, "no data");
  let flagged = 0;
  for (let k = 0; k < 1000; k++, t += DT) {
    const v = c.add(sample(t, "NOMINAL", next(), 1));
    if (v === "marginal" || v === "inconsistent") flagged++;
  }
  assert.equal(flagged, 0);
  assert.equal(c.verdict, "consistent");
  // NAV_RESET: restart() clears too.
  c.restart();
  assert.equal(c.samples, 0);
  assert.equal(c.verdict, "no data");
});

test("a downgrade shows only after it has held HOLD_S; an upgrade shows at once", () => {
  const h = new VerdictHold();
  assert.equal(h.update("consistent", 0), "consistent");
  assert.equal(h.update("marginal", 1), "consistent");
  assert.equal(h.update("marginal", 1 + HOLD_S - 0.1), "consistent");
  assert.equal(h.update("consistent", 1 + HOLD_S - 0.05), "consistent"); // excursion over
  assert.equal(h.update("inconsistent", 10), "consistent");
  assert.equal(h.update("marginal", 11), "consistent");
  assert.equal(h.update("marginal", 10 + HOLD_S), "marginal"); // held since 10
  assert.equal(h.update("consistent", 13), "consistent");
  // "no data" etc. replace the verdict at once (a restart is not a downgrade).
  assert.equal(h.update("no data", 14), "no data");
});

test("a component window keeps the last WINDOW samples", () => {
  const w = new ComponentWindow();
  for (let i = 0; i < WINDOW; i++) w.add(1, 0.01); // all outside
  assert.equal(w.fraction, 0);
  for (let i = 0; i < WINDOW; i++) w.add(0, 0.01); // all inside
  assert.equal(w.fraction, 1);
  assert.equal(w.samples, WINDOW);
  assert.equal(w.meanSquare, 0);
  w.add(0.03, 0.01);
  assert.ok(Math.abs((w.meanSquare ?? 0) - 9 / WINDOW) < 1e-9);
});

test("recent deltas over a MET window, reset on a restart", () => {
  const d = new RecentDelta(10);
  for (let t = 0; t <= 30; t++) d.add(t, t < 25 ? 0 : t - 24); // rejections from 25 s
  assert.equal(d.delta, 6);
  d.add(1, 0); // fsw restarted: counters back to 0
  assert.equal(d.delta, 0);
});
