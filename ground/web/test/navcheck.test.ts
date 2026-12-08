// Filter consistency verdicts and counter deltas for the navigation views.

import assert from "node:assert/strict";
import { test } from "node:test";

import { COMPONENTS, Consistency, InvalidLatch, MIN_SAMPLES, RecentDelta, WINDOW, overall } from "../src/navcheck.ts";

test("nine components; only yaw is informational", () => {
  assert.equal(COMPONENTS.length, 9);
  const info = COMPONENTS.filter((c) => c.informational);
  assert.equal(info.length, 1);
  assert.equal(info[0].vec, "attitude_rad");
  assert.equal(info[0].index, 2);
});

test("a consistent filter is judged consistent, an optimistic one is not", () => {
  const good = new Consistency();
  const bad = new Consistency();
  for (let i = 0; i < 1000; i++) {
    const err = Math.sin(i) * 0.5; // within ±0.5
    good.add(err, 0.2); // 3 sigma = 0.6
    bad.add(err, 0.05); // 3 sigma = 0.15
  }
  assert.equal(good.verdict(), "consistent");
  assert.equal(good.fraction, 1);
  assert.equal(bad.verdict(), "inconsistent");
});

test("not provided sigmas and too few samples are not judged", () => {
  const c = new Consistency();
  assert.equal(c.verdict(), "no data");
  for (let i = 0; i < 200; i++) c.add(0.1, null); // stage-1 fsw: sigma 0
  assert.equal(c.verdict(), "no sigma");
  assert.equal(c.fraction, null);
  const few = new Consistency();
  for (let i = 0; i < MIN_SAMPLES - 1; i++) few.add(0, 1);
  assert.equal(few.verdict(), "no data");
  // Yaw is never judged, even when wildly outside.
  const yaw = new Consistency();
  for (let i = 0; i < 500; i++) yaw.add(1, 0.01);
  assert.equal(yaw.verdict(true), "not judged");
});

test("the verdict covers the last WINDOW samples only", () => {
  const c = new Consistency();
  for (let i = 0; i < WINDOW; i++) c.add(1, 0.01); // all outside
  assert.equal(c.verdict(), "inconsistent");
  for (let i = 0; i < WINDOW; i++) c.add(0, 0.01); // all inside
  assert.equal(c.verdict(), "consistent");
  assert.equal(c.samples, WINDOW);
});

test("overall ignores yaw and reports the worst judged component", () => {
  assert.equal(overall(["consistent", "consistent", "not judged"]), "consistent");
  assert.equal(overall(["consistent", "marginal", "not judged"]), "marginal");
  assert.equal(overall(["inconsistent", "consistent"]), "inconsistent");
  assert.equal(overall(["no sigma", "no sigma", "not judged"]), "no sigma");
  assert.equal(overall([]), "no data");
});

test("recent deltas over a MET window, reset on a restart", () => {
  const d = new RecentDelta(10);
  for (let t = 0; t <= 30; t++) d.add(t, t < 25 ? 0 : t - 24); // rejections from 25 s
  assert.equal(d.delta, 6);
  d.add(1, 0); // fsw restarted: counters back to 0
  assert.equal(d.delta, 0);
});

test("INVALID episodes stay latched until acknowledged", () => {
  const l = new InvalidLatch();
  for (const [t, s] of [[1, "NOMINAL"], [2, "INVALID"], [3, "INVALID"], [5, "NOMINAL"], [6, "NOMINAL"]] as const) {
    l.onStatus(t, s);
  }
  assert.equal(l.active, false);
  assert.deepEqual(l.unacknowledged, [{ start: 2, end: 5 }]);
  l.onStatus(8, "INVALID");
  assert.equal(l.active, true);
  assert.equal(l.unacknowledged.length, 1);
  l.acknowledge(); // the ended one goes, the ongoing one stays
  assert.equal(l.active, true);
  assert.equal(l.unacknowledged.length, 0);
  l.onStatus(9, "DEGRADED");
  assert.deepEqual(l.unacknowledged, [{ start: 8, end: 9 }]);
  l.acknowledge();
  assert.equal(l.episodes.length, 0);
});
