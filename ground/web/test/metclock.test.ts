// Chart time stays monotonic across reordering and MET resets (review of
// PR #2: the charts broke when fsw/sim restarted under a running station).

import assert from "node:assert/strict";
import { test } from "node:test";

import { MetClock, type MetVerdict } from "../src/metclock.ts";

function feed(rows: [number, number][]): MetVerdict[] {
  const c = new MetClock();
  return rows.map(([rx, met]) => c.next(rx, met));
}

test("in-order states are appended", () => {
  assert.deepEqual(feed([[0, 10], [0.02, 10.02], [0.04, 10.04]]), ["append", "append", "append"]);
});

test("backlog overlap (same rx) and reordered states are skipped", () => {
  assert.deepEqual(
    feed([[1, 10], [1, 10], [1.02, 10.04], [1.04, 10.02], [1.06, 10.06]]),
    ["append", "skip", "append", "skip", "append"],
  );
});

test("a MET reset restarts the charts, then appends again", () => {
  // The sim restarts while the station keeps running: MET 42 s -> 0 s.
  assert.deepEqual(
    feed([[50, 42], [50.02, 42.02], [51, 0], [51.02, 0.02], [51.04, 0.04]]),
    ["append", "append", "reset", "append", "append"],
  );
});

test("after clear() everything starts over", () => {
  const c = new MetClock();
  assert.equal(c.next(5, 5), "append");
  c.clear();
  assert.equal(c.next(1, 1), "append");
});
