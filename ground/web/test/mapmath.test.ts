// Divert-map geometry: bounded tracks at 50 Hz, equal-scale fit, grid steps.

import assert from "node:assert/strict";
import { test } from "node:test";

import { Track, addPoint, addTrack, emptyBox, fit, gridStep, toPx } from "../src/mapmath.ts";

test("a track keeps only points that moved and stays bounded", () => {
  const t = new Track(0.05, 100);
  // Hovering: 50 Hz samples within a few millimetres keep one point.
  for (let i = 0; i < 500; i++) t.push(1 + 0.001 * Math.sin(i), 2);
  assert.equal(t.length, 1);
  assert.deepEqual(t.head, [1 + 0.001 * Math.sin(499), 2]);
  // Moving 0.1 m per sample keeps every one, up to the cap.
  for (let i = 0; i < 1000; i++) t.push(1 + 0.1 * i, 2);
  assert.equal(t.length, 100);
  assert.equal(t.e[t.length - 1], 1 + 0.1 * 999);
  // Non-finite samples ("not provided") are ignored.
  t.push(NaN, 0);
  assert.equal(t.e[t.length - 1], 1 + 0.1 * 999);
  t.clear();
  assert.equal(t.length, 0);
  assert.equal(t.head, null);
});

test("fit keeps north up, equal scales and everything inside the margin", () => {
  const b = emptyBox();
  addPoint(b, 0, 0, 5); // launch pad with its zone
  addPoint(b, 40, 30, 5); // target pad
  const v = fit(b, 800, 400, 20);
  for (const [e, n] of [[-5, -5], [45, 35], [0, 0], [40, 30]]) {
    const [x, y] = toPx(v, e, n);
    assert.ok(x >= 19.999 && x <= 780.001 && y >= 19.999 && y <= 380.001, `${e},${n} -> ${x},${y}`);
  }
  // North is up: larger n, smaller y.
  assert.ok(toPx(v, 0, 10)[1] < toPx(v, 0, 0)[1]);
  // Same scale on both axes: 10 m east and 10 m north are as long on screen.
  const o = toPx(v, 0, 0);
  assert.equal(toPx(v, 10, 0)[0] - o[0], o[1] - toPx(v, 0, 10)[1]);
});

test("fit has a minimum span and handles an empty box", () => {
  const b = emptyBox();
  addPoint(b, 3, 4);
  const v = fit(b, 400, 400, 0, 20);
  assert.equal(v.scale, 20); // 400 px / 20 m
  const e = fit(emptyBox(), 400, 400, 0, 20);
  assert.equal(e.scale, 20);
  assert.ok(Number.isFinite(e.cx) && Number.isFinite(e.cy));
});

test("tracks extend the box including their newest point", () => {
  const t = new Track(1);
  assert.equal(t.push(0, 0), true);
  assert.equal(t.push(0.5, 0), false); // not kept (no redraw needed), but the head
  const b = emptyBox();
  addTrack(b, t);
  assert.equal(b.maxE, 0.5);
});

test("grid steps are 1, 2 or 5 times a power of ten", () => {
  assert.equal(gridStep(6, 60), 10);
  assert.equal(gridStep(20, 60), 5);
  assert.equal(gridStep(40, 60), 2);
  assert.equal(gridStep(0.5, 60), 200);
});
