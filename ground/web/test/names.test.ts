// Name mapping for enum values the dashboard does not define (docs/icd.md
// section 7). Run with `npm test` (Node 24 strips the types).

import assert from "node:assert/strict";
import { test } from "node:test";

import {
  MODE_COLORS,
  UNKNOWN_MODE_COLOR,
  isKnownMode,
  modeColor,
  severityClass,
  unknownValue,
} from "../src/names.ts";

test("defined modes keep their colors", () => {
  assert.equal(modeColor("HOVER"), MODE_COLORS.HOVER);
  assert.equal(isKnownMode("ABORT"), true);
});

test("an undefined mode gets the fallback color and keeps its raw value", () => {
  assert.equal(isKnownMode("UNKNOWN(9)"), false);
  assert.equal(modeColor("UNKNOWN(9)"), UNKNOWN_MODE_COLOR);
  assert.equal(unknownValue("UNKNOWN(9)"), 9);
  assert.equal(unknownValue("UNKNOWN(4294967295)"), 4294967295);
  assert.equal(unknownValue("HOVER"), null);
  // Object prototype names are not modes.
  assert.equal(isKnownMode("toString"), false);
});

test("event rows of an undefined severity get the UNKNOWN class", () => {
  assert.equal(severityClass("CRITICAL"), "CRITICAL");
  assert.equal(severityClass("UNKNOWN(7)"), "UNKNOWN");
});
