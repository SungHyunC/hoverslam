// Enum names from hs-ground and their display. A value the ground station's
// build does not define arrives as "UNKNOWN(n)" (docs/icd.md section 7, open
// downlink decode); every lookup here has a fallback for it. No DOM access, so
// test/names.test.ts runs it under plain Node.

import type { FlightMode, Severity, WireName } from "./types";

export const MODE_COLORS: Record<FlightMode, string> = {
  BOOT: "#4b5563",
  IDLE: "#6b7280",
  ARMED: "#d29922",
  ASCENT: "#4ea1ff",
  HOVER: "#3fb950",
  DESCENT: "#b48cff",
  LANDED: "#8b98a5",
  ABORT: "#f85149",
  DIVERT: "#39c5cf",
  TERMINAL_DESCENT: "#db61a2",
};

/** Color for a mode the dashboard does not know (striped in the timeline). */
export const UNKNOWN_MODE_COLOR = "#e3b341";

const SEVERITIES: readonly Severity[] = ["DEBUG", "INFO", "WARNING", "ERROR", "CRITICAL"];

/** Raw wire value of an "UNKNOWN(n)" name, or null for a defined name. */
export function unknownValue(name: string): number | null {
  const m = /^UNKNOWN\((\d+)\)$/.exec(name);
  return m ? Number(m[1]) : null;
}

/** True if `mode` is one of the flight modes this dashboard defines. */
export function isKnownMode(mode: string): mode is FlightMode {
  return Object.prototype.hasOwnProperty.call(MODE_COLORS, mode);
}

/** Band and badge color for a flight mode, including undefined ones. */
export function modeColor(mode: WireName<FlightMode>): string {
  return isKnownMode(mode) ? MODE_COLORS[mode] : UNKNOWN_MODE_COLOR;
}

/** CSS class suffix for an event row: the severity, or "UNKNOWN". */
export function severityClass(severity: WireName<Severity>): Severity | "UNKNOWN" {
  return (SEVERITIES as readonly string[]).includes(severity)
    ? (severity as Severity)
    : "UNKNOWN";
}
