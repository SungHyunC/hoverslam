#!/usr/bin/env python3
"""hoverslam SIL campaign runner: fly hs-fsw against hs-sim for a list of seeds.

Each run starts one hs-fsw and one hs-sim on their own UDP port base, waits for
both, reads the simulator's summary.json and the execution-time statistics fsw
prints at exit, and scores the run. The campaign then writes report.json and
report.md and exits non-zero if any run failed.

Standard library only (Python >= 3.10), so it runs on a bare CI image.

The unit of work is a RunSpec (seed plus extra simulator and fsw arguments).
Stage 3 Monte Carlo builds on this by generating RunSpecs with dispersed
scenario files (--sim-arg=--scenario=...) and fault-injection options, and by
raising --jobs: every concurrent run gets its own port slot.

Usage (normally through scripts/sil.sh, which builds the binaries first):

    hs_sil.py --fsw build/hs-fsw --sim target/release/hs-sim --seeds 1-10 --out out/sil
"""

from __future__ import annotations

import argparse
import concurrent.futures
import csv
import dataclasses
import json
import math
import os
import queue
import re
import shlex
import shutil
import signal
import statistics
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Any, Iterable, Sequence

# Ports used by one run are port_base + {0, 1, 100, 101, 110, 180} (docs/icd.md section 2),
# so slots 200 apart never overlap.
PORT_SLOT_STRIDE = 200
EXIT_OK, EXIT_FAILED, EXIT_USAGE, EXIT_INTERRUPTED = 0, 1, 2, 130

# hs-fsw prints this at exit (fsw/src/app.cpp). The runner fails a run whose
# output does not match, so a format change cannot silently drop the numbers.
_FSW_EXIT_RE = re.compile(r"^hs-fsw: exit (?P<code>-?\d+), final mode (?P<mode>\w+)\s*$", re.M)
_FSW_STATS_RE = re.compile(
    r"cycles (?P<cycles>\d+), exec time mean (?P<mean>[\d.]+) us, "
    r"p50 <= (?P<p50>\d+) us, p99 <= (?P<p99>\d+) us, p99\.9 <= (?P<p999>\d+) us, "
    r"max (?P<max>\d+) us, overruns (?P<overruns>\d+)"
)


# Sensor replay log of a run with --record-sensors (docs/nav.md section 10.1).
SENSOR_LOG = "sensors.hssens"


@dataclasses.dataclass(frozen=True)
class RunSpec:
    """One SIL flight. Everything that varies between runs of a campaign lives here."""

    seed: int
    sim_args: tuple[str, ...] = ()
    fsw_args: tuple[str, ...] = ()

    @property
    def name(self) -> str:
        return f"seed-{self.seed:04d}"


@dataclasses.dataclass(frozen=True)
class Bounds:
    """Regression bounds of one scenario (tools/sil/precision_bounds.toml, docs/sil.md).

    Every field is optional; None leaves that quantity ungated.
    """

    target_pad_id: int | None = None  # the run must be scored against this pad
    fsw_final_mode: str | None = None  # e.g. LANDED: HARD_IMPACT leaves fsw in ABORT
    max_truth_miss_m: float | None = None  # landing.miss_distance_m
    max_guidance_miss_m: float | None = None  # |touchdown + GNSS bias - pad|
    max_touchdown_vertical_mps: float | None = None
    max_touchdown_lateral_mps: float | None = None

    @classmethod
    def from_table(cls, name: str, table: dict[str, Any]) -> "Bounds":
        fields = {f.name for f in dataclasses.fields(cls)}
        unknown = sorted(set(table) - fields - {"derivation"})
        if unknown:
            raise ValueError(f"bounds for {name!r}: unknown keys {unknown}")
        return cls(**{k: v for k, v in table.items() if k in fields})


def load_bounds(path: Path) -> dict[str, Bounds]:
    """Scenario name ([scenario] name) -> Bounds, from a TOML file of one table per scenario."""
    import tomllib  # Python >= 3.11; only --bounds needs it

    data = tomllib.loads(path.read_text(encoding="utf-8"))
    return {name: Bounds.from_table(name, table) for name, table in data.items() if isinstance(table, dict)}


def scenario_name(path: Path) -> str | None:
    """[scenario] name of a scenario file (stdlib TOML when available, else a line scan)."""
    text = path.read_text(encoding="utf-8")
    try:
        import tomllib

        return tomllib.loads(text).get("scenario", {}).get("name")
    except ImportError:
        m = re.search(r'^\[scenario\][^\[]*?^name\s*=\s*"([^"]*)"', text, re.M | re.S)
        return m[1] if m else None


@dataclasses.dataclass(frozen=True)
class Criteria:
    """Campaign-level pass criteria on top of the simulator's own verdict."""

    max_overruns: int | None = None  # None: report overruns but do not fail on them
    # Scenario name -> regression bounds. None: no bounds. A scenario missing
    # from a given table fails the run, so a renamed scenario cannot go ungated.
    bounds: dict[str, Bounds] | None = None
    bounds_file: Path | None = None  # for the report only
    command: str | None = None  # the command line that ran the campaign, for the report


@dataclasses.dataclass(frozen=True)
class Tools:
    fsw: Path
    sim: Path
    scenario: Path
    sequence: Path
    vehicle: Path
    fsw_config: Path
    record_sensors: bool = False  # hs-sim --record-sensors <run>/sim/sensors.hssens


def parse_seeds(text: str) -> list[int]:
    """'1-3,7,10-11' -> [1, 2, 3, 7, 10, 11]; order kept, duplicates rejected."""
    seeds: list[int] = []
    for part in text.split(","):
        part = part.strip()
        if not part:
            continue
        if "-" in part:
            lo_s, hi_s = part.split("-", 1)
            lo, hi = int(lo_s), int(hi_s)
            if hi < lo:
                raise ValueError(f"descending seed range {part!r}")
            seeds.extend(range(lo, hi + 1))
        else:
            seeds.append(int(part))
    if not seeds:
        raise ValueError("no seeds given")
    if any(s < 0 for s in seeds):
        raise ValueError("seeds must be non-negative")
    if len(set(seeds)) != len(seeds):
        raise ValueError("duplicate seeds")
    return seeds


def parse_fsw_output(text: str) -> dict[str, Any] | None:
    """Exit line and execution-time statistics from hs-fsw's stdout, or None if absent."""
    exit_m = _FSW_EXIT_RE.search(text)
    stats_m = _FSW_STATS_RE.search(text)
    if exit_m is None or stats_m is None:
        return None
    return {
        "exit_code": int(exit_m["code"]),
        "final_mode": exit_m["mode"],
        "cycles": int(stats_m["cycles"]),
        "exec_mean_us": float(stats_m["mean"]),
        # Histogram upper bounds: "p99 <= 46 us".
        "exec_p50_us": int(stats_m["p50"]),
        "exec_p99_us": int(stats_m["p99"]),
        "exec_p999_us": int(stats_m["p999"]),
        "exec_max_us": int(stats_m["max"]),
        "overruns": int(stats_m["overruns"]),
    }


def truth_metrics(truth_csv: Path, touchdown_tick: int | None) -> dict[str, Any]:
    """LAND_AT-to-touchdown figures from the simulator's truth.csv (empty if it has none).

    The LAND_AT time is the first row whose commanded mode is DIVERT (fsw accepted
    the LAND_AT); the propellant is the mass at the row before it minus the mass at
    the last row at or before the touchdown tick.
    """
    out: dict[str, Any] = {}
    if not truth_csv.is_file():
        return out
    prev: dict[str, str] | None = None
    land_at: dict[str, str] | None = None
    terminal_met: float | None = None
    at_touchdown: dict[str, str] | None = None
    with truth_csv.open(newline="", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            mode = int(row["mode"])
            if land_at is None and mode == MODE_DIVERT:
                land_at = prev or row
            if terminal_met is None and mode == MODE_TERMINAL_DESCENT:
                terminal_met = float(row["met_s"])
            if touchdown_tick is not None and int(row["tick"]) <= touchdown_tick:
                at_touchdown = row
            prev = row
    if land_at is not None:
        out["land_at_met_s"] = float(land_at["met_s"])
        out["mass_at_land_at_kg"] = float(land_at["mass_kg"])
        if at_touchdown is not None and int(at_touchdown["tick"]) >= int(land_at["tick"]):
            out["propellant_land_at_to_touchdown_kg"] = float(land_at["mass_kg"]) - float(at_touchdown["mass_kg"])
            out["land_at_to_touchdown_s"] = float(at_touchdown["met_s"]) - float(land_at["met_s"])
    if terminal_met is not None:
        out["terminal_descent_met_s"] = terminal_met
    return out


# ActuatorCommand.mode values in truth.csv (interface/messages.toml FlightMode).
MODE_DIVERT, MODE_TERMINAL_DESCENT = 8, 9


def guidance_miss(summary: dict[str, Any]) -> float | None:
    """|touchdown + GNSS horizontal bias - pad|: the miss guidance controls (docs/fsw/guidance.md).

    Guidance puts the estimate on the pad; the estimate carries the GNSS bias, so
    the truth touchdown is off by -bias. Without dispersions the bias is zero.
    """
    landing = summary.get("landing") or {}
    td = landing.get("touchdown_position_m")
    pad = landing.get("target_pad_position_m")
    if td is None or pad is None:
        return None
    bias = ((summary.get("dispersions") or {}).get("gnss_position_bias_m")) or [0.0, 0.0, 0.0]
    return math.hypot(td[0] + bias[0] - pad[0], td[1] + bias[1] - pad[1])


def check_bounds(bounds: Bounds, metrics: dict[str, Any]) -> list[str]:
    """Failure texts of one run against its scenario's bounds (a missing value fails)."""
    failures: list[str] = []
    if bounds.target_pad_id is not None:
        if metrics.get("target_pad_id") != bounds.target_pad_id or metrics.get("landing_scored") is not True:
            failures.append(
                f"bounds: not scored against pad {bounds.target_pad_id} "
                f"(pad {metrics.get('target_pad_id')}, scored {metrics.get('landing_scored')})"
            )
    if bounds.fsw_final_mode is not None and metrics.get("final_mode") != bounds.fsw_final_mode:
        failures.append(f"bounds: fsw final mode {metrics.get('final_mode')} (expected {bounds.fsw_final_mode})")
    for key, limit, label, unit in (
        ("landing_miss_m", bounds.max_truth_miss_m, "truth miss", "m"),
        ("guidance_miss_m", bounds.max_guidance_miss_m, "guidance-relative miss", "m"),
        ("touchdown_vertical_mps", bounds.max_touchdown_vertical_mps, "touchdown vertical speed", "m/s"),
        ("touchdown_lateral_mps", bounds.max_touchdown_lateral_mps, "touchdown lateral speed", "m/s"),
    ):
        if limit is None:
            continue
        value = metrics.get(key)
        if value is None:
            failures.append(f"bounds: no {label}")
        elif value > limit:
            failures.append(f"bounds: {label} {value:.3f} {unit} > {limit:g} {unit}")
    return failures


def evaluate(
    spec: RunSpec,
    sim_rc: int | None,
    fsw_rc: int | None,
    summary: dict[str, Any] | None,
    fsw: dict[str, Any] | None,
    criteria: Criteria,
    sim_log_tail: str = "",
    fsw_log_tail: str = "",
    truth: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Score one run. Pure function of the collected outputs (unit tested).

    sim_rc is None when hs-sim hit the wall-clock limit; fsw_rc is None when hs-fsw
    had not exited by then. The log tails (last output line) go into the failure
    text of a process that exited non-zero, so the report says why (for example
    a port already in use).
    """
    failures: list[str] = []
    if sim_rc is None:
        failures.append("hs-sim timed out")
    elif sim_rc != 0:
        failures.append(f"hs-sim exit {sim_rc}" + (f" ({sim_log_tail})" if sim_log_tail else ""))
    if fsw_rc is None:
        failures.append("hs-fsw still running after hs-sim ended")
    elif fsw_rc != 0:
        failures.append(f"hs-fsw exit {fsw_rc}" + (f" ({fsw_log_tail})" if fsw_log_tail else ""))
    if summary is None:
        failures.append("no summary.json")
    if fsw is None:
        failures.append("no execution-time statistics in hs-fsw output")

    metrics: dict[str, Any] = {}
    if summary is not None:
        verdict = summary.get("pass", {})
        failed_flags = [
            flag
            for flag in (
                "vehicle_intact",
                "touchdown_ok",
                "landing_position_ok",
                "hover_ok",
                "precision_landing_ok",
            )
            if verdict.get(flag) is not True
        ]
        if verdict.get("pass") is not True and not failed_flags:
            failed_flags.append("pass")
        failures.extend(f"sim verdict: {flag} false" for flag in failed_flags)
        flight = summary.get("flight", {})
        settled = flight.get("hover_error_settled") or {}
        whole = flight.get("hover_error_all") or {}
        td = summary.get("touchdown") or {}
        landing = summary.get("landing") or {}
        bias = (summary.get("dispersions") or {}).get("gnss_position_bias_m")
        metrics.update(
            {
                "scenario": summary.get("scenario"),
                # Touched down intact within the vehicle.toml limits and the landing
                # zone of the target pad; precision_ok adds the [pass.landing] score.
                "landed_on_target": all(
                    verdict.get(k) is True for k in ("vehicle_intact", "touchdown_ok", "landing_position_ok")
                ),
                "precision_ok": verdict.get("precision_landing_ok") is True,
                "end": (summary.get("end") or {}).get("kind"),
                "sim_time_s": summary.get("sim_time_s"),
                "wall_time_s": summary.get("wall_time_s"),
                "max_altitude_m": flight.get("max_altitude_m"),
                "hover_time_s": summary.get("hover_time_s"),
                "hover_error_settled_max_m": settled.get("max_abs_m"),
                "hover_error_settled_rms_m": settled.get("rms_m"),
                "hover_error_all_max_m": whole.get("max_abs_m"),
                "hover_max_horizontal_drift_m": flight.get("hover_max_horizontal_drift_m"),
                "touchdown_vertical_mps": td.get("vertical_speed_mps"),
                "touchdown_lateral_mps": td.get("lateral_speed_mps"),
                "touchdown_tilt_deg": _deg(td.get("tilt_rad")),
                "touchdown_position_error_m": td.get("position_error_m"),
                "touchdown_count": summary.get("touchdown_count"),
                "controller": summary.get("controller"),
                "target_pad_id": landing.get("target_pad_id"),
                "target_pad_name": landing.get("target_pad_name"),
                "landing_miss_m": landing.get("miss_distance_m"),
                "guidance_miss_m": guidance_miss(summary),
                "gnss_bias_horizontal_m": None if bias is None else math.hypot(bias[0], bias[1]),
                "touchdown_position_m": landing.get("touchdown_position_m"),
                "landing_scored": landing.get("scored"),
                "landing_score_ok": landing.get("ok"),
                "propellant_used_kg": summary.get("propellant_used_kg"),
                "clamped_commands": (summary.get("clamped_throttle_commands") or 0)
                + (summary.get("clamped_gimbal_commands") or 0),
                "retransmissions": (summary.get("link") or {}).get("retransmissions"),
                "max_round_trip_us": (summary.get("link") or {}).get("max_round_trip_us"),
            }
        )
    if truth:
        metrics.update(truth)
    if fsw is not None:
        metrics.update({k: v for k, v in fsw.items() if k != "exit_code"})
        if criteria.max_overruns is not None and fsw["overruns"] > criteria.max_overruns:
            failures.append(f"{fsw['overruns']} fsw overruns (limit {criteria.max_overruns})")
    if criteria.bounds is not None and summary is not None:
        name = summary.get("scenario")
        bounds = criteria.bounds.get(name) if isinstance(name, str) else None
        if bounds is None:
            failures.append(f"bounds: none for scenario {name!r}")
        else:
            failures.extend(check_bounds(bounds, metrics))

    return {
        "name": spec.name,
        "seed": spec.seed,
        "sim_args": list(spec.sim_args),
        "fsw_args": list(spec.fsw_args),
        "sim_exit": sim_rc,
        "fsw_exit": fsw_rc,
        "pass": not failures,
        "failures": failures,
        "metrics": metrics,
    }


def _deg(rad: float | None) -> float | None:
    return None if rad is None else rad * 57.29577951308232


# Aggregated metrics: (key, label, unit, format). Order is the report order.
AGGREGATES: tuple[tuple[str, str, str, str], ...] = (
    ("hover_error_settled_max_m", "Hover altitude error, settled, max", "m", "{:.3f}"),
    ("hover_error_settled_rms_m", "Hover altitude error, settled, RMS", "m", "{:.3f}"),
    ("hover_error_all_max_m", "Hover altitude error, whole HOVER, max", "m", "{:.3f}"),
    ("hover_time_s", "Time in HOVER", "s", "{:.2f}"),
    ("max_altitude_m", "Apex altitude", "m", "{:.3f}"),
    ("touchdown_vertical_mps", "Touchdown vertical speed", "m/s", "{:.3f}"),
    ("touchdown_lateral_mps", "Touchdown lateral speed", "m/s", "{:.3f}"),
    ("touchdown_tilt_deg", "Touchdown tilt", "deg", "{:.2f}"),
    ("touchdown_position_error_m", "Touchdown distance from pad", "m", "{:.3f}"),
    ("landing_miss_m", "Miss distance from the target pad center (truth miss)", "m", "{:.3f}"),
    ("guidance_miss_m", "Guidance-relative miss, |touchdown + GNSS bias - pad|", "m", "{:.3f}"),
    ("gnss_bias_horizontal_m", "GNSS horizontal bias (dispersion draw)", "m", "{:.3f}"),
    ("propellant_used_kg", "Propellant used", "kg", "{:.1f}"),
    ("propellant_land_at_to_touchdown_kg", "Propellant, LAND_AT to touchdown", "kg", "{:.1f}"),
    ("land_at_to_touchdown_s", "LAND_AT to touchdown", "s", "{:.2f}"),
    ("exec_mean_us", "fsw cycle time, mean", "µs", "{:.1f}"),
    ("exec_p50_us", "fsw cycle time, p50 (bin upper bound)", "µs", "{:.0f}"),
    ("exec_p99_us", "fsw cycle time, p99 (bin upper bound)", "µs", "{:.0f}"),
    ("exec_p999_us", "fsw cycle time, p99.9 (bin upper bound)", "µs", "{:.0f}"),
    ("exec_max_us", "fsw cycle time, max", "µs", "{:.0f}"),
    ("overruns", "fsw overruns (10 ms budget)", "", "{:.0f}"),
    ("retransmissions", "Lockstep retransmissions", "", "{:.0f}"),
    ("sim_time_s", "Simulated flight time", "s", "{:.2f}"),
    ("wall_time_s", "Wall time per run", "s", "{:.2f}"),
)


def aggregate(results: Sequence[dict[str, Any]]) -> dict[str, Any]:
    """min / median / max of every numeric metric over the runs that produced it."""
    stats: dict[str, Any] = {}
    for key, _label, _unit, _fmt in AGGREGATES:
        values = [r["metrics"][key] for r in results if r["metrics"].get(key) is not None]
        if values:
            stats[key] = {
                "n": len(values),
                "min": min(values),
                "median": statistics.median(values),
                "max": max(values),
            }
    passed = sum(1 for r in results if r["pass"])
    return {"runs": len(results), "passed": passed, "failed": len(results) - passed, "stats": stats}


def render_markdown(report: dict[str, Any]) -> str:
    agg = report["aggregate"]
    precision = any(r["metrics"].get("guidance_miss_m") is not None and r["metrics"].get("landing_scored")
                    for r in report["runs"])
    bounds_file = report["config"].get("bounds")
    lines = [
        "# SIL report" if precision else "# SIL hover report",
        "",
        f"**{agg['passed']} of {agg['runs']} runs passed.** "
        f"Scenario `{report['config']['scenario']}`, sequence `{report['config']['sequence']}`, "
        f"pacing afap, {report['config']['jobs']} parallel run(s), "
        f"campaign wall time {report['wall_time_s']:.1f} s.",
        "",
        *(
            ["**Interrupted** (SIGINT or SIGTERM): runs marked `interrupted` or `not run` were not scored.", ""]
            if report.get("interrupted")
            else []
        ),
        *([f"Regression bounds from `{bounds_file}` (docs/sil.md).", ""] if bounds_file else []),
        (
            "| Seed | Result | Pad | Truth / guidance-relative miss | Touchdown vertical / lateral | "
            "Propellant LAND_AT → touchdown | fsw p50 / p99 / p99.9 / max | Overruns |"
            if precision
            else "| Seed | Result | Hover err settled max / RMS | Touchdown vertical / lateral | "
            "Off pad | Propellant | fsw p50 / p99 / p99.9 / max | Overruns |"
        ),
        "|---|---|---|---|---|---|---|---|",
    ]
    for r in report["runs"]:
        m = r["metrics"]
        ex = (" / ".join(_one(m, k, "{:.0f}", "") for k in ("exec_p50_us", "exec_p99_us", "exec_p999_us"))
              + " / " + _one(m, "exec_max_us", "{:.0f}", "µs"))
        res = "PASS" if r["pass"] else "**FAIL**: " + "; ".join(r["failures"])
        td = _pair(m, "touchdown_vertical_mps", "touchdown_lateral_mps", "{:.2f}", "m/s")
        ov = _one(m, "overruns", "{:.0f}", "")
        if precision:
            cells = (r["seed"], res, m.get("target_pad_name") or "n/a",
                     _pair(m, "landing_miss_m", "guidance_miss_m", "{:.2f}", "m"), td,
                     _one(m, "propellant_land_at_to_touchdown_kg", "{:.1f}", "kg"), ex, ov)
        else:
            cells = (r["seed"], res, _pair(m, "hover_error_settled_max_m", "hover_error_settled_rms_m", "{:.3f}", "m"),
                     td, _one(m, "touchdown_position_error_m", "{:.2f}", "m"),
                     _one(m, "propellant_used_kg", "{:.1f}", "kg"), ex, ov)
        lines.append("| " + " | ".join(str(c) for c in cells) + " |")
    lines += ["", "## Over all runs", "", "| Metric | min | median | max |", "|---|---|---|---|"]
    for key, label, unit, fmt in AGGREGATES:
        s = agg["stats"].get(key)
        if s is None:
            continue
        u = f" {unit}" if unit else ""
        lines.append(f"| {label} | {fmt.format(s['min'])}{u} | {fmt.format(s['median'])}{u} | {fmt.format(s['max'])}{u} |")
    lines += [
        "",
        "Pass criteria: both processes exit 0 and the simulator's verdict passes "
        "(vehicle intact, touchdown within the `vehicle.toml` limits, landing within the "
        "scenario's distance of the target pad, HOVER held for the commanded time within the "
        "scenario's altitude error, and the precision-landing score when the scenario has "
        "`[pass.landing]`)"
        + (
            f", and at most {report['config']['max_overruns']} fsw overruns."
            if report["config"]["max_overruns"] is not None
            else ". fsw overruns are reported, not scored: in afap SIL they measure the host."
        )
        + (
            f" Each run is also held to its scenario's regression bounds in `{bounds_file}`."
            if bounds_file
            else ""
        ),
        "fsw cycle-time percentiles are upper bounds of 1 µs histogram bins, measured by "
        "hs-fsw from SensorFrame receipt to ActuatorCommand sent.",
        "",
    ]
    return "\n".join(lines)


def _one(m: dict[str, Any], key: str, fmt: str, unit: str) -> str:
    v = m.get(key)
    if v is None:
        return "n/a"
    return fmt.format(v) + (f" {unit}" if unit else "")


def _pair(m: dict[str, Any], a: str, b: str, fmt: str, unit: str) -> str:
    va, vb = m.get(a), m.get(b)
    if va is None or vb is None:
        return "n/a"
    return f"{fmt.format(va)} / {fmt.format(vb)} {unit}"


def _last_line(path: Path) -> str:
    """Last non-empty line of a log file, shortened for the report."""
    try:
        lines = [ln.strip() for ln in path.read_text(encoding="utf-8", errors="replace").splitlines() if ln.strip()]
    except OSError:
        return ""
    return lines[-1][:200] if lines else ""


class ProcessGroups:
    """Child processes of a campaign, each the leader of its own process group.

    Every hs-fsw and hs-sim starts in a new session, so stopping it signals the
    whole group: a wrapper (shell script, taskset, valgrind, a redundant-fsw
    launcher) cannot leave the real process behind. Because the children are not
    in the terminal's process group, a Ctrl-C reaches only the runner, which then
    stops them through this registry.
    """

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._live: set[subprocess.Popen[bytes]] = set()
        self.stopping = threading.Event()

    def start(self, cmd: Sequence[str], log: Any) -> subprocess.Popen[bytes]:
        with self._lock:
            if self.stopping.is_set():
                raise Interrupted()
            proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            self._live.add(proc)
            return proc

    def stop(self, proc: subprocess.Popen[bytes], grace_s: float = 3.0) -> None:
        """SIGINT to the group, SIGKILL after grace_s; also kills leftover group members.

        Returns once the whole group is gone (or after GROUP_EXIT_TIMEOUT_S), so
        an orphan cannot hold the UDP ports of the next run.
        """
        if proc.poll() is None:
            _signal_group(proc, signal.SIGINT)
            try:
                proc.wait(timeout=grace_s)
            except subprocess.TimeoutExpired:
                _signal_group(proc, signal.SIGKILL)
                proc.wait()
        # The leader may be gone while children it spawned still run.
        _signal_group(proc, signal.SIGKILL)
        # SIGKILL takes effect asynchronously: wait until the group is empty.
        if not _wait_group_gone(proc.pid, GROUP_EXIT_TIMEOUT_S):
            print(f"hs_sil: process group {proc.pid} still alive {GROUP_EXIT_TIMEOUT_S:g} s after SIGKILL",
                  file=sys.stderr)
        with self._lock:
            self._live.discard(proc)

    def stop_all(self) -> None:
        self.stopping.set()
        with self._lock:
            live = list(self._live)
        for proc in live:
            self.stop(proc, grace_s=1.0)


class Interrupted(Exception):
    """The campaign is stopping; do not start or continue a run."""


def _signal_group(proc: subprocess.Popen[bytes], sig: int) -> None:
    try:
        os.killpg(proc.pid, sig)
    except (ProcessLookupError, PermissionError):
        pass


GROUP_EXIT_TIMEOUT_S = 10.0


def _group_alive(pgid: int) -> bool:
    """True while a process of the group still runs; zombies do not count."""
    proc_dir = Path("/proc")
    if not proc_dir.is_dir():
        try:
            os.killpg(pgid, 0)
        except (ProcessLookupError, PermissionError):
            return False
        return True
    for entry in proc_dir.iterdir():
        if not entry.name.isdigit():
            continue
        try:
            stat = (entry / "stat").read_text()
        except OSError:
            continue  # exited meanwhile
        # pid (comm) state ppid pgrp ...; comm may contain spaces and parentheses.
        fields = stat[stat.rfind(")") + 2:].split()
        if len(fields) > 2 and int(fields[2]) == pgid and fields[0] not in ("Z", "X"):
            return True
    return False


def _wait_group_gone(pgid: int, timeout_s: float) -> bool:
    """Wait until no process of the group runs; False on timeout."""
    deadline = time.monotonic() + timeout_s
    while _group_alive(pgid):
        if time.monotonic() >= deadline:
            return False
        time.sleep(0.01)
    return True


def _wait(proc: subprocess.Popen[bytes], timeout_s: float, stopping: threading.Event) -> int | None:
    """Exit code, or None on timeout. Raises Interrupted if the campaign stops."""
    deadline = time.monotonic() + timeout_s
    while True:
        rc = proc.poll()
        if rc is not None:
            return rc
        if stopping.is_set():
            raise Interrupted()
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            return None
        try:
            return proc.wait(timeout=min(0.05, remaining))
        except subprocess.TimeoutExpired:
            continue


def fly(
    spec: RunSpec,
    tools: Tools,
    port_base: int,
    run_dir: Path,
    timeout_s: float,
    criteria: Criteria,
    procs: ProcessGroups | None = None,
) -> dict[str, Any]:
    """Run one hs-fsw + hs-sim pair and score it. Raises Interrupted if stopped."""
    procs = procs or ProcessGroups()
    run_dir.mkdir(parents=True, exist_ok=True)
    sim_out = run_dir / "sim"
    summary_path = sim_out / "summary.json"
    if summary_path.exists():
        summary_path.unlink()
    fsw_cmd = [
        str(tools.fsw),
        "--vehicle", str(tools.vehicle),
        "--config", str(tools.fsw_config),
        "--sequence", str(tools.sequence),
        "--port-base", str(port_base),
        *spec.fsw_args,
    ]
    sim_cmd = [
        str(tools.sim),
        "--scenario", str(tools.scenario),
        "--vehicle", str(tools.vehicle),
        "--seed", str(spec.seed),
        "--pacing", "afap",
        "--port-base", str(port_base),
        "--out-dir", str(sim_out),
        "--no-truth-udp",
        *(["--record-sensors", str(sim_out / SENSOR_LOG)] if tools.record_sensors else []),
        *spec.sim_args,
    ]
    (run_dir / "commands.txt").write_text(shlex.join(fsw_cmd) + "\n" + shlex.join(sim_cmd) + "\n", encoding="utf-8")
    with open(run_dir / "fsw.log", "wb") as fsw_log, open(run_dir / "sim.log", "wb") as sim_log:
        fsw_proc = procs.start(fsw_cmd, fsw_log)
        sim_proc: subprocess.Popen[bytes] | None = None
        try:
            sim_proc = procs.start(sim_cmd, sim_log)
            sim_rc = _wait(sim_proc, timeout_s, procs.stopping)
            # fsw exits after the shutdown handshake (ICD 6.4); give it a moment.
            fsw_rc = _wait(fsw_proc, 10.0 if sim_rc is not None else 0.1, procs.stopping)
            # A stop can end the pair before _wait sees it (hs-sim exits 0 on SIGINT).
            if procs.stopping.is_set():
                raise Interrupted()
        finally:
            if sim_proc is not None:
                procs.stop(sim_proc)
            procs.stop(fsw_proc)
    summary = json.loads(summary_path.read_text(encoding="utf-8")) if summary_path.exists() else None
    fsw = parse_fsw_output((run_dir / "fsw.log").read_text(encoding="utf-8", errors="replace"))
    truth = None
    if summary is not None:
        truth = truth_metrics(sim_out / "truth.csv", (summary.get("touchdown") or {}).get("tick"))
    result = evaluate(
        spec, sim_rc, fsw_rc, summary, fsw, criteria,
        sim_log_tail=_last_line(run_dir / "sim.log") if sim_rc not in (0, None) else "",
        fsw_log_tail=_last_line(run_dir / "fsw.log") if fsw_rc not in (0, None) else "",
        truth=truth,
    )
    result["port_base"] = port_base
    result["dir"] = str(run_dir)
    return result


def unscored(spec: RunSpec, reason: str) -> dict[str, Any]:
    """Result of a run that did not produce outputs to score (interrupted, not run, runner error)."""
    return {
        "name": spec.name,
        "seed": spec.seed,
        "sim_args": list(spec.sim_args),
        "fsw_args": list(spec.fsw_args),
        "sim_exit": None,
        "fsw_exit": None,
        "pass": False,
        "failures": [reason],
        "metrics": {},
    }


def run_campaign(
    specs: Sequence[RunSpec],
    tools: Tools,
    out: Path,
    jobs: int,
    port_base: int,
    timeout_s: float,
    criteria: Criteria,
    log: Any = sys.stderr,
    procs: ProcessGroups | None = None,
) -> dict[str, Any]:
    """Fly every spec, at most `jobs` at a time.

    Stops early when procs.stopping is set (run_campaign_interruptible sets it on
    SIGINT/SIGTERM): no new run starts, running pairs are stopped, and the report
    marks those runs "interrupted" and the rest "not run (interrupted)". An
    exception inside one run becomes a failed run ("runner error: ...").
    """
    procs = procs or ProcessGroups()
    slots: queue.Queue[int] = queue.Queue()
    for i in range(jobs):
        slots.put(port_base + i * PORT_SLOT_STRIDE)

    def task(spec: RunSpec) -> dict[str, Any]:
        if procs.stopping.is_set():
            return unscored(spec, "not run (interrupted)")
        base = slots.get()
        try:
            return fly(spec, tools, base, out / spec.name, timeout_s, criteria, procs)
        except Interrupted:
            return unscored(spec, "interrupted")
        except Exception as e:  # noqa: BLE001 - one broken run must not lose the campaign report
            return unscored(spec, f"runner error: {e!r}")
        finally:
            slots.put(base)

    start = time.monotonic()
    results: dict[str, dict[str, Any]] = {}
    pool = concurrent.futures.ThreadPoolExecutor(max_workers=jobs)
    try:
        pending = {pool.submit(task, s) for s in specs}
        while pending:
            done, pending = concurrent.futures.wait(
                pending, timeout=0.1, return_when=concurrent.futures.FIRST_COMPLETED
            )
            for fut in done:
                r = fut.result()
                results[r["name"]] = r
                status = "PASS" if r["pass"] else "FAIL (" + "; ".join(r["failures"]) + ")"
                print(f"hs-sil: {r['name']}: {status}", file=log, flush=True)
            if procs.stopping.is_set():
                procs.stop_all()
    except BaseException:
        procs.stopping.set()  # e.g. KeyboardInterrupt without run_campaign_interruptible
        raise
    finally:
        if procs.stopping.is_set():
            procs.stop_all()
        pool.shutdown(wait=True, cancel_futures=True)
    interrupted = procs.stopping.is_set()
    ordered = [results.get(s.name) or unscored(s, "not run (interrupted)") for s in specs]
    return {
        "schema": "hoverslam.sil-report/1",
        "config": {
            "fsw": str(tools.fsw),
            "sim": str(tools.sim),
            "scenario": str(tools.scenario),
            "sequence": str(tools.sequence),
            "vehicle": str(tools.vehicle),
            "fsw_config": str(tools.fsw_config),
            "seeds": [s.seed for s in specs],
            "jobs": jobs,
            "timeout_s": timeout_s,
            "max_overruns": criteria.max_overruns,
            "bounds": None if criteria.bounds is None else str(criteria.bounds_file or ""),
            "bounds_table": None if criteria.bounds is None else {
                k: dataclasses.asdict(v) for k, v in criteria.bounds.items()
            },
            "command": criteria.command,
        },
        "host": {"platform": sys.platform, "cpus": os.cpu_count()},
        "interrupted": interrupted,
        "wall_time_s": time.monotonic() - start,
        "aggregate": aggregate(ordered),
        "runs": ordered,
    }


def run_campaign_interruptible(*args: Any, **kwargs: Any) -> dict[str, Any]:
    """run_campaign with SIGINT and SIGTERM turned into a clean stop (main thread only)."""
    procs = ProcessGroups()

    def on_signal(signum: int, _frame: Any) -> None:
        if not procs.stopping.is_set():
            print(f"hs-sil: {signal.Signals(signum).name}: stopping the campaign", file=sys.stderr, flush=True)
        procs.stopping.set()

    previous = {sig: signal.signal(sig, on_signal) for sig in (signal.SIGINT, signal.SIGTERM)}
    try:
        return run_campaign(*args, procs=procs, **kwargs)
    finally:
        for sig, handler in previous.items():
            signal.signal(sig, handler)


def _remove_stale_runs(out: Path, specs: Sequence[RunSpec]) -> None:
    """Delete seed-* directories of an earlier campaign that this one will not write."""
    keep = {s.name for s in specs}
    for d in sorted(out.glob("seed-*")):
        if d.is_dir() and d.name not in keep and (d / "commands.txt").is_file():
            shutil.rmtree(d)
            print(f"hs-sil: removed stale {d}", file=sys.stderr)


def _build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("--fsw", required=True, type=Path, help="hs-fsw executable")
    p.add_argument("--sim", required=True, type=Path, help="hs-sim executable")
    p.add_argument("--seeds", default="1", help="seed list, e.g. 1-10 or 1,7,42 (default: 1)")
    p.add_argument("--scenario", type=Path, default=Path("sim/scenarios/hover.toml"))
    p.add_argument("--sequence", type=Path, default=Path("config/sequences/hover_demo.toml"))
    p.add_argument("--vehicle", type=Path, default=Path("config/vehicle.toml"))
    p.add_argument("--fsw-config", type=Path, default=Path("fsw/config/fsw.toml"))
    p.add_argument("--out", type=Path, default=Path("out/sil"), help="output directory (default: out/sil)")
    p.add_argument("--jobs", type=int, default=1, help="parallel runs, each on its own port slot (default: 1)")
    p.add_argument("--port-base", type=int, default=41000, help="port base of slot 0 (default: 41000)")
    p.add_argument("--timeout", type=float, default=120.0, help="wall-clock limit per run [s] (default: 120)")
    p.add_argument("--max-overruns", type=int, default=None, help="fail a run with more fsw overruns than this")
    p.add_argument(
        "--bounds",
        type=Path,
        default=None,
        help="regression bounds per scenario name, e.g. tools/sil/precision_bounds.toml (docs/sil.md)",
    )
    p.add_argument("--sim-arg", action="append", default=[], help="extra hs-sim argument (repeatable)")
    p.add_argument("--fsw-arg", action="append", default=[], help="extra hs-fsw argument (repeatable)")
    p.add_argument(
        "--record-sensors",
        action="store_true",
        help=f"record each run's SensorFrames to <run>/sim/{SENSOR_LOG} (tools/nav/check_flight.py)",
    )
    return p


def main(argv: Iterable[str] | None = None) -> int:
    argv_list = sys.argv[1:] if argv is None else list(argv)
    args = _build_parser().parse_args(argv_list)
    try:
        seeds = parse_seeds(args.seeds)
    except ValueError as e:
        print(f"hs-sil: bad --seeds: {e}", file=sys.stderr)
        return EXIT_USAGE
    if args.jobs < 1:
        print("hs-sil: --jobs must be >= 1", file=sys.stderr)
        return EXIT_USAGE
    if args.port_base < 1024 or args.port_base + args.jobs * PORT_SLOT_STRIDE > 65535:
        print("hs-sil: port slots out of range", file=sys.stderr)
        return EXIT_USAGE
    for path in (args.fsw, args.sim, args.scenario, args.sequence, args.vehicle, args.fsw_config):
        if not path.is_file():
            print(f"hs-sil: not found: {path}", file=sys.stderr)
            return EXIT_USAGE
    for path in (args.fsw, args.sim):
        if not os.access(path, os.X_OK):
            print(f"hs-sil: not executable: {path}", file=sys.stderr)
            return EXIT_USAGE
    tools = Tools(
        fsw=args.fsw.resolve(),
        sim=args.sim.resolve(),
        scenario=args.scenario,
        sequence=args.sequence,
        vehicle=args.vehicle,
        fsw_config=args.fsw_config,
        record_sensors=args.record_sensors,
    )
    bounds = None
    if args.bounds is not None:
        try:
            bounds = load_bounds(args.bounds)
        except (OSError, ValueError, TypeError, ImportError) as e:
            print(f"hs-sil: bad --bounds {args.bounds}: {e}", file=sys.stderr)
            return EXIT_USAGE
        name = scenario_name(args.scenario)
        if name not in bounds:
            print(f"hs-sil: {args.bounds} has no bounds for scenario {name!r}", file=sys.stderr)
            return EXIT_USAGE
    specs = [RunSpec(seed=s, sim_args=tuple(args.sim_arg), fsw_args=tuple(args.fsw_arg)) for s in seeds]
    args.out.mkdir(parents=True, exist_ok=True)
    _remove_stale_runs(args.out, specs)
    criteria = Criteria(
        args.max_overruns, bounds=bounds, bounds_file=args.bounds,
        command=os.environ.get("HS_SIL_COMMAND") or shlex.join(["tools/sil/hs_sil.py", *argv_list]),
    )
    report = run_campaign_interruptible(
        specs, tools, args.out, args.jobs, args.port_base, args.timeout, criteria
    )
    (args.out / "report.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    md = render_markdown(report)
    (args.out / "report.md").write_text(md, encoding="utf-8")
    print(md)
    agg = report["aggregate"]
    print(f"hs-sil: {agg['passed']}/{agg['runs']} passed; report in {args.out}/report.md", file=sys.stderr)
    if report["interrupted"]:
        return EXIT_INTERRUPTED
    return EXIT_OK if agg["failed"] == 0 else EXIT_FAILED


if __name__ == "__main__":
    sys.exit(main())
