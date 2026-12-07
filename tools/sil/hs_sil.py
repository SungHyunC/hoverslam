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
import dataclasses
import json
import os
import queue
import re
import shlex
import signal
import statistics
import subprocess
import sys
import time
from pathlib import Path
from typing import Any, Iterable, Sequence

# Ports used by one run are port_base + {0, 1, 100, 101, 110, 180} (docs/icd.md section 2),
# so slots 200 apart never overlap.
PORT_SLOT_STRIDE = 200
EXIT_OK, EXIT_FAILED, EXIT_USAGE = 0, 1, 2

# hs-fsw prints this at exit (fsw/src/app.cpp). The runner fails a run whose
# output does not match, so a format change cannot silently drop the numbers.
_FSW_EXIT_RE = re.compile(r"^hs-fsw: exit (?P<code>-?\d+), final mode (?P<mode>\w+)\s*$", re.M)
_FSW_STATS_RE = re.compile(
    r"cycles (?P<cycles>\d+), exec time mean (?P<mean>[\d.]+) us, "
    r"p50 <= (?P<p50>\d+) us, p99 <= (?P<p99>\d+) us, p99\.9 <= (?P<p999>\d+) us, "
    r"max (?P<max>\d+) us, overruns (?P<overruns>\d+)"
)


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
class Criteria:
    """Campaign-level pass criteria on top of the simulator's own verdict."""

    max_overruns: int | None = None  # None: report overruns but do not fail on them


@dataclasses.dataclass(frozen=True)
class Tools:
    fsw: Path
    sim: Path
    scenario: Path
    sequence: Path
    vehicle: Path
    fsw_config: Path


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


def evaluate(
    spec: RunSpec,
    sim_rc: int | None,
    fsw_rc: int | None,
    summary: dict[str, Any] | None,
    fsw: dict[str, Any] | None,
    criteria: Criteria,
) -> dict[str, Any]:
    """Score one run. Pure function of the collected outputs (unit tested)."""
    failures: list[str] = []
    if sim_rc is None:
        failures.append("hs-sim timed out")
    elif sim_rc != 0:
        failures.append(f"hs-sim exit {sim_rc}")
    if fsw_rc is None:
        failures.append("hs-fsw timed out")
    elif fsw_rc != 0:
        failures.append(f"hs-fsw exit {fsw_rc}")
    if summary is None:
        failures.append("no summary.json")
    if fsw is None:
        failures.append("no execution-time statistics in hs-fsw output")

    metrics: dict[str, Any] = {}
    if summary is not None:
        verdict = summary.get("pass", {})
        failed_flags = [
            flag
            for flag in ("vehicle_intact", "touchdown_ok", "landing_position_ok", "hover_ok")
            if verdict.get(flag) is not True
        ]
        if verdict.get("pass") is not True and not failed_flags:
            failed_flags.append("pass")
        failures.extend(f"sim verdict: {flag} false" for flag in failed_flags)
        flight = summary.get("flight", {})
        settled = flight.get("hover_error_settled") or {}
        whole = flight.get("hover_error_all") or {}
        td = summary.get("touchdown") or {}
        metrics.update(
            {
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
                "propellant_used_kg": summary.get("propellant_used_kg"),
                "clamped_commands": (summary.get("clamped_throttle_commands") or 0)
                + (summary.get("clamped_gimbal_commands") or 0),
                "retransmissions": (summary.get("link") or {}).get("retransmissions"),
                "max_round_trip_us": (summary.get("link") or {}).get("max_round_trip_us"),
            }
        )
    if fsw is not None:
        metrics.update({k: v for k, v in fsw.items() if k != "exit_code"})
        if criteria.max_overruns is not None and fsw["overruns"] > criteria.max_overruns:
            failures.append(f"{fsw['overruns']} fsw overruns (limit {criteria.max_overruns})")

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
    ("propellant_used_kg", "Propellant used", "kg", "{:.1f}"),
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
    lines = [
        "# SIL hover report",
        "",
        f"**{agg['passed']} of {agg['runs']} runs passed.** "
        f"Scenario `{report['config']['scenario']}`, sequence `{report['config']['sequence']}`, "
        f"pacing afap, {report['config']['jobs']} parallel run(s), "
        f"campaign wall time {report['wall_time_s']:.1f} s.",
        "",
        "| Seed | Result | Hover err settled max / RMS | Touchdown vertical / lateral | "
        "Off pad | Propellant | fsw p50 / p99 / p99.9 / max | Overruns |",
        "|---|---|---|---|---|---|---|---|",
    ]
    for r in report["runs"]:
        m = r["metrics"]
        lines.append(
            "| {seed} | {res} | {he} | {td} | {pos} | {prop} | {ex} | {ov} |".format(
                seed=r["seed"],
                res="PASS" if r["pass"] else "**FAIL**: " + "; ".join(r["failures"]),
                he=_pair(m, "hover_error_settled_max_m", "hover_error_settled_rms_m", "{:.3f}", "m"),
                td=_pair(m, "touchdown_vertical_mps", "touchdown_lateral_mps", "{:.2f}", "m/s"),
                pos=_one(m, "touchdown_position_error_m", "{:.2f}", "m"),
                prop=_one(m, "propellant_used_kg", "{:.1f}", "kg"),
                ex=" / ".join(_one(m, k, "{:.0f}", "") for k in ("exec_p50_us", "exec_p99_us", "exec_p999_us"))
                + " / "
                + _one(m, "exec_max_us", "{:.0f}", "µs"),
                ov=_one(m, "overruns", "{:.0f}", ""),
            )
        )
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
        "scenario's distance of the pad, HOVER held for the commanded time within the "
        "scenario's altitude error)"
        + (
            f", and at most {report['config']['max_overruns']} fsw overruns."
            if report["config"]["max_overruns"] is not None
            else ". fsw overruns are reported, not scored: in afap SIL they measure the host."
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


def _stop(proc: subprocess.Popen[bytes]) -> None:
    if proc.poll() is None:
        proc.send_signal(signal.SIGINT)
        try:
            proc.wait(timeout=3)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()


def fly(spec: RunSpec, tools: Tools, port_base: int, run_dir: Path, timeout_s: float, criteria: Criteria) -> dict[str, Any]:
    """Run one hs-fsw + hs-sim pair and score it."""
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
        *spec.sim_args,
    ]
    (run_dir / "commands.txt").write_text(shlex.join(fsw_cmd) + "\n" + shlex.join(sim_cmd) + "\n", encoding="utf-8")
    with open(run_dir / "fsw.log", "wb") as fsw_log, open(run_dir / "sim.log", "wb") as sim_log:
        fsw_proc = subprocess.Popen(fsw_cmd, stdout=fsw_log, stderr=subprocess.STDOUT)
        try:
            sim_rc: int | None
            try:
                sim_rc = subprocess.run(sim_cmd, stdout=sim_log, stderr=subprocess.STDOUT, timeout=timeout_s).returncode
            except subprocess.TimeoutExpired:
                sim_rc = None
            fsw_rc: int | None
            try:
                # fsw exits after the shutdown handshake (ICD 6.4); give it a moment.
                fsw_rc = fsw_proc.wait(timeout=10 if sim_rc is not None else 0.1)
            except subprocess.TimeoutExpired:
                fsw_rc = None
        finally:
            _stop(fsw_proc)
    summary = json.loads(summary_path.read_text(encoding="utf-8")) if summary_path.exists() else None
    fsw = parse_fsw_output((run_dir / "fsw.log").read_text(encoding="utf-8", errors="replace"))
    result = evaluate(spec, sim_rc, fsw_rc, summary, fsw, criteria)
    result["port_base"] = port_base
    result["dir"] = str(run_dir)
    return result


def run_campaign(
    specs: Sequence[RunSpec],
    tools: Tools,
    out: Path,
    jobs: int,
    port_base: int,
    timeout_s: float,
    criteria: Criteria,
    log: Any = sys.stderr,
) -> dict[str, Any]:
    slots: queue.Queue[int] = queue.Queue()
    for i in range(jobs):
        slots.put(port_base + i * PORT_SLOT_STRIDE)

    def task(spec: RunSpec) -> dict[str, Any]:
        base = slots.get()
        try:
            return fly(spec, tools, base, out / spec.name, timeout_s, criteria)
        finally:
            slots.put(base)

    start = time.monotonic()
    results: dict[str, dict[str, Any]] = {}
    with concurrent.futures.ThreadPoolExecutor(max_workers=jobs) as pool:
        futures = {pool.submit(task, s): s for s in specs}
        for fut in concurrent.futures.as_completed(futures):
            r = fut.result()
            results[r["name"]] = r
            status = "PASS" if r["pass"] else "FAIL (" + "; ".join(r["failures"]) + ")"
            print(f"hs-sil: {r['name']}: {status}", file=log, flush=True)
    ordered = [results[s.name] for s in specs]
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
        },
        "host": {"platform": sys.platform, "cpus": os.cpu_count()},
        "wall_time_s": time.monotonic() - start,
        "aggregate": aggregate(ordered),
        "runs": ordered,
    }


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
    p.add_argument("--sim-arg", action="append", default=[], help="extra hs-sim argument (repeatable)")
    p.add_argument("--fsw-arg", action="append", default=[], help="extra hs-fsw argument (repeatable)")
    return p


def main(argv: Iterable[str] | None = None) -> int:
    args = _build_parser().parse_args(None if argv is None else list(argv))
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
    tools = Tools(
        fsw=args.fsw.resolve(),
        sim=args.sim.resolve(),
        scenario=args.scenario,
        sequence=args.sequence,
        vehicle=args.vehicle,
        fsw_config=args.fsw_config,
    )
    specs = [RunSpec(seed=s, sim_args=tuple(args.sim_arg), fsw_args=tuple(args.fsw_arg)) for s in seeds]
    args.out.mkdir(parents=True, exist_ok=True)
    report = run_campaign(
        specs, tools, args.out, args.jobs, args.port_base, args.timeout, Criteria(args.max_overruns)
    )
    (args.out / "report.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    md = render_markdown(report)
    (args.out / "report.md").write_text(md, encoding="utf-8")
    print(md)
    agg = report["aggregate"]
    print(f"hs-sil: {agg['passed']}/{agg['runs']} passed; report in {args.out}/report.md", file=sys.stderr)
    return EXIT_OK if agg["failed"] == 0 else EXIT_FAILED


if __name__ == "__main__":
    sys.exit(main())
