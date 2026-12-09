#!/usr/bin/env python3
"""hoverslam Monte Carlo SIL: a seeded campaign of flights with dispersions and injected faults.

A campaign file (TOML, tools/sil/campaigns/) names the scenario and sequence, the number of
flights and a campaign seed, how each flight's hs-sim seed is chosen (the scenario's own
per-seed dispersions, wind and noise), and a fault model: none, or one fault per flight drawn
from a weighted list of kinds, each with an onset window and parameter ranges.

Every draw of flight k comes from a generator seeded by (campaign seed, k) alone, so flight k
is the same flight whatever the number of flights, the subset flown, the job count or the
order: `--flights k` re-flies it by itself, and the report prints that command for every
flight that did not succeed. Flights run through hs_sil.run_campaign (port slots, --jobs, a
clean stop on Ctrl-C). Each finished flight is appended to <out>/results.jsonl at once; a
rerun skips the flights already there, so an interrupted campaign resumes where it stopped.

Each flight gets one outcome class, from the simulator's truth (summary.json) and fsw's
events (OUTCOMES below); tool failures are kept apart from the vehicle outcomes and out of
the statistics' denominators. The report (<out>/results.md, results.json, summary.md) gives,
overall and per fault kind, the success fraction with its one-sided 95 % Clopper-Pearson
lower bound, the detection latency of the injected fault (onset to fsw's first matching
FAULT_RAISED event), and the failed flights with their re-fly commands. docs/sil.md,
"Monte Carlo", has the campaign format and how a new fault kind registers.

    scripts/montecarlo.sh --campaign tools/sil/campaigns/precision_nominal.toml --jobs 4
    tools/sil/montecarlo.py --campaign C.toml --fsw F --sim S --relay R [--flights 1-500]

Standard library only (Python >= 3.11, for tomllib).
"""

from __future__ import annotations

import argparse
import csv
import dataclasses
import gzip
import hashlib
import json
import math
import os
import random
import shlex
import shutil
import statistics
import sys
import time
import tomllib
from pathlib import Path
from typing import Any, Callable, Sequence

sys.path.insert(0, str(Path(__file__).resolve().parent))
import hs_sil  # noqa: E402

SCHEMA = "hoverslam.montecarlo/1"
BASELINE_SCHEMA = "hoverslam.montecarlo-baseline/1"
RESULTS_LOG = "results.jsonl"
CONFIDENCE = 0.95
# Ports: a flight with a relay uses hs-sim's base and hs-fsw's base 200 above it.
SLOT_STRIDE = hs_sil.RELAY_FSW_PORT_OFFSET + hs_sil.PORT_SLOT_STRIDE

# Outcome classes, in report order. Tool failures are not vehicle outcomes.
ON_TARGET, DEGRADED, CRASH, TIMEOUT, TOOL = "on_target", "degraded", "crash", "timeout", "tool_failure"
OUTCOMES = {
    ON_TARGET: "landed on target inside the bounds",
    DEGRADED: "landed safely, degraded (missed the bounds, aborted, fallback descent, fault raised)",
    CRASH: "hard landing or crash (vehicle lost, or touchdown outside the vehicle limits)",
    TIMEOUT: "timeout (no touchdown in the scenario's duration)",
    TOOL: "tool failure (runner, relay, telemetry or a host stall; not a vehicle outcome)",
}
VEHICLE_OUTCOMES = (ON_TARGET, DEGRADED, CRASH, TIMEOUT)


# ---------------------------------------------------------------------------------------------
# Seeded draws


class FlightRng:
    """The generator of one flight: seeded by the campaign seed and the flight number only.

    random.Random seeded with a str hashes it with SHA-512 (seed version 2), and random(),
    getrandbits() and the Mersenne Twister are fixed across Python 3 versions. Only those
    two are used, so the draws do not depend on the Python version either.
    """

    def __init__(self, campaign_seed: int, flight: int) -> None:
        self._r = random.Random(f"hoverslam-montecarlo:{campaign_seed}:{flight}")

    def uniform(self, lo: float, hi: float) -> float:
        return lo + (hi - lo) * self._r.random()

    def chance(self, p: float) -> bool:
        return self._r.random() < p

    def bits(self, n: int) -> int:
        return self._r.getrandbits(n)

    def weighted(self, weights: Sequence[float]) -> int:
        """Index drawn with probability weight / sum(weights)."""
        x = self._r.random() * sum(weights)
        acc = 0.0
        for i, w in enumerate(weights):
            acc += w
            if x < acc:
                return i
        return len(weights) - 1

    def direction(self) -> tuple[float, float, float]:
        """A unit vector uniform on the sphere (E, N, U)."""
        z = self.uniform(-1.0, 1.0)
        az = self.uniform(0.0, 2.0 * math.pi)
        r = math.sqrt(max(0.0, 1.0 - z * z))
        return (r * math.cos(az), r * math.sin(az), z)


def _q(x: float) -> float:
    """Drawn values are rounded to 1e-6 before use, so the report and the re-fly agree exactly."""
    return round(x, 6)


# ---------------------------------------------------------------------------------------------
# Fault kinds (the plug-in interface)


@dataclasses.dataclass(frozen=True)
class Injection:
    """How one drawn fault reaches the flight. Every field is optional.

    relay_args: options for hs-fsw-fault-relay (fsw/tests/fault_relay.cpp), which then sits
        between hs-sim and hs-fsw; hs_sil adds the ports and --out.
    sim_args, fsw_args: extra command-line arguments of hs-sim and hs-fsw.
    scenario_toml: TOML text appended to a copy of the scenario for this flight (for example
        a fault table of hs-sim's sensor models).
    onset_after_hover_s: the onset, from fsw's entry into HOVER. With a relay the onset MET
        comes from relay.json; otherwise onset_met_s must be set.
    onset_met_s: the onset as a mission elapsed time, for faults not tied to HOVER entry.
    """

    relay_args: tuple[str, ...] = ()
    sim_args: tuple[str, ...] = ()
    fsw_args: tuple[str, ...] = ()
    scenario_toml: str = ""
    onset_after_hover_s: float | None = None
    onset_met_s: float | None = None


@dataclasses.dataclass(frozen=True)
class FaultKind:
    """A kind of fault the campaign can draw.

    params: the ranges a campaign entry must give, in draw order (each [lo, hi]; the kind
        draws uniformly in it unless its draw function does otherwise).
    options: optional keys of the entry with their defaults.
    draw(rng, entry) -> dict: the flight's parameters (JSON-serialisable), from the entry's
        ranges. Must use only rng, so a flight is reproducible.
    inject(params) -> Injection.
    detects: fsw fault codes (FAULT_RAISED events) that count as detecting this fault;
        empty: not detectable by design, no latency is reported.
    """

    name: str
    description: str
    params: tuple[str, ...]
    draw: Callable[[FlightRng, dict[str, Any]], dict[str, Any]]
    inject: Callable[[dict[str, Any]], Injection]
    detects: tuple[str, ...] = ()
    options: tuple[tuple[str, Any], ...] = ()


FAULT_KINDS: dict[str, FaultKind] = {}


def register(kind: FaultKind) -> FaultKind:
    """Add a fault kind; campaign files name it in [[faults.kinds]] kind = "...". """
    if kind.name in FAULT_KINDS:
        raise ValueError(f"fault kind {kind.name!r} registered twice")
    FAULT_KINDS[kind.name] = kind
    return kind


def _range(entry: dict[str, Any], key: str) -> tuple[float, float]:
    lo, hi = entry[key]
    return float(lo), float(hi)


def _duration(rng: FlightRng, entry: dict[str, Any]) -> float | None:
    """A duration from the entry's range, or None (the rest of the flight) with permanent_fraction."""
    permanent = rng.chance(float(entry.get("permanent_fraction", 0.0)))
    d = _q(rng.uniform(*_range(entry, "duration_s")))
    return None if permanent else d


def _num(x: float) -> str:
    """A drawn value as an argument, at its full precision (draws are rounded to 1e-6)."""
    return f"{x:.6f}"


def _relay_duration(d: float | None) -> str:
    return "inf" if d is None else _num(d)


def _draw_receiver_jump(rng: FlightRng, entry: dict[str, Any]) -> dict[str, Any]:
    onset = _q(rng.uniform(*_range(entry, "onset_s")))
    mag = _q(rng.uniform(*_range(entry, "magnitude_m")))
    duration = _duration(rng, entry)
    u = rng.direction()
    return {"onset_s": onset, "magnitude_m": mag, "duration_s": duration,
            "offset_m": [_q(mag * c) for c in u]}


def _draw_receiver_ramp(rng: FlightRng, entry: dict[str, Any]) -> dict[str, Any]:
    onset = _q(rng.uniform(*_range(entry, "onset_s")))
    mag = _q(rng.uniform(*_range(entry, "magnitude_m")))
    ramp = _q(rng.uniform(*_range(entry, "ramp_s")))
    u = rng.direction()
    return {"onset_s": onset, "magnitude_m": mag, "ramp_s": ramp, "offset_m": [_q(mag * c) for c in u]}


def _draw_altimeter_offset(rng: FlightRng, entry: dict[str, Any]) -> dict[str, Any]:
    onset = _q(rng.uniform(*_range(entry, "onset_s")))
    mag = _q(rng.uniform(*_range(entry, "magnitude_m")))
    duration = _duration(rng, entry)
    sign = -1.0 if rng.chance(float(entry.get("negative_fraction", 0.5))) else 1.0
    return {"onset_s": onset, "magnitude_m": mag, "duration_s": duration, "offset_m": _q(sign * mag)}


def _draw_gnss_outage(rng: FlightRng, entry: dict[str, Any]) -> dict[str, Any]:
    onset = _q(rng.uniform(*_range(entry, "onset_s")))
    return {"onset_s": onset, "duration_s": _duration(rng, entry)}


def _vec(v: Sequence[float]) -> str:
    return ",".join(_num(c) for c in v)


register(FaultKind(
    name="receiver_jump",
    description="every GNSS fix in a window is off by a fixed offset (random direction)",
    params=("onset_s", "magnitude_m", "duration_s"),
    options=(("permanent_fraction", 0.0),),
    draw=_draw_receiver_jump,
    inject=lambda p: Injection(
        relay_args=("--gnss-offset", _vec(p["offset_m"]), "--duration-s", _relay_duration(p["duration_s"]),
                    "--after-hover-s", _num(p["onset_s"])),
        onset_after_hover_s=p["onset_s"]),
    detects=("NAV_INVALID", "GNSS_LOST"),
))
register(FaultKind(
    name="receiver_ramp",
    description="the GNSS offset grows linearly from zero over ramp_s, then stays (a drifting receiver)",
    params=("onset_s", "magnitude_m", "ramp_s"),
    draw=_draw_receiver_ramp,
    inject=lambda p: Injection(
        relay_args=("--gnss-offset", _vec(p["offset_m"]), "--ramp-s", _num(p["ramp_s"]), "--duration-s", "inf",
                    "--after-hover-s", _num(p["onset_s"])),
        onset_after_hover_s=p["onset_s"]),
    detects=("NAV_INVALID", "GNSS_LOST"),
))
register(FaultKind(
    name="altimeter_offset",
    description="every altimeter sample in a window reads long (or short) by a fixed offset",
    params=("onset_s", "magnitude_m", "duration_s"),
    options=(("permanent_fraction", 0.0), ("negative_fraction", 0.5)),
    draw=_draw_altimeter_offset,
    inject=lambda p: Injection(
        relay_args=("--altimeter-offset", _num(p["offset_m"]), "--duration-s", _relay_duration(p["duration_s"]),
                    "--after-hover-s", _num(p["onset_s"])),
        onset_after_hover_s=p["onset_s"]),
    detects=("NAV_INVALID", "ALTIMETER_INVALID"),
))
register(FaultKind(
    name="gnss_outage",
    description="no GNSS fix measured in a window reaches fsw",
    params=("onset_s", "duration_s"),
    options=(("permanent_fraction", 0.0),),
    draw=_draw_gnss_outage,
    inject=lambda p: Injection(
        relay_args=("--gnss-outage", "--duration-s", _relay_duration(p["duration_s"]),
                    "--after-hover-s", _num(p["onset_s"])),
        onset_after_hover_s=p["onset_s"]),
    detects=("GNSS_LOST", "NAV_INVALID"),
))


# ---------------------------------------------------------------------------------------------
# Campaign file


@dataclasses.dataclass(frozen=True)
class Campaign:
    name: str
    scenario: Path
    sequence: Path
    bounds: Path | None
    flights: int
    seed: int
    dispersions: str  # "scenario": a drawn hs-sim seed per flight; "fixed": sim_seed for every flight
    sim_seed: int | None
    faults: tuple[dict[str, Any], ...]  # [[faults.kinds]] entries; empty: no fault
    success: tuple[str, ...]
    min_success_lower_bound: float | None
    max_tool_failures: int
    timeout_s: float
    raw: dict[str, Any]
    baseline: Path | None = None  # [gate] baseline: committed outcome class of every flight


def load_campaign(path: Path) -> Campaign:
    """Parse and check a campaign file; ValueError on anything unknown or missing."""
    data = tomllib.loads(path.read_text(encoding="utf-8"))
    unknown = sorted(set(data) - {"campaign", "dispersions", "faults", "outcome", "gate"})
    if unknown:
        raise ValueError(f"unknown tables {unknown}")
    c = dict(data.get("campaign") or {})
    for key in ("name", "scenario", "sequence", "flights", "seed"):
        if key not in c:
            raise ValueError(f"[campaign] {key} missing")
    extra = sorted(set(c) - {"name", "scenario", "sequence", "bounds", "flights", "seed", "timeout_s"})
    if extra:
        raise ValueError(f"[campaign] unknown keys {extra}")
    if not (isinstance(c["flights"], int) and c["flights"] >= 1):
        raise ValueError("[campaign] flights must be a positive integer")
    if not (isinstance(c["seed"], int) and c["seed"] >= 0):
        raise ValueError("[campaign] seed must be a non-negative integer")

    d = dict(data.get("dispersions") or {"mode": "scenario"})
    mode = d.get("mode", "scenario")
    if mode not in ("scenario", "fixed") or sorted(set(d) - {"mode", "sim_seed"}):
        raise ValueError('[dispersions] mode must be "scenario" or "fixed" (with sim_seed)')
    if mode == "fixed" and not isinstance(d.get("sim_seed"), int):
        raise ValueError("[dispersions] mode = \"fixed\" needs an integer sim_seed")

    f = dict(data.get("faults") or {"model": "none"})
    model = f.get("model", "none")
    if model not in ("none", "one_per_flight") or sorted(set(f) - {"model", "kinds"}):
        raise ValueError('[faults] model must be "none" or "one_per_flight" (with [[faults.kinds]])')
    kinds = tuple(dict(k) for k in f.get("kinds", []))
    if model == "none" and kinds:
        raise ValueError('[faults] model = "none" with [[faults.kinds]]')
    if model == "one_per_flight":
        if not kinds:
            raise ValueError("[faults] one_per_flight needs at least one [[faults.kinds]]")
        for entry in kinds:
            _check_kind_entry(entry)

    o = dict(data.get("outcome") or {})
    success = tuple(o.get("success", [ON_TARGET]))
    if sorted(set(o) - {"success"}) or not success or any(s not in VEHICLE_OUTCOMES for s in success):
        raise ValueError(f"[outcome] success must list vehicle outcomes of {list(VEHICLE_OUTCOMES)}")
    g = dict(data.get("gate") or {})
    if sorted(set(g) - {"min_success_lower_bound", "max_tool_failures", "baseline"}):
        raise ValueError("[gate] keys: min_success_lower_bound, max_tool_failures, baseline")
    lb = g.get("min_success_lower_bound")
    if lb is not None and not (isinstance(lb, (int, float)) and 0.0 <= lb <= 1.0):
        raise ValueError("[gate] min_success_lower_bound must be in [0, 1]")
    return Campaign(
        name=str(c["name"]),
        scenario=Path(c["scenario"]),
        sequence=Path(c["sequence"]),
        bounds=Path(c["bounds"]) if c.get("bounds") else None,
        flights=c["flights"],
        seed=c["seed"],
        dispersions=mode,
        sim_seed=d.get("sim_seed"),
        faults=kinds,
        success=success,
        min_success_lower_bound=None if lb is None else float(lb),
        max_tool_failures=int(g.get("max_tool_failures", 0)),
        timeout_s=float(c.get("timeout_s", 120.0)),
        raw=data,
        baseline=Path(g["baseline"]) if g.get("baseline") else None,
    )


def _check_kind_entry(entry: dict[str, Any]) -> None:
    name = entry.get("kind")
    if name not in FAULT_KINDS:
        raise ValueError(f"[[faults.kinds]] unknown kind {name!r}; known: {sorted(FAULT_KINDS)}")
    kind = FAULT_KINDS[name]
    allowed = {"kind", "weight", *kind.params, *(k for k, _ in kind.options)}
    extra = sorted(set(entry) - allowed)
    if extra:
        raise ValueError(f"[[faults.kinds]] {name}: unknown keys {extra}")
    w = entry.get("weight", 1.0)
    if not (isinstance(w, (int, float)) and w > 0):
        raise ValueError(f"[[faults.kinds]] {name}: weight must be > 0")
    for p in kind.params:
        v = entry.get(p)
        if not (isinstance(v, list) and len(v) == 2 and all(isinstance(x, (int, float)) for x in v)
                and math.isfinite(v[0]) and math.isfinite(v[1]) and v[0] <= v[1]):
            raise ValueError(f"[[faults.kinds]] {name}: {p} must be [lo, hi] with lo <= hi")
    for key, _default in kind.options:
        if key in entry and not (isinstance(entry[key], (int, float)) and 0.0 <= entry[key] <= 1.0):
            raise ValueError(f"[[faults.kinds]] {name}: {key} must be in [0, 1]")


# ---------------------------------------------------------------------------------------------
# The plan: every flight's draws


def draw_flight(campaign: Campaign, flight: int) -> dict[str, Any]:
    """Flight `flight` (1-based) of the campaign: its hs-sim seed and fault. Depends only on
    the campaign seed, the dispersion mode, the fault entries and the flight number."""
    rng = FlightRng(campaign.seed, flight)
    sim_seed = 1 + rng.bits(31)  # drawn first and always, so the fault draws do not move it
    if campaign.dispersions == "fixed":
        sim_seed = int(campaign.sim_seed or 0)
    plan: dict[str, Any] = {"flight": flight, "sim_seed": sim_seed, "fault": None}
    if campaign.faults:
        entry = campaign.faults[rng.weighted([float(e.get("weight", 1.0)) for e in campaign.faults])]
        kind = FAULT_KINDS[entry["kind"]]
        merged = {**dict(kind.options), **entry}
        plan["fault"] = {"kind": kind.name, "params": kind.draw(rng, merged)}
    return plan


def injection_of(plan: dict[str, Any]) -> Injection | None:
    fault = plan.get("fault")
    return None if fault is None else FAULT_KINDS[fault["kind"]].inject(fault["params"])


def parse_flights(text: str, total: int) -> list[int]:
    flights = hs_sil.parse_seeds(text)
    bad = [k for k in flights if not 1 <= k <= total]
    if bad:
        raise ValueError(f"flights {bad[:5]} outside 1-{total}")
    return flights


# ---------------------------------------------------------------------------------------------
# Outcome classification

# hs_sil failure texts that say the tools, not the vehicle, failed.
TOOL_FAILURE_PREFIXES = (
    "runner error", "interrupted", "not run", "no summary.json", "no execution-time statistics",
    "fsw events:", "fault relay", "bounds: none for scenario", "host stall",
    "hs-fsw still running after hs-sim ended",  # the flight is over; a slow host or a tool fault
    "summary.json has a touchdown but no touchdowns",  # an hs-sim older than hs_sil
)


def classify(result: dict[str, Any], summary: dict[str, Any] | None) -> tuple[str, list[str]]:
    """(outcome, reasons) of one flight from hs_sil's result and the simulator's summary.json.

    The simulator's truth decides the vehicle classes: a loss or a touchdown outside the
    vehicle limits is a crash, no touchdown a timeout. A touchdown inside the limits is on
    target when the run passed every check (the simulator's verdict, the bounds file's
    per-run bounds and mode and fault gates on fsw's events), and degraded otherwise.
    A tool failure (no summary, a failed relay, lost telemetry events) is never a vehicle
    outcome. Nor is a host stall: campaigns fly in afap pacing, where hs-sim ends a run
    whose frame went unanswered as `host_stall`, and a run that hits the wall-clock limit
    was slowed by the host; both are tool failures, flown again by main().
    """
    failures = list(result.get("failures") or [])
    tool = [f for f in failures if f.startswith(TOOL_FAILURE_PREFIXES)]
    if summary is None:
        if "hs-sim timed out" in failures:
            return TOOL, ["host stall: hs-sim hit the wall-clock limit"] + failures
        return TOOL, failures or ["no summary.json"]
    end = (summary.get("end") or {}).get("kind")
    if end == "host_stall":
        return TOOL, tool or [f"hs-sim end: {end}"]
    if end in ("sim_error", "operator"):
        return TOOL, [f"hs-sim end: {end}"] + failures
    verdict = summary.get("pass") or {}
    td = summary.get("touchdown")
    if end == "vehicle_lost" or verdict.get("vehicle_intact") is False:
        loss = (summary.get("end") or {}).get("loss")
        return CRASH, [f"vehicle lost ({loss})" if loss else "vehicle not intact"] + failures
    if not td:
        return TIMEOUT, [f"no touchdown (hs-sim end: {end})"] + failures
    if verdict.get("touchdown_ok") is not True:
        return CRASH, ["touchdown outside the vehicle limits"] + failures
    if tool:
        return TOOL, tool
    if end == "fsw_timeout":
        return TIMEOUT, ["fsw stopped answering after touchdown"] + failures
    if not failures and result.get("pass") is True:
        return ON_TARGET, []
    return DEGRADED, failures


def detection(events: Sequence[dict[str, Any]], detects: Sequence[str], onset_met_s: float | None
              ) -> dict[str, Any]:
    """First FAULT_RAISED of a detecting fault code at or after the onset, and earlier ones (false alarms)."""
    out: dict[str, Any] = {"detected": False, "fault": None, "met_s": None, "latency_s": None, "before_onset": []}
    if onset_met_s is None or not detects:
        return out
    for e in events:
        if e.get("kind") != "FAULT_RAISED" or e.get("fault") not in detects:
            continue
        met = float(e["met_s"])
        if met + 1e-9 < onset_met_s:
            out["before_onset"].append({"fault": e["fault"], "met_s": met})
        elif not out["detected"]:
            out.update(detected=True, fault=e["fault"], met_s=met, latency_s=round(met - onset_met_s, 6))
    return out


def read_events(path: Path) -> list[dict[str, Any]]:
    if not path.is_file():
        return []
    with path.open(newline="", encoding="utf-8") as f:
        return [dict(row, met_s=float(row["met_s"])) for row in csv.DictReader(f)]


# ---------------------------------------------------------------------------------------------
# Statistics


def _betacf(a: float, b: float, x: float) -> float:
    """Continued fraction of the incomplete beta function (modified Lentz)."""
    tiny = 1e-300
    qab, qap, qam = a + b, a + 1.0, a - 1.0
    c, d = 1.0, 1.0 - qab * x / qap
    d = 1.0 / (d if abs(d) > tiny else tiny)
    h = d
    for m in range(1, 10000):
        m2 = 2 * m
        aa = m * (b - m) * x / ((qam + m2) * (a + m2))
        d = 1.0 + aa * d
        d = 1.0 / (d if abs(d) > tiny else tiny)
        c = 1.0 + aa / c
        c = c if abs(c) > tiny else tiny
        h *= d * c
        aa = -(a + m) * (qab + m) * x / ((a + m2) * (qap + m2))
        d = 1.0 + aa * d
        d = 1.0 / (d if abs(d) > tiny else tiny)
        c = 1.0 + aa / c
        c = c if abs(c) > tiny else tiny
        delta = d * c
        h *= delta
        if abs(delta - 1.0) < 1e-15:
            break
    return h


def betainc(a: float, b: float, x: float) -> float:
    """Regularized incomplete beta function I_x(a, b)."""
    if x <= 0.0:
        return 0.0
    if x >= 1.0:
        return 1.0
    ln_front = math.lgamma(a + b) - math.lgamma(a) - math.lgamma(b) + a * math.log(x) + b * math.log1p(-x)
    if x < (a + 1.0) / (a + b + 2.0):
        return math.exp(ln_front) * _betacf(a, b, x) / a
    return 1.0 - math.exp(ln_front) * _betacf(b, a, 1.0 - x) / b


def clopper_pearson_lower(k: int, n: int, confidence: float = CONFIDENCE) -> float:
    """One-sided Clopper-Pearson lower confidence bound on a success probability.

    The p with P(X >= k | n, p) = 1 - confidence, X ~ Binomial(n, p); 0 for k = 0.
    P(X >= k) = I_p(k, n - k + 1), solved by bisection (monotone in p).
    """
    if not 0 <= k <= n:
        raise ValueError(f"need 0 <= k <= n, got k={k}, n={n}")
    if n == 0 or k == 0:
        return 0.0
    alpha = 1.0 - confidence
    if k == n:
        return alpha ** (1.0 / n)
    lo, hi = 0.0, 1.0
    for _ in range(200):
        mid = 0.5 * (lo + hi)
        if betainc(k, n - k + 1, mid) < alpha:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def _quantile(values: Sequence[float], q: float) -> float:
    s = sorted(values)
    pos = q * (len(s) - 1)
    i = int(math.floor(pos))
    j = min(i + 1, len(s) - 1)
    return s[i] + (s[j] - s[i]) * (pos - i)


def group_stats(records: Sequence[dict[str, Any]], success: Sequence[str]) -> dict[str, Any]:
    counts = {o: sum(1 for r in records if r["outcome"] == o) for o in OUTCOMES}
    n = sum(counts[o] for o in VEHICLE_OUTCOMES)
    k = sum(counts[o] for o in success)
    safe = counts[ON_TARGET] + counts[DEGRADED]
    out: dict[str, Any] = {
        "flights": len(records),
        "counts": counts,
        "vehicle_flights": n,
        "successes": k,
        "success_fraction": k / n if n else None,
        "success_lower_bound": clopper_pearson_lower(k, n) if n else None,
        "safe_landings": safe,
        "safe_fraction": safe / n if n else None,
        "safe_lower_bound": clopper_pearson_lower(safe, n) if n else None,
    }
    faulted = [r for r in records if r.get("fault") and r["outcome"] != TOOL]
    if faulted:
        applied = [r for r in faulted if (r.get("injection") or {}).get("applied")]
        detectable = [r for r in applied if FAULT_KINDS[r["fault"]["kind"]].detects]
        lat = [r["detection"]["latency_s"] for r in detectable if r["detection"]["detected"]]
        out["detection"] = {
            "applied": len(applied),
            "not_applied": len(faulted) - len(applied),
            "detectable": len(detectable),
            "detected": len(lat),
            "latency_s": None if not lat else {
                "min": min(lat), "median": statistics.median(lat), "p95": _quantile(lat, 0.95), "max": max(lat)},
            "false_alarms": sum(1 for r in faulted if r["detection"]["before_onset"]),
        }
    return out


# fsw's phases of a precision landing, in report order; others (ABORT, ...) follow by name.
PHASES = ("HOVER", "DIVERT", "TERMINAL_DESCENT")


def _applied(r: dict[str, Any]) -> bool:
    return bool((r.get("injection") or {}).get("applied"))


def campaign_stats(records: Sequence[dict[str, Any]], success: Sequence[str]) -> dict[str, Any]:
    """Overall over every flight; per fault kind and per phase at onset over the flights whose
    fault was applied (touched a measurement before the first touchdown), tool failures kept
    with their kind; the faults that were not applied as a group of their own."""
    faulted = [r for r in records if r.get("fault")]
    out: dict[str, Any] = {"overall": group_stats(records, success), "per_kind": {}}
    if not faulted:
        return out
    counted = [r for r in faulted if _applied(r) or r["outcome"] == TOOL]
    not_applied = [r for r in faulted if not _applied(r) and r["outcome"] != TOOL]
    for k in sorted({r["fault"]["kind"] for r in faulted}):
        s = group_stats([r for r in counted if r["fault"]["kind"] == k], success)
        if "detection" in s:
            s["detection"]["not_applied"] = sum(1 for r in not_applied if r["fault"]["kind"] == k)
        out["per_kind"][k] = s
    applied = [r for r in faulted if _applied(r) and r["outcome"] != TOOL]
    def phase(r: dict[str, Any]) -> str:
        return str((r.get("injection") or {}).get("phase") or "unknown")

    seen = {phase(r) for r in applied}
    phases = [p for p in PHASES if p in seen] + sorted(seen - set(PHASES))
    out["per_phase"] = {p: group_stats([r for r in applied if phase(r) == p], success) for p in phases}
    out["not_applied"] = group_stats(not_applied, success)
    return out


def flights_for_bound(min_lb: float, confidence: float = CONFIDENCE) -> int:
    """The fewest flights whose lower bound can reach min_lb at all (every flight a success):
    (1 - confidence)^(1/n) >= min_lb. 299 for 0.99 at 95 %."""
    if min_lb <= 0.0:
        return 1
    if min_lb >= 1.0:
        return math.inf  # type: ignore[return-value]
    n = math.ceil(math.log(1.0 - confidence) / math.log(min_lb))
    while (1.0 - confidence) ** (1.0 / n) < min_lb:
        n += 1
    return n


def load_baseline(path: Path) -> dict[int, str]:
    """Flight number -> outcome class of a committed baseline (write_baseline's format)."""
    data = json.loads(path.read_text(encoding="utf-8"))
    if data.get("schema") != BASELINE_SCHEMA:
        raise ValueError(f"{path}: schema {data.get('schema')!r} is not {BASELINE_SCHEMA!r}")
    flights = hs_sil.parse_seeds(data["flights"])
    out = {k: data["default"] for k in flights}
    for outcome, ks in data["exceptions"].items():
        for k in ks:
            if k not in out:
                raise ValueError(f"{path}: flight {k} outside {data['flights']}")
            out[k] = outcome
    return out


def baseline_document(campaign: Campaign, records: dict[int, dict[str, Any]], flights: Sequence[int]
                      ) -> dict[str, Any]:
    """The committed baseline: the outcome class of each flight, the most common one as the default."""
    outcomes = {k: records[k]["outcome"] for k in flights}
    default = max(VEHICLE_OUTCOMES, key=lambda o: sum(1 for v in outcomes.values() if v == o))
    exceptions: dict[str, list[int]] = {}
    for k in sorted(outcomes):
        if outcomes[k] != default:
            exceptions.setdefault(outcomes[k], []).append(k)
    lo, hi = min(flights), max(flights)
    if sorted(flights) != list(range(lo, hi + 1)):
        raise ValueError("a baseline needs a contiguous range of flights")
    return {"schema": BASELINE_SCHEMA, "campaign": campaign.name, "flights": f"{lo}-{hi}",
            "default": default, "exceptions": exceptions}


def baseline_text(doc: dict[str, Any]) -> str:
    """The baseline as JSON with each class's flights on one line, for a readable diff."""
    lines = ["{"] + [f" {json.dumps(k)}: {json.dumps(v)}," for k, v in doc.items() if k != "exceptions"]
    items = [f"  {json.dumps(o)}: {json.dumps(ks)}" for o, ks in doc["exceptions"].items()]
    if items:
        lines += [' "exceptions": {', ",\n".join(items), " }"]
    else:
        lines.append(' "exceptions": {}')
    return "\n".join(lines + ["}"]) + "\n"


def baseline_changes(baseline: dict[int, str], records: dict[int, dict[str, Any]], flights: Sequence[int]
                     ) -> list[str]:
    """Every flown flight of the baseline whose class changed, a lost success first in the text.
    Tool failures are not compared (the tool-failure gate counts them)."""
    changes = []
    for k in flights:
        if k not in baseline or k not in records or records[k]["outcome"] == TOOL:
            continue
        was, now = baseline[k], records[k]["outcome"]
        if was != now:
            changes.append(f"flight {k}: {was} -> {now}")
    return changes


def gate(campaign: Campaign, stats: dict[str, Any], min_lb: float | None,
         changes: Sequence[str] = (), full: bool = True) -> tuple[list[str], list[str]]:
    """(failure texts, notes) of the campaign gate; no failures: pass.

    The lower bound is a statement about the campaign: it is judged only on the full campaign
    (full), and only when enough flights were flown for it to reach min_lb at all. A subset (a
    dispatch of 1-100, say) is gated by the per-flight baseline comparison alone; a note says
    so. Any class change against the baseline fails.
    """
    failures: list[str] = []
    notes: list[str] = []
    o = stats["overall"]
    if o["counts"][TOOL] > campaign.max_tool_failures:
        failures.append(f"{o['counts'][TOOL]} tool failure(s) > {campaign.max_tool_failures}")
    if min_lb is not None and not full:
        notes.append(f"lower-bound gate skipped: {o['flights']} flight(s) of {campaign.flights}, not the full "
                     f"campaign; a subset is gated by the per-flight baseline comparison alone"
                     + ("" if campaign.baseline else " (no baseline given: only tool failures are gated)"))
    elif min_lb is not None:
        need = flights_for_bound(min_lb)
        lb = o["success_lower_bound"]
        if o["vehicle_flights"] < need:
            notes.append(f"lower-bound gate skipped: {o['vehicle_flights']} flight(s) flown, {need} needed "
                         f"for a lower bound of {_pct(min_lb)} even with every flight a success")
        elif lb is None or lb < min_lb:
            failures.append(f"success lower bound {_pct(lb)} < {_pct(min_lb)}")
    if changes:
        lost = [c for c in changes if c.split(": ", 1)[1].split(" -> ")[0] in campaign.success
                and c.split(" -> ")[1] not in campaign.success]
        failures.append(f"{len(changes)} flight(s) changed class against the baseline"
                        + (f", {len(lost)} of them a lost success" if lost else "")
                        + ": " + "; ".join(changes[:20]) + (" ..." if len(changes) > 20 else ""))
    return failures, notes


# ---------------------------------------------------------------------------------------------
# Report


def _pct(x: float | None, digits: int = 2) -> str:
    return "n/a" if x is None else f"{100.0 * x:.{digits}f} %"


def refly_command(campaign_path: str, flight: int, port_base: int | None = None) -> str:
    ports = "" if port_base is None else f"--port-base {port_base} "
    return (f"scripts/montecarlo.sh --campaign {shlex.quote(campaign_path)} --flights {flight} "
            f"{ports}--out out/montecarlo/refly-{flight}")


def _fault_text(r: dict[str, Any]) -> str:
    f = r.get("fault")
    if not f:
        return "none"
    p = f["params"]
    parts = [f"onset {_num(p['onset_s'])} s after HOVER"]
    if "offset_m" in p:
        off = p["offset_m"]
        parts.append(f"offset {_vec(off) if isinstance(off, list) else _num(off)} m")
    if "ramp_s" in p:
        parts.append(f"ramp {_num(p['ramp_s'])} s")
    if "duration_s" in p:
        parts.append("permanent" if p["duration_s"] is None else f"for {_num(p['duration_s'])} s")
    return f"{f['kind']} ({', '.join(parts)})"


def _row(label: str, s: dict[str, Any], success: Sequence[str]) -> str:
    c = s["counts"]
    return (f"| {label} | {s['flights']} | {c[ON_TARGET]} | {c[DEGRADED]} | {c[CRASH]} | {c[TIMEOUT]} | "
            f"{c[TOOL]} | {s['successes']}/{s['vehicle_flights']} = {_pct(s['success_fraction'])} | "
            f"{_pct(s['success_lower_bound'])} | {_pct(s['safe_lower_bound'])} |")


def summary_table(report: dict[str, Any]) -> list[str]:
    """The short table for the README: one row per campaign."""
    s = report["stats"]["overall"]
    c = s["counts"]
    success = " or ".join(report["config"]["success"])
    return [
        "| Campaign | Flights | On target | Degraded | Crash | Timeout | Tool failures | "
        "Success (" + success + ") | 95 % lower bound |",
        "|---|---:|---:|---:|---:|---:|---:|---|---:|",
        f"| {report['config']['name']} | {s['flights']} | {c[ON_TARGET]} | {c[DEGRADED]} | {c[CRASH]} | "
        f"{c[TIMEOUT]} | {c[TOOL]} | {_pct(s['success_fraction'])} | {_pct(s['success_lower_bound'])} |",
    ]


def render_markdown(report: dict[str, Any]) -> str:
    cfg = report["config"]
    stats = report["stats"]
    success = cfg["success"]
    o = stats["overall"]
    lines = [
        f"# Monte Carlo SIL: {cfg['name']}",
        "",
        f"Scenario `{cfg['scenario']}`, sequence `{cfg['sequence']}`"
        + (f", bounds `{cfg['bounds']}`" if cfg["bounds"] else "")
        + f"; campaign seed {cfg['seed']}, flights {cfg['flights_flown']} of {cfg['flights']}"
        + f" ({'dispersions of the scenario, a drawn hs-sim seed per flight' if cfg['dispersions'] == 'scenario' else 'fixed hs-sim seed ' + str(cfg['sim_seed'])})"
        + f"; fault model {'none' if not cfg['faults'] else 'one fault per flight'}.",
        "",
        *([f"**Interrupted**: {report['missing']} flight(s) not flown yet; rerun the same command to resume.", ""]
          if report.get("missing") else []),
        f"**Gate: {'PASS' if not report['gate']['failures'] else 'FAIL'}**"
        + (f" ({'; '.join(report['gate']['failures'])})" if report["gate"]["failures"] else "")
        + f". Success = {' or '.join(success)}"
        + (f"; the one-sided {CONFIDENCE:.0%} Clopper-Pearson lower bound must be at least "
           f"{_pct(report['gate']['min_success_lower_bound'])}" if report["gate"]["min_success_lower_bound"] is not None
           else "")
        + f"; at most {cfg['max_tool_failures']} tool failure(s)"
        + ("; no flight may change class against the baseline" if report["gate"].get("baseline") else "") + ".",
        "",
        *[f"* {n}" for n in report["gate"].get("notes", [])],
        *([""] if report["gate"].get("notes") else []),
        *([f"{report['retried']} flight(s) were flown again after a tool failure; the last attempt counts.", ""]
          if report.get("retried") else []),
        "## Outcomes",
        "",
        "| Fault kind | Flights | On target | Degraded | Crash | Timeout | Tool failure | Success | "
        "Success, 95 % lower bound | Safe landing, 95 % lower bound |",
        "|---|---:|---:|---:|---:|---:|---:|---|---:|---:|",
        _row("**all**", o, success),
        *[_row(k, s, success) for k, s in stats["per_kind"].items()],
        *([_row("*not applied*", stats["not_applied"], success)] if stats.get("not_applied", {}).get("flights")
          else []),
        "",
        *[f"* **{k}**: {v}" for k, v in OUTCOMES.items()],
        "",
        "Success fractions and bounds exclude tool failures. Safe landing = on target or degraded."
        + (" The fault-kind rows count only the faults applied: those that touched a measurement before the "
           "first touchdown. *Not applied* (an onset after touchdown, or no measurement touched) are in the "
           "**all** row only." if stats.get("per_phase") is not None else ""),
        "",
    ]
    if stats.get("per_phase"):
        lines += [
            "## By phase at onset",
            "",
            "fsw's flight mode when the applied fault began (its last MODE_CHANGE at or before the onset).",
            "",
            "| Phase | Flights | On target | Degraded | Crash | Timeout | Tool failure | Success | "
            "Success, 95 % lower bound | Safe landing, 95 % lower bound |",
            "|---|---:|---:|---:|---:|---:|---:|---|---:|---:|",
            *[_row(p, s, success) for p, s in stats["per_phase"].items()],
            "",
        ]
    det_rows = [(k, s["detection"]) for k, s in stats["per_kind"].items() if "detection" in s]
    if det_rows:
        lines += [
            "## Fault detection",
            "",
            "Latency from the injected onset (the relay's fault start, MET) to fsw's first FAULT_RAISED "
            "of a code that detects the kind; over the flights whose fault was applied (touched a measurement "
            "before the first touchdown).",
            "",
            "| Fault kind | Detected by | Applied (not applied) | Detected | Latency min / median / p95 / max | "
            "Raised before onset |",
            "|---|---|---:|---:|---|---:|",
        ]
        for k, d in det_rows:
            lat = d["latency_s"]
            lat_text = "n/a" if lat is None else " / ".join(f"{lat[q]:.2f}" for q in ("min", "median", "p95", "max")) + " s"
            lines.append(f"| {k} | {', '.join(FAULT_KINDS[k].detects) or 'not detectable'} | "
                         f"{d['applied']} ({d['not_applied']}) | {d['detected']}/{d['detectable']} | {lat_text} | "
                         f"{d['false_alarms']} |")
        lines.append("")
    failed = [r for r in report["flights"] if r["outcome"] not in success]
    lines += [f"## Flights that did not succeed ({len(failed)})", ""]
    if not failed:
        lines += ["None.", ""]
    else:
        lines += ["| Flight | hs-sim seed | Outcome | Fault | Why | Re-fly |", "|---:|---:|---|---|---|---|"]
        for r in failed:
            why = "; ".join(r["reasons"])[:400].replace("|", "\\|") or "-"
            lines.append(f"| {r['flight']} | {r['sim_seed']} | {r['outcome']} | {_fault_text(r)} | {why} | "
                         f"`{r['refly']}` |")
        lines.append("")
    lines += [
        "## Summary for the README",
        "",
        *summary_table(report),
        "",
        f"Command: `{cfg['command']}`",
        "",
    ]
    return "\n".join(lines)


# ---------------------------------------------------------------------------------------------
# Running


def _file_digest(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for block in iter(lambda: f.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()


def campaign_digest(campaign: Campaign, files: Sequence[Path]) -> str:
    """What makes two results of flight k the same flight: the campaign without its flight
    count (a campaign can be extended), and the scenario, sequence, bounds, configuration
    and executables."""
    raw = json.loads(json.dumps(campaign.raw, default=str))
    raw.get("campaign", {}).pop("flights", None)
    raw.pop("gate", None)  # the gate judges the flights, it does not change them
    h = hashlib.sha256(json.dumps(raw, sort_keys=True).encode())
    for p in files:
        h.update(p.name.encode())
        h.update(_file_digest(p).encode())
    return h.hexdigest()[:16]


def load_finished(path: Path, digest: str) -> dict[int, dict[str, Any]]:
    """Flight number -> record of the flights already in results.jsonl (the last line per flight)."""
    done: dict[int, dict[str, Any]] = {}
    if not path.is_file():
        return done
    for n, line in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
        if not line.strip():
            continue
        try:
            rec = json.loads(line)
        except ValueError:
            continue  # a line cut by a kill: that flight is flown again
        if rec.get("digest") != digest:
            raise ValueError(f"{path}:{n} is from a different campaign, scenario or build "
                             f"(digest {rec.get('digest')} != {digest}); use --restart or another --out")
        done[int(rec["flight"])] = rec
    return done


def _append(path: Path, record: dict[str, Any]) -> None:
    with path.open("a", encoding="utf-8") as f:
        f.write(json.dumps(record, sort_keys=True) + "\n")
        f.flush()
        os.fsync(f.fileno())


# Wall-clock artefacts of the host, not of the flight: a flight with overruns is bit-identical
# to one without (docs/sil.md), so the stored records and reasons leave them out.
_HOST_FAULTS = ("LOOP_OVERRUN",)


def _metrics_subset(m: dict[str, Any]) -> dict[str, Any]:
    keys = ("landing_miss_m", "fsw_miss_m", "touchdown_vertical_mps", "touchdown_lateral_mps", "touchdown_tilt_deg",
            "touchdown_count", "final_mode", "mode_sequence", "fsw_faults_raised", "propellant_used_kg",
            "sim_time_s", "end", "touchdown_position_m")
    out = {k: m.get(k) for k in keys if k in m}
    if out.get("fsw_faults_raised"):
        out["fsw_faults_raised"] = [f for f in out["fsw_faults_raised"] if f not in _HOST_FAULTS]
    return out


def _touchdown(td: dict[str, Any] | None) -> dict[str, Any] | None:
    keys = ("met_s", "vertical_speed_mps", "lateral_speed_mps", "tilt_rad", "position_error_m")
    return None if not td else {k: td.get(k) for k in keys if td.get(k) is not None}


def touchdowns(summary: dict[str, Any] | None) -> dict[str, Any]:
    """The touchdown count, the first touchdown and the worst of summary.json.

    hs-sim lists every contact in `touchdowns` (the first armed only once the base is clear of
    the gear's compression, so a liftoff re-contact is none) and their per-field maxima in
    `touchdown_envelope`: the count is len(touchdowns), the first is touchdowns[0] and the
    worst is the envelope (its fields possibly of different contacts). An older summary has
    only the latest touchdown, which is both when there was one contact.
    """
    if not summary:
        return {"touchdown_count": None, "first_touchdown": None, "worst_touchdown": None}
    latest = summary.get("touchdown")
    contacts = summary.get("touchdowns")
    if isinstance(contacts, list):
        count: int | None = len(contacts)
        first = contacts[0] if contacts else None
    else:
        count = summary.get("touchdown_count")
        first = latest if count in (None, 1) else None
    worst = summary.get("touchdown_envelope") or (latest if count in (None, 1) and not isinstance(contacts, list)
                                                   else None)
    return {"touchdown_count": count, "first_touchdown": _touchdown(first), "worst_touchdown": _touchdown(worst)}


def phase_at(events: Sequence[dict[str, Any]], met_s: float | None, touchdown_met_s: float | None) -> str | None:
    """fsw's flight mode at `met_s` (its last MODE_CHANGE at or before), or LANDED from the
    first touchdown on (the truth's, which fsw learns a few cycles later)."""
    if met_s is None:
        return None
    if touchdown_met_s is not None and met_s >= touchdown_met_s:
        return "LANDED"
    mode = None
    for e in events:
        if e.get("kind") == "MODE_CHANGE" and float(e["met_s"]) <= met_s + 1e-9:
            mode = e.get("mode_to")
    return mode


def make_record(plan: dict[str, Any], result: dict[str, Any], campaign_path: str, digest: str,
                port_base: int | None = None) -> dict[str, Any]:
    run_dir = Path(result.get("dir") or "")
    summary = None
    summary_path = run_dir / "sim" / "summary.json"
    if result.get("dir") and summary_path.is_file():
        try:
            summary = json.loads(summary_path.read_text(encoding="utf-8"))
        except ValueError:
            summary = None
    outcome, reasons = classify(result, summary)
    rec: dict[str, Any] = {
        "schema": SCHEMA,
        "digest": digest,
        "flight": plan["flight"],
        "sim_seed": plan["sim_seed"],
        "fault": plan["fault"],
        "outcome": outcome,
        "reasons": [r for r in reasons if not any(h in r for h in _HOST_FAULTS)],
        "metrics": _metrics_subset(result.get("metrics") or {}),
        "refly": refly_command(campaign_path, plan["flight"], port_base),
    }
    rec.update(touchdowns(summary))
    if plan["fault"]:
        relay = result.get("relay") or {}
        inj = injection_of(plan)
        onset = relay.get("fault_start_met_s") if inj and inj.relay_args else (inj.onset_met_s if inj else None)
        touched = sum(int(relay.get(k) or 0) for k in ("fixes_modified", "fixes_dropped", "altimeter_modified"))
        events = read_events(run_dir / hs_sil.EVENT_LOG) if result.get("dir") else []
        td_met = (rec["first_touchdown"] or {}).get("met_s")
        phase = phase_at(events, onset, td_met)
        # Applied: the fault touched a measurement while the vehicle was still airborne. An onset
        # at or after the first touchdown cannot change the flight; such flights stay out of the
        # per-kind and per-phase statistics.
        airborne = onset is not None and (td_met is None or onset < td_met)
        rec["injection"] = {
            "hover_entry_met_s": relay.get("hover_entry_met_s"),
            "onset_met_s": onset,
            "phase": phase,
            "applied": airborne and (touched > 0 if inj and inj.relay_args else True),
            "measurements_touched": touched if inj and inj.relay_args else None,
        }
        rec["detection"] = detection(events, FAULT_KINDS[plan["fault"]["kind"]].detects, onset)
    return rec


def prune(run_dir: Path, keep_truth: bool) -> None:
    """Delete the bulky outputs of a flight: the truth log unless kept, and then gzipped."""
    truth = run_dir / "sim" / "truth.csv"
    if keep_truth and truth.is_file():
        with truth.open("rb") as src, gzip.open(truth.with_name("truth.csv.gz"), "wb", compresslevel=6) as dst:
            shutil.copyfileobj(src, dst)
    truth.unlink(missing_ok=True)


def build_specs(campaign: Campaign, plans: Sequence[dict[str, Any]], out: Path, relay: Path | None
                ) -> list[hs_sil.RunSpec]:
    specs = []
    for plan in plans:
        inj = injection_of(plan) or Injection()
        label = f"flight-{plan['flight']:05d}"
        scenario = None
        if inj.scenario_toml:
            scenario = out / "flights" / label / "scenario.toml"
            scenario.parent.mkdir(parents=True, exist_ok=True)
            scenario.write_text(campaign.scenario.read_text(encoding="utf-8") + "\n" + inj.scenario_toml + "\n",
                                encoding="utf-8")
        if inj.relay_args and relay is None:
            raise ValueError(f"flight {plan['flight']}: fault {plan['fault']['kind']} needs --relay")
        specs.append(hs_sil.RunSpec(
            seed=plan["sim_seed"], sim_args=inj.sim_args, fsw_args=inj.fsw_args, label=label, scenario=scenario,
            relay=(str(relay), *inj.relay_args) if inj.relay_args else None,
        ))
    return specs


def build_report(campaign: Campaign, campaign_path: str, records: dict[int, dict[str, Any]], wanted: Sequence[int],
                 min_lb: float | None, command: str, wall_s: float, jobs: int,
                 baseline: dict[int, str] | None = None) -> dict[str, Any]:
    flown = [records[k] for k in wanted if k in records]
    stats = campaign_stats(flown, campaign.success)
    missing = len(wanted) - len(flown)
    changes = [] if baseline is None else baseline_changes(baseline, records, wanted)
    full = set(wanted) == set(range(1, campaign.flights + 1))
    failures, notes = gate(campaign, stats, min_lb, changes, full)
    if missing:
        failures.append(f"{missing} flight(s) not flown")
    if baseline is not None:
        compared = sum(1 for k in wanted if k in baseline and k in records and records[k]["outcome"] != TOOL)
        notes.append(f"baseline `{campaign.baseline}`: {compared} flight(s) compared, {len(changes)} changed class")
    return {
        "schema": SCHEMA,
        "config": {
            "name": campaign.name,
            "campaign": campaign_path,
            "scenario": str(campaign.scenario),
            "sequence": str(campaign.sequence),
            "bounds": None if campaign.bounds is None else str(campaign.bounds),
            "seed": campaign.seed,
            "flights": campaign.flights,
            "flights_flown": len(flown),
            "dispersions": campaign.dispersions,
            "sim_seed": campaign.sim_seed,
            "faults": list(campaign.faults),
            "success": list(campaign.success),
            "max_tool_failures": campaign.max_tool_failures,
            "command": command,
            "jobs": jobs,
        },
        "host": {"platform": sys.platform, "cpus": os.cpu_count(), "python": sys.version.split()[0]},
        "wall_time_s": wall_s,
        "missing": missing,
        "retried": sum(1 for r in flown if r.get("attempt", 1) > 1),
        "gate": {"min_success_lower_bound": min_lb, "failures": failures, "notes": notes,
                 "baseline": None if campaign.baseline is None else str(campaign.baseline),
                 "baseline_changes": changes},
        "stats": stats,
        "flights": flown,
    }


def _build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("--campaign", required=True, type=Path, help="campaign file (tools/sil/campaigns/*.toml)")
    p.add_argument("--fsw", type=Path, help="hs-fsw executable")
    p.add_argument("--sim", type=Path, help="hs-sim executable")
    p.add_argument("--relay", type=Path, help="hs-fsw-fault-relay executable (campaigns with relay faults)")
    p.add_argument("--flights", help="flights to fly, e.g. 1-500 or 17 (default: all of the campaign's)")
    p.add_argument("--out", type=Path, help="output directory (default: out/montecarlo/<campaign name>)")
    p.add_argument("--jobs", type=int, default=1, help="flights in parallel (default: 1)")
    p.add_argument("--port-base", type=int, default=30000,
                   help=f"port base of slot 0; each slot takes {SLOT_STRIDE} ports (default: 30000, below the "
                        "ephemeral ranges of Linux, 32768-60999, and Windows, 49152-65535)")
    p.add_argument("--vehicle", type=Path, default=Path("config/vehicle.toml"))
    p.add_argument("--fsw-config", type=Path, default=Path("fsw/config/fsw.toml"))
    p.add_argument("--min-lower-bound", type=float, default=None,
                   help="gate: overrides the campaign's [gate] min_success_lower_bound")
    p.add_argument("--keep-truth", choices=("failed", "all", "none"), default="failed",
                   help="keep sim/truth.csv of these flights (default: failed, those that did not succeed)")
    p.add_argument("--restart", action="store_true", help="discard earlier results in --out")
    p.add_argument("--retry-tool-failures", action="store_true",
                   help="fly the tool failures already in results.jsonl again")
    p.add_argument("--tool-retries", type=int, default=3,
                   help="fly a flight that ends in a tool failure again, up to this many times (default: 3)")
    p.add_argument("--plan-only", action="store_true", help="print the flights' draws as JSON lines and exit")
    p.add_argument("--report-only", action="store_true", help="write the report from results.jsonl, fly nothing")
    p.add_argument("--baseline", type=Path, default=None,
                   help="compare every flight's class with this baseline (default: the campaign's [gate] baseline)")
    p.add_argument("--no-baseline", action="store_true", help="do not compare with a baseline")
    p.add_argument("--write-baseline", type=Path, default=None,
                   help="write the flights' classes as a new baseline here (instead of comparing)")
    return p


def main(argv: Sequence[str] | None = None) -> int:
    argv_list = sys.argv[1:] if argv is None else list(argv)
    args = _build_parser().parse_args(argv_list)
    try:
        campaign = load_campaign(args.campaign)
        wanted = parse_flights(args.flights, campaign.flights) if args.flights else list(
            range(1, campaign.flights + 1))
    except (OSError, ValueError, tomllib.TOMLDecodeError) as e:
        print(f"montecarlo: {args.campaign}: {e}", file=sys.stderr)
        return hs_sil.EXIT_USAGE
    campaign_path = args.campaign.as_posix()
    if args.baseline is not None:
        campaign = dataclasses.replace(campaign, baseline=args.baseline)
    if args.no_baseline or args.write_baseline is not None:
        campaign = dataclasses.replace(campaign, baseline=None)
    baseline = None
    if campaign.baseline is not None:
        try:
            baseline = load_baseline(campaign.baseline)
        except (OSError, ValueError, KeyError) as e:
            print(f"montecarlo: baseline {campaign.baseline}: {e}", file=sys.stderr)
            return hs_sil.EXIT_USAGE
    plans = {k: draw_flight(campaign, k) for k in wanted}
    if args.plan_only:
        for k in wanted:
            print(json.dumps(plans[k], sort_keys=True))
        return hs_sil.EXIT_OK

    needs_relay = any((injection_of(p) or Injection()).relay_args for p in plans.values())
    exes = [args.fsw, args.sim] + ([args.relay] if needs_relay else [])
    inputs = [campaign.scenario, campaign.sequence, args.vehicle, args.fsw_config] + (
        [campaign.bounds] if campaign.bounds else [])
    for path in exes + inputs:
        if path is None or not path.is_file():
            print(f"montecarlo: not found: {path} (--fsw, --sim{', --relay' if needs_relay else ''} are required)",
                  file=sys.stderr)
            return hs_sil.EXIT_USAGE
    out = args.out or Path("out/montecarlo") / campaign.name
    out.mkdir(parents=True, exist_ok=True)
    log_path = out / RESULTS_LOG
    if args.restart:
        log_path.unlink(missing_ok=True)
        shutil.rmtree(out / "flights", ignore_errors=True)
    digest = campaign_digest(campaign, inputs + exes)
    try:
        records = load_finished(log_path, digest)
    except ValueError as e:
        print(f"montecarlo: {e}", file=sys.stderr)
        return hs_sil.EXIT_USAGE
    command = hs_sil.portable_command(os.environ.get("HS_MC_COMMAND") or shlex.join(["tools/sil/montecarlo.py", *argv_list]))
    min_lb = args.min_lower_bound if args.min_lower_bound is not None else campaign.min_success_lower_bound

    todo = [k for k in wanted if k not in records or (args.retry_tool_failures and records[k]["outcome"] == TOOL)]
    started = time.monotonic()
    interrupted = False
    if todo and not args.report_only:
        if args.jobs < 1 or args.port_base < 1024 or args.port_base + args.jobs * SLOT_STRIDE > 65535:
            print("montecarlo: --jobs must be >= 1 and the port slots inside 1024-65535", file=sys.stderr)
            return hs_sil.EXIT_USAGE
        bounds = None
        if campaign.bounds:
            try:
                bounds = hs_sil.load_bounds(campaign.bounds)
            except (OSError, ValueError, TypeError) as e:
                print(f"montecarlo: bad bounds {campaign.bounds}: {e}", file=sys.stderr)
                return hs_sil.EXIT_USAGE
        if args.tool_retries < 0:
            print("montecarlo: --tool-retries must be >= 0", file=sys.stderr)
            return hs_sil.EXIT_USAGE
        tools = hs_sil.Tools(fsw=args.fsw.resolve(), sim=args.sim.resolve(), scenario=campaign.scenario,
                             sequence=campaign.sequence, vehicle=args.vehicle, fsw_config=args.fsw_config)
        relay = args.relay.resolve() if needs_relay else None
        flights_dir = out / "flights"
        criteria = hs_sil.Criteria(bounds=bounds, bounds_file=campaign.bounds, command=command)
        print(f"montecarlo: {campaign.name}: {len(todo)} flight(s) to fly, {len(wanted) - len(todo)} already done, "
              f"{args.jobs} job(s)", file=sys.stderr, flush=True)
        done_count = [0]
        attempt = [1]

        def on_result(result: dict[str, Any]) -> None:
            plan = by_label[result["name"]]
            rec = make_record(plan, result, campaign_path, digest, args.port_base)
            rec["wall_time_s"] = (result.get("metrics") or {}).get("wall_time_s")
            rec["attempt"] = attempt[0]
            _append(log_path, rec)
            records[plan["flight"]] = rec
            if result.get("dir"):
                prune(Path(result["dir"]), args.keep_truth == "all"
                      or (args.keep_truth == "failed" and rec["outcome"] not in campaign.success))
            done_count[0] += 1
            if rec["outcome"] not in campaign.success:
                print(f"montecarlo: flight {plan['flight']}: {rec['outcome']}: {'; '.join(rec['reasons'])[:300]}\n"
                      f"  re-fly: {rec['refly']}", file=sys.stderr, flush=True)
            elif done_count[0] % 50 == 0:
                print(f"montecarlo: {done_count[0]}/{len(todo)} flown", file=sys.stderr, flush=True)

        # A tool failure (a port taken by another process, say) says nothing about the vehicle,
        # and the flight is deterministic: fly it again, up to --tool-retries times.
        batch = todo
        while batch:
            specs = build_specs(campaign, [plans[k] for k in batch], out, relay)
            by_label = {s.name: plans[k] for s, k in zip(specs, batch)}
            with open(os.devnull, "w", encoding="utf-8") as quiet:
                report_h = hs_sil.run_campaign_interruptible(
                    specs, tools, flights_dir, args.jobs, args.port_base, campaign.timeout_s, criteria,
                    log=quiet, slot_stride=SLOT_STRIDE, on_result=on_result)
            interrupted = report_h["interrupted"]
            batch = [k for k in batch if k in records and records[k]["outcome"] == TOOL]
            if interrupted or attempt[0] > args.tool_retries:
                break
            if batch:
                print(f"montecarlo: flying {len(batch)} tool failure(s) again", file=sys.stderr, flush=True)
            attempt[0] += 1
    report = build_report(campaign, campaign_path, records, wanted, min_lb, command,
                          time.monotonic() - started, args.jobs, baseline)
    if args.write_baseline is not None and not interrupted:
        unusable = [k for k in wanted if k not in records or records[k]["outcome"] == TOOL]
        if unusable:
            print(f"montecarlo: no baseline written: flights {unusable[:10]} not flown or tool failures",
                  file=sys.stderr)
            return hs_sil.EXIT_FAILED
        try:
            doc = baseline_document(campaign, records, wanted)
        except ValueError as e:
            print(f"montecarlo: no baseline written: {e}", file=sys.stderr)
            return hs_sil.EXIT_USAGE
        args.write_baseline.parent.mkdir(parents=True, exist_ok=True)
        args.write_baseline.write_text(baseline_text(doc), encoding="utf-8")
        print(f"montecarlo: wrote the baseline {args.write_baseline}", file=sys.stderr)
    (out / "results.json").write_text(json.dumps(report, indent=2, default=_json_default) + "\n", encoding="utf-8")
    md = render_markdown(report)
    (out / "results.md").write_text(md, encoding="utf-8")
    (out / "summary.md").write_text("\n".join(summary_table(report)) + "\n", encoding="utf-8")
    print(md)
    o = report["stats"]["overall"]
    print(f"montecarlo: {campaign.name}: {o['successes']}/{o['vehicle_flights']} succeeded, lower bound "
          f"{_pct(o['success_lower_bound'])}, {o['counts'][TOOL]} tool failure(s); gate "
          f"{'PASS' if not report['gate']['failures'] else 'FAIL (' + '; '.join(report['gate']['failures']) + ')'}"
          f"; report in {out}/results.md", file=sys.stderr)
    if interrupted:
        return hs_sil.EXIT_INTERRUPTED
    return hs_sil.EXIT_OK if not report["gate"]["failures"] else hs_sil.EXIT_FAILED


def _json_default(o: Any) -> Any:
    if isinstance(o, Path):
        return str(o)
    raise TypeError(type(o).__name__)


if __name__ == "__main__":
    sys.exit(main())
