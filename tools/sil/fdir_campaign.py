#!/usr/bin/env python3
"""Stage-3 Monte Carlo campaigns (docs/fdir.md section 7): seeded fault campaigns judged by the
outcome classes of section 7.2, with phase-first onsets.

A campaign file (tools/sil/campaigns/stage3/fdir_*.toml) names its type, its missions, its faults and
its gate:

    sensor   one airborne single fault per flight from the catalogue cases (S1-S8, S10-S12,
             L1-L4 of sim/scenarios/faults/cases.toml), the case uniform, the unit uniform
             (FDIR-23)
    second   S13, S14, or two single faults drawn in turn, on flights 1, 2, 3 (mod 3): a
             third each; the units drawn; the second single fault after the first's isolation:
             the same case on another unit, or a case of another kind (FDIR-24)
    pad      S9 and L5 on alternate flights, the unit drawn: LAUNCH must be refused
    drift    C1 with a drawn rate, direction and onset, on the 60 s hover (FDIR-10, reported)
    relay    one stage-2 relay fault (R2-R6: montecarlo.py's relay kinds) per flight, through
             hs-fsw-fault-relay (FDIR-13)
    control  no fault: no isolation and no stage-3 fault in any flight (FDIR-4)

**Onsets cover every phase** (section 7.1). Each flight draws its phase uniformly from the
campaign's list (ASCENT/HOVER, DIVERT, TERMINAL_DESCENT, LAST_2S, DESCENT, ABORT), then a
fraction u in [0, 1). The runner first flies the fault-free flight of the flight's mission and
hs-sim seed (the reference, kept in <out>/reference.jsonl), takes the phase's span from it and
sets the onset u of the way into that span, counted from the entry of the mode that opens it
(hs-sim's fault trigger `after = MODE`, the relay's --after-mode). DESCENT flies the hover
mission, ABORT the abort mission (a ground ABORT 4 s into DIVERT), the others a landing
mission drawn by weight. LAST_2S is the last 2 s before the reference's first touchdown.
Each record keeps the phase drawn, so the results split by phase.

Every draw of flight k comes from a generator seeded by (campaign seed, k) alone
(montecarlo.FlightRng), and the reference flight is deterministic, so `--flights k` re-flies
flight k by itself. Finished flights are appended to <out>/results.jsonl; a rerun resumes.
`--flights A-B` flies a shard; `--merge DIR ...` with `--report-only` reports on the shards'
results together (the weekly workflow).

With management on (fsw flies config/nav.toml with [management] enabled = true), hs-sim
records the frames it sends and fsw's nav replay (hs-fsw-nav-replay) replays them with
management on: its isolations are the flight's (FDIR-2), with their MET. The detection latency
of a fault is its onset (summary.json "faults") to the first isolation of the faulted unit, or
to LEG_SENSOR_FAULT / TOUCHDOWN_DISAGREE for the legs.

    scripts/fdir-campaign.sh --campaign tools/sil/campaigns/stage3/fdir_sensor_faults.toml --jobs 4
    tools/sil/fdir_campaign.py --campaign C.toml --fsw F --sim S --replay R [--relay R] ...

Standard library only (Python >= 3.11).
"""

from __future__ import annotations

import argparse
import csv
import dataclasses
import functools
import hashlib
import json
import math
import os
import shlex
import shutil
import statistics
import sys
import time
import tomllib
from pathlib import Path
from typing import Any, Sequence

sys.path.insert(0, str(Path(__file__).resolve().parent))
import fdir_classes as fc  # noqa: E402
import hs_sil  # noqa: E402
import montecarlo as mc  # noqa: E402

SCHEMA = "hoverslam.fdir-campaign/1"
HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
CATALOGUE = ROOT / "sim/scenarios/faults/cases.toml"
FAULT_DIR = CATALOGUE.parent
RESULTS_LOG = "results.jsonl"
REFERENCE_LOG = "reference.jsonl"

TYPES = ("sensor", "second", "pad", "drift", "relay", "control")
PHASES = ("ASCENT/HOVER", "DIVERT", "TERMINAL_DESCENT", "LAST_2S", "DESCENT", "ABORT")
ROLE_OF_PHASE = {"DESCENT": "hover", "ABORT": "abort"}  # every other phase: a landing mission
LAST_S = 2.0  # LAST_2S: the last this many seconds before the first touchdown
# Phase spans [s] when the reference flight lacks the mode that bounds one (it aborted, say).
DEFAULT_SPAN_S = {"ASCENT/HOVER": 13.0, "DIVERT": 12.0, "TERMINAL_DESCENT": 6.0, "LAST_2S": LAST_S,
                  "DESCENT": 10.0, "ABORT": 15.0}
SINGLE_CASES = ("S1", "S2", "S3", "S4", "S5", "S6", "S7", "S8", "S10", "S11", "S12", "L1", "L2", "L3", "L4")
SENSOR_UNITS = ("A", "B", "C")
LEGS = (0, 1, 2, 3)
LEG_FAULTS = ("LEG_SENSOR_FAULT", "TOUCHDOWN_DISAGREE")
KIND_OF_SENSOR = {"imu": "IMU", "gnss": "GNSS", "altimeter": "ALTIMETER"}
# The second fault of a pair comes this long after the first's latency bound (fdir_cases.toml):
# after its isolation.
PAIR_GAP_S = (0.5, 2.0)


# ---------------------------------------------------------------------------------------------
# The catalogue's fault tables as templates


@functools.cache
def load_catalogue() -> dict[str, dict[str, Any]]:
    """Case id -> {"faults": [[faults]] entries, "scenario", "sequence", "mission", "sim_args"}."""
    out = {}
    for c in tomllib.loads(CATALOGUE.read_text(encoding="utf-8"))["case"]:
        entries = tomllib.loads((FAULT_DIR / c["faults"]).read_text(encoding="utf-8")).get("faults", [])
        out[c["id"]] = {**c, "entries": entries}
    return out


@functools.cache
def load_latency_bounds() -> dict[str, float]:
    data = tomllib.loads((HERE / "fdir_cases.toml").read_text(encoding="utf-8"))
    return {k: float(v["latency_s"]) for k, v in data.items() if "latency_s" in v}


def _toml_value(v: Any) -> str:
    if isinstance(v, bool):
        return "true" if v else "false"
    if isinstance(v, int):
        return str(v)
    if isinstance(v, float):
        if math.isnan(v):
            return "nan"
        if math.isinf(v):
            return "inf" if v > 0 else "-inf"
        return repr(v)
    if isinstance(v, str):
        return json.dumps(v)
    if isinstance(v, (list, tuple)):
        return "[" + ", ".join(_toml_value(x) for x in v) + "]"
    raise TypeError(f"no TOML for {type(v).__name__}")


def faults_toml(entries: Sequence[dict[str, Any]]) -> str:
    """A [[faults]] table (hs-sim --faults) from entries of flat keys."""
    blocks = []
    for e in entries:
        blocks.append("[[faults]]\n" + "".join(f"{k} = {_toml_value(v)}\n" for k, v in e.items()))
    return "\n".join(blocks)


# ---------------------------------------------------------------------------------------------
# Campaign file


@dataclasses.dataclass(frozen=True)
class Mission:
    name: str
    role: str  # "landing", "hover" or "abort"
    scenario: Path
    sequence: Path
    weight: float
    sim_args: tuple[str, ...]


@dataclasses.dataclass(frozen=True)
class Campaign:
    name: str
    type: str
    flights: int
    seed: int
    management: bool
    timeout_s: float
    missions: tuple[Mission, ...]
    phases: tuple[str, ...]
    cases: tuple[str, ...]
    second: dict[str, Any]
    drift: dict[str, Any]
    relay: tuple[dict[str, Any], ...]
    gate: dict[str, Any]
    raw: dict[str, Any]

    def missions_of(self, role: str) -> list[Mission]:
        return [m for m in self.missions if m.role == role]

    @property
    def safe_classes(self) -> tuple[str, ...]:
        return (fc.REFUSED,) if self.type == "pad" else fc.SAFE


SECOND_KINDS = ("S13", "S14", "pair")  # the second-fault campaign's groups, by flight index
GATE_KEYS = ("min_safe_lower_bound", "max_tool_failures", "max_isolations", "max_stage3_faults", "all_refused")


def load_campaign(path: Path) -> Campaign:
    """Parse and check a campaign file; ValueError on anything unknown or missing."""
    data = tomllib.loads(path.read_text(encoding="utf-8"))
    unknown = sorted(set(data) - {"campaign", "mission", "faults", "gate"})
    if unknown:
        raise ValueError(f"unknown tables {unknown}")
    c = dict(data.get("campaign") or {})
    for key in ("name", "type", "flights", "seed"):
        if key not in c:
            raise ValueError(f"[campaign] {key} missing")
    extra = sorted(set(c) - {"name", "type", "flights", "seed", "management", "timeout_s"})
    if extra:
        raise ValueError(f"[campaign] unknown keys {extra}")
    if c["type"] not in TYPES:
        raise ValueError(f"[campaign] type must be one of {list(TYPES)}")
    if not (isinstance(c["flights"], int) and c["flights"] >= 1):
        raise ValueError("[campaign] flights must be a positive integer")
    if not (isinstance(c["seed"], int) and c["seed"] >= 0):
        raise ValueError("[campaign] seed must be a non-negative integer")
    missions = []
    for m in data.get("mission", []):
        extra = sorted(set(m) - {"name", "role", "scenario", "sequence", "weight", "sim_args"})
        if extra or not all(k in m for k in ("name", "scenario", "sequence")):
            raise ValueError(f"[[mission]] needs name, scenario, sequence (unknown keys {extra})")
        role = m.get("role", "landing")
        if role not in ("landing", "hover", "abort"):
            raise ValueError(f"[[mission]] {m['name']}: role must be landing, hover or abort")
        w = float(m.get("weight", 1.0))
        if not w > 0:
            raise ValueError(f"[[mission]] {m['name']}: weight must be > 0")
        missions.append(Mission(m["name"], role, Path(m["scenario"]), Path(m["sequence"]), w,
                                tuple(str(a) for a in m.get("sim_args", []))))
    if not missions:
        raise ValueError("at least one [[mission]]")
    if len({m.name for m in missions}) != len(missions):
        raise ValueError("[[mission]] names must be unique")
    f = dict(data.get("faults") or {})
    extra = sorted(set(f) - {"phases", "cases", "second", "drift", "relay"})
    if extra:
        raise ValueError(f"[faults] unknown keys {extra}")
    phases = tuple(f.get("phases", ()))
    bad = [p for p in phases if p not in PHASES]
    if bad:
        raise ValueError(f"[faults] phases: unknown {bad}; known {list(PHASES)}")
    for p in phases:
        role = ROLE_OF_PHASE.get(p, "landing")
        if not [m for m in missions if m.role == role]:
            raise ValueError(f"[faults] phase {p} needs a mission with role {role!r}")
    cases = tuple(f.get("cases", ()))
    catalogue = load_catalogue()
    bad = [x for x in cases if x not in catalogue]
    if bad:
        raise ValueError(f"[faults] cases: not in {CATALOGUE.name}: {bad}")
    relay = tuple(dict(k) for k in f.get("relay", []))
    for entry in relay:
        if "onset_s" in entry:
            raise ValueError("[[faults.relay]]: no onset_s (the onset is phase-first)")
        mc._check_kind_entry({**entry, "onset_s": [0.0, 0.0]})
    ctype = c["type"]
    if ctype in ("sensor", "second", "relay", "control") and not phases:
        raise ValueError(f"type {ctype}: [faults] phases missing")
    if ctype in ("sensor", "pad") and not cases:
        raise ValueError(f"type {ctype}: [faults] cases missing")
    if ctype == "relay" and not relay:
        raise ValueError("type relay: [[faults.relay]] missing")
    if ctype == "second":
        s = dict(f.get("second") or {})
        for k in ("first", "then"):
            bad = [x for x in s.get(k, []) if x not in catalogue]
            if not s.get(k) or bad:
                raise ValueError(f"[faults.second] {k}: a list of catalogue cases (unknown {bad})")
        lat = load_latency_bounds()
        missing = [x for x in s["first"] if x not in lat]
        if missing:
            raise ValueError(f"[faults.second] first: no latency_s in fdir_cases.toml for {missing}")
    if ctype == "drift":
        d = dict(f.get("drift") or {})
        for k in ("rate_mps", "onset_s"):
            v = d.get(k)
            if not (isinstance(v, list) and len(v) == 2 and v[0] <= v[1]):
                raise ValueError(f"[faults.drift] {k} must be [lo, hi]")
    g = dict(data.get("gate") or {})
    extra = sorted(set(g) - set(GATE_KEYS))
    if extra:
        raise ValueError(f"[gate] unknown keys {extra}; known {list(GATE_KEYS)}")
    return Campaign(
        name=str(c["name"]), type=ctype, flights=c["flights"], seed=c["seed"],
        management=bool(c.get("management", True)), timeout_s=float(c.get("timeout_s", 180.0)),
        missions=tuple(missions), phases=phases, cases=cases, second=dict(f.get("second") or {}),
        drift=dict(f.get("drift") or {}), relay=relay, gate=g, raw=data)


# ---------------------------------------------------------------------------------------------
# The plan: every flight's draws (pure: campaign seed and flight number only)


def _pick(rng: mc.FlightRng, items: Sequence[Any], weights: Sequence[float] | None = None) -> Any:
    return items[rng.weighted(list(weights) if weights is not None else [1.0] * len(items))]


def _permutation(rng: mc.FlightRng, items: Sequence[Any]) -> list[Any]:
    """A uniform random order (Fisher-Yates on the flight's generator)."""
    out = list(items)
    for i in range(len(out) - 1, 0, -1):
        j = rng.weighted([1.0] * (i + 1))
        out[i], out[j] = out[j], out[i]
    return out


def _mission(rng: mc.FlightRng, campaign: Campaign, phase: str | None) -> Mission:
    """The mission of a drawn phase (DESCENT: hover, ABORT: abort, else landing); without a
    phase, any of the campaign's missions."""
    pool = campaign.missions_of(ROLE_OF_PHASE.get(phase, "landing")) if phase else list(campaign.missions)
    return _pick(rng, pool, [m.weight for m in pool])


def _units_of(entries: Sequence[dict[str, Any]], rng: mc.FlightRng) -> list[Any]:
    """New units for a template's entries: a random order of the sensor's units, the entries
    taking its first ones (so two entries of a case land on two different units)."""
    sensor = entries[0]["sensor"]
    return _permutation(rng, LEGS if sensor == "leg" else SENSOR_UNITS)[:len(entries)]


def draw_flight(campaign: Campaign, flight: int) -> dict[str, Any]:
    """Flight `flight` (1-based): its hs-sim seed, mission, phase and fault, before the onset
    is resolved against the reference flight (resolve_onsets)."""
    rng = mc.FlightRng(campaign.seed, flight)
    sim_seed = 1 + rng.bits(31)
    plan: dict[str, Any] = {"flight": flight, "sim_seed": sim_seed, "phase": None, "u": None, "fault": None}
    t = campaign.type
    if t in ("sensor", "second", "relay", "control"):
        plan["phase"] = _pick(rng, campaign.phases)
    plan["mission"] = _mission(rng, campaign, plan["phase"]).name
    plan["u"] = mc._q(rng.uniform(0.0, 1.0))
    catalogue = load_catalogue()
    if t == "sensor":
        case = _pick(rng, campaign.cases)
        units = _units_of(catalogue[case]["entries"], rng)
        plan["fault"] = {"type": "single", "case": case, "units": units}
    elif t == "pad":
        case = campaign.cases[(flight - 1) % len(campaign.cases)]  # alternate: 50 each of two
        units = _units_of(catalogue[case]["entries"], rng)
        plan["fault"] = {"type": "pad", "case": case, "units": units}
    elif t == "second":
        s = campaign.second
        which = SECOND_KINDS[(flight - 1) % len(SECOND_KINDS)]  # in turn: a third each, exactly
        if which in ("S13", "S14"):
            # Their catalogue timing (HOVER, then DIVERT): a landing mission, no phase drawn.
            plan["phase"], plan["mission"] = None, _mission(rng, campaign, "DIVERT").name
            plan["fault"] = {"type": "named", "case": which, "units": _units_of(catalogue[which]["entries"], rng)}
        else:
            first = _pick(rng, s["first"])
            sensor = catalogue[first]["entries"][0]["sensor"]
            same = rng.chance(0.5)
            if same:
                then = first
            else:
                pool = [x for x in s["then"] if catalogue[x]["entries"][0]["sensor"] != sensor]
                then = _pick(rng, pool)
            then_sensor = catalogue[then]["entries"][0]["sensor"]
            units1 = _units_of(catalogue[first]["entries"], rng)
            if then_sensor == sensor:
                # Another unit than the first's: the rest of the sensor's units, in a random order.
                rest = [x for x in (LEGS if sensor == "leg" else SENSOR_UNITS) if x not in units1]
                units2 = _permutation(rng, rest)[:len(catalogue[then]["entries"])]
            else:
                units2 = _units_of(catalogue[then]["entries"], rng)
            gap = mc._q(rng.uniform(*PAIR_GAP_S))
            plan["fault"] = {"type": "pair", "case": first, "units": units1, "then": then, "then_units": units2,
                             "same_kind": then_sensor == sensor, "gap_s": gap}
    elif t == "drift":
        d = campaign.drift
        rate = mc._q(rng.uniform(*map(float, d["rate_mps"])))
        az = rng.uniform(0.0, 2.0 * math.pi)
        onset = mc._q(rng.uniform(*map(float, d["onset_s"])))
        plan["fault"] = {"type": "drift", "case": "C1", "rate_mps": rate,
                         "rate_enu_mps": [mc._q(rate * math.cos(az)), mc._q(rate * math.sin(az)), 0.0],
                         "onset_s": onset}
    elif t == "relay":
        entry = campaign.relay[rng.weighted([float(e.get("weight", 1.0)) for e in campaign.relay])]
        kind = mc.FAULT_KINDS[entry["kind"]]
        merged = {**dict(kind.options), **entry, "onset_s": [0.0, 0.0]}
        params = kind.draw(rng, merged)
        params.pop("onset_s", None)
        plan["fault"] = {"type": "relay", "case": entry["kind"], "params": params}
    return plan


# ---------------------------------------------------------------------------------------------
# Phase-first onsets


def phase_window(phase: str, ref: dict[str, Any] | None) -> tuple[str, float, float, bool]:
    """(mode that opens the window, offset of the window from its entry, span [s], from the
    reference): where phase `phase` lies in the reference flight."""
    modes = (ref or {}).get("modes") or {}
    td = (ref or {}).get("touchdown_met_s")

    def span(a: str, b: str | None) -> float | None:
        end = (td - LAST_S if b == "LAST" else td) if b in ("LAST", None) else modes.get(b)
        if a not in modes or end is None:
            return None
        return end - modes[a]

    if phase == "ASCENT/HOVER":
        mode, off, s = "ASCENT", 0.0, span("ASCENT", "DIVERT")
    elif phase == "DIVERT":
        mode, off, s = "DIVERT", 0.0, span("DIVERT", "TERMINAL_DESCENT")
    elif phase == "TERMINAL_DESCENT":
        mode, off, s = "TERMINAL_DESCENT", 0.0, span("TERMINAL_DESCENT", "LAST")
    elif phase == "LAST_2S":
        before = span("TERMINAL_DESCENT", "LAST")
        if before is None:
            return "TERMINAL_DESCENT", DEFAULT_SPAN_S["TERMINAL_DESCENT"], LAST_S, False
        return "TERMINAL_DESCENT", max(0.0, before), LAST_S, True
    elif phase == "DESCENT":
        mode, off, s = "DESCENT", 0.0, span("DESCENT", None)
    elif phase == "ABORT":
        mode, off, s = "ABORT", 0.0, span("ABORT", None)
    else:
        raise ValueError(f"unknown phase {phase}")
    if s is None or s <= 0.0:
        return mode, off, DEFAULT_SPAN_S[phase], False
    return mode, off, s, True


def resolve(campaign: Campaign, plan: dict[str, Any], ref: dict[str, Any] | None) -> dict[str, Any]:
    """The flight's fault as it is flown: hs-sim's [[faults]] entries or the relay's arguments,
    with the onset placed in the drawn phase of the reference flight."""
    fault = plan.get("fault")
    out: dict[str, Any] = {"entries": [], "relay_args": [], "after": None, "onset_s": None, "reference": None}
    if fault is None:
        return out
    catalogue = load_catalogue()
    if plan["phase"] is not None:
        mode, off, span, from_ref = phase_window(plan["phase"], ref)
        onset = mc._q(off + plan["u"] * span)
        out.update(after=mode, onset_s=onset, reference="flight" if from_ref else "default spans",
                   span_s=mc._q(span))

    def placed(case: str, units: Sequence[Any], after: str | None, onset: float | None) -> list[dict[str, Any]]:
        entries = []
        for e, unit in zip(catalogue[case]["entries"], units):
            e = dict(e, unit=unit)
            if after is not None:
                e.pop("height_m", None)
                e["after"], e["onset_s"] = after, onset
            entries.append(e)
        return entries

    t = fault["type"]
    if t in ("single", "pad"):
        out["entries"] = placed(fault["case"], fault["units"], out["after"], out["onset_s"])
    elif t == "named":
        out["entries"] = placed(fault["case"], fault["units"], None, None)
    elif t == "pair":
        lat = load_latency_bounds()[fault["case"]]
        second = mc._q(out["onset_s"] + lat + fault["gap_s"])
        first = placed(fault["case"], fault["units"], out["after"], out["onset_s"])
        then = placed(fault["then"], fault["then_units"], out["after"], second)
        for e in then:
            e["id"] = f"{e.get('id', fault['then'])}-2"
        out["entries"] = first + then
        out["second_onset_s"] = second
    elif t == "drift":
        e = dict(catalogue["C1"]["entries"][0], rate=list(fault["rate_enu_mps"]), onset_s=fault["onset_s"])
        out["entries"] = [e]
        out.update(after=e.get("after"), onset_s=fault["onset_s"])
    elif t == "relay":
        kind = mc.FAULT_KINDS[fault["case"]]
        args = list(kind.inject({**fault["params"], "onset_s": 0.0}).relay_args)
        i = args.index("--after-hover-s")
        del args[i:i + 2]
        out["relay_args"] = args + ["--after-mode", out["after"], "--after-s", mc._num(out["onset_s"])]
    return out


# ---------------------------------------------------------------------------------------------
# Judging a flight


def _events(run_dir: Path) -> list[dict[str, Any]] | None:
    path = run_dir / hs_sil.EVENT_LOG
    if not path.is_file():
        return None
    events = mc.read_events(path)
    for e in events:
        e["code"] = int(e.get("code") or 0)
        e["value"] = float(e.get("value") or 0.0)
    return events


def faulted_units(flown: dict[str, Any]) -> list[tuple[str, str]]:
    """(KIND, unit) of every faulted sensor unit, as management names them (legs excepted)."""
    out = []
    for e in flown["entries"]:
        kind = KIND_OF_SENSOR.get(e["sensor"])
        if kind is None:
            continue
        units = SENSOR_UNITS if e["unit"] == "all" else [e["unit"]]
        out += [(kind, str(u)) for u in units]
    return out


def judge(campaign: Campaign, plan: dict[str, Any], flown: dict[str, Any], result: dict[str, Any],
          replay: Path | None, nav: Path | None, vehicle: Path) -> dict[str, Any]:
    run_dir = Path(result.get("dir") or ".")
    summary = None
    if result.get("dir") and (run_dir / "sim" / "summary.json").is_file():
        try:
            summary = json.loads((run_dir / "sim" / "summary.json").read_text(encoding="utf-8"))
        except ValueError:
            summary = None
    events = _events(run_dir) if result.get("dir") else None
    failures = list(result.get("failures") or [])
    tool = [f for f in failures if f.startswith(mc.TOOL_FAILURE_PREFIXES)]
    tool += [f for f in fc.lost_events(result, events) if f not in tool]
    if summary is None and "hs-sim timed out" in failures:
        tool.append("host stall: hs-sim hit the wall-clock limit")
    cls, reasons = fc.classify(summary, events, tool, fc.fsw_crash(result, summary))
    rec: dict[str, Any] = {"class": cls, "outcome": fc.MC_CLASS[cls], "reasons": reasons}
    rec["self_report"] = fc.self_report(summary, events)
    rec.update(mc.touchdowns(summary))
    if summary is not None:
        rec["max_altitude_m"] = (summary.get("flight") or {}).get("max_altitude_m")
        rec["end"] = (summary.get("end") or {}).get("kind")
        if summary.get("pad_contacts"):
            rec["pad_contacts"] = summary["pad_contacts"]
    events = events or []
    raised = [f for f in fc.faults_raised(events) if f not in fc.HOST_FAULTS]
    rec["faults_raised"] = raised
    rec["stage3_faults"] = [f for f in raised if f in fc.STAGE3_FAULTS]
    rec["modes"] = fc.modes_entered(events)
    # The onset: hs-sim's (summary.json "faults", in table order) or the relay's.
    onset = None
    if flown["entries"] and summary:
        metas = summary.get("faults") or []
        onsets = [f.get("onset_met_s") for f in metas]
        onset = onsets[0] if onsets else None
        if plan["fault"]["type"] == "pair":
            n1 = sum(1 for e in flown["entries"] if not str(e.get("id", "")).endswith("-2"))
            rec["second_onset_met_s"] = onsets[n1] if len(onsets) > n1 else None
    elif flown["relay_args"]:
        onset = (result.get("relay") or {}).get("fault_start_met_s")
    rec["onset_met_s"] = onset
    td_met = (rec.get("first_touchdown") or {}).get("met_s")
    if plan.get("fault") is not None and plan["fault"]["type"] != "pad":
        rec["applied"] = onset is not None and (td_met is None or onset < td_met)
    # Management, from the flight's own sensor log.
    rec["isolations"] = []
    if campaign.management and replay is not None and nav is not None and cls != fc.INVALID_RUN:
        log = run_dir / "sim" / hs_sil.SENSOR_LOG
        if log.is_file():
            m = fc.replay_management(replay, log, nav, run_dir, vehicle)
            if m["error"]:
                rec["replay_error"] = m["error"]
            rec["isolations"] = m["isolations"]
            rec["monitor"] = [x for x in m["monitor"] if x["flags"] & 1][:1]
        else:
            rec["replay_error"] = "no sensor log"
        for p in (log, run_dir / "replay.hsnav"):
            p.unlink(missing_ok=True)
    # Detection of the first fault.
    det: dict[str, Any] = {"detected": False, "by": None, "latency_s": None}
    if onset is not None and plan["fault"]["type"] == "drift":
        bit0 = next((m for m in rec.get("monitor") or [] if m["flags"] & 1 and m["met_s"] + 1e-9 >= onset), None)
        if bit0:
            det = {"detected": True, "by": "NAV_MONITOR bit 0", "latency_s": round(bit0["met_s"] - onset, 3)}
    elif onset is not None and flown["entries"]:
        first_entries = [e for e in flown["entries"] if not str(e.get("id", "")).endswith("-2")]
        targets = faulted_units({"entries": first_entries})
        if targets:
            hit = next((i for i in rec["isolations"] if (i["kind"], i["unit"]) in targets
                        and i["met_s"] + 1e-9 >= onset), None)
            if hit:
                det = {"detected": True, "by": f"{hit['kind']} {hit['unit']} {hit['reason']}",
                       "latency_s": round(hit["met_s"] - onset, 3)}
        elif first_entries[0]["sensor"] == "leg":
            hit = next((e for e in events if e.get("kind") == "FAULT_RAISED" and e.get("fault") in LEG_FAULTS
                        and e["met_s"] + 1e-9 >= onset), None)
            if hit:
                det = {"detected": True, "by": hit["fault"], "latency_s": round(hit["met_s"] - onset, 3)}
        faulted = set(faulted_units(flown))
        rec["other_isolations"] = [f"{i['kind']} {i['unit']} {i['reason']}" for i in rec["isolations"]
                                   if (i["kind"], i["unit"]) not in faulted]
    elif flown["relay_args"] and onset is not None:
        d = mc.detection(events, mc.FAULT_KINDS[plan["fault"]["case"]].detects, onset)
        det = {"detected": d["detected"], "by": d["fault"], "latency_s": d["latency_s"]}
    rec["detection"] = det
    return rec


# ---------------------------------------------------------------------------------------------
# Statistics and gate


def class_stats(records: Sequence[dict[str, Any]], safe_classes: Sequence[str]) -> dict[str, Any]:
    counts = {c: sum(1 for r in records if r["class"] == c) for c in fc.CLASSES}
    n = len(records) - counts[fc.INVALID_RUN]
    safe = sum(counts[c] for c in safe_classes)
    return {"flights": len(records), "counts": counts, "counted": n, "safe": safe,
            "safe_fraction": safe / n if n else None,
            "safe_lower_bound": mc.clopper_pearson_lower(safe, n) if n else None}


def _lat(values: Sequence[float]) -> dict[str, float] | None:
    if not values:
        return None
    return {"min": min(values), "median": statistics.median(values), "p95": mc._quantile(values, 0.95),
            "max": max(values)}


def campaign_stats(campaign: Campaign, records: Sequence[dict[str, Any]]) -> dict[str, Any]:
    safe = campaign.safe_classes
    out: dict[str, Any] = {"overall": class_stats(records, safe)}
    valid = [r for r in records if r["class"] != fc.INVALID_RUN]

    def split(key: Any) -> dict[str, Any]:
        groups: dict[str, list[dict[str, Any]]] = {}
        for r in records:
            k = key(r)
            if k is not None:
                groups.setdefault(str(k), []).append(r)
        return {k: class_stats(v, safe) for k, v in sorted(groups.items())}

    order = {p: i for i, p in enumerate(PHASES)}
    per_phase = split(lambda r: r.get("phase"))
    out["per_phase"] = dict(sorted(per_phase.items(), key=lambda kv: order.get(kv[0], 99)))
    out["per_case"] = split(lambda r: (r.get("fault") or {}).get("case")
                            + ("+" + r["fault"]["then"] if (r.get("fault") or {}).get("type") == "pair" else "")
                            if r.get("fault") else None)
    out["per_mission"] = split(lambda r: r.get("mission"))
    lat: dict[str, Any] = {}
    for r in valid:
        f = r.get("fault")
        if not f or f["type"] in ("pad",) or not r.get("applied", True):
            continue
        d = lat.setdefault(f["case"], {"applied": 0, "detected": 0, "values": []})
        d["applied"] += 1
        if r["detection"]["detected"]:
            d["detected"] += 1
            d["values"].append(r["detection"]["latency_s"])
    out["latency"] = {k: {"applied": v["applied"], "detected": v["detected"], "latency_s": _lat(v["values"])}
                      for k, v in sorted(lat.items())}
    out["isolations"] = sum(len(r.get("isolations") or []) for r in valid)
    out["flights_with_isolation"] = sum(1 for r in valid if r.get("isolations"))
    out["other_isolations"] = sum(len(r.get("other_isolations") or []) for r in valid)
    out["stage3_faults"] = sum(len(r.get("stage3_faults") or []) for r in valid)
    out["flights_with_stage3_fault"] = sum(1 for r in valid if r.get("stage3_faults"))
    out["not_applied"] = sum(1 for r in valid if r.get("applied") is False)
    out["replay_errors"] = sum(1 for r in valid if r.get("replay_error"))
    out["self_report"] = self_report_stats(valid)
    if campaign.type == "drift":
        out["drift_landing_ratio"] = drift_landing_ratio(valid)
    return out


def self_report_stats(records: Sequence[dict[str, Any]]) -> dict[str, Any]:
    """fsw's touchdown report against the simulator's verdict, both ways (reported, not a gate)."""
    sr = [(r, r["self_report"]) for r in records if r.get("self_report")]
    return {
        "flights": len(sr),
        "fsw_hard_impact_truth_inside": [r["flight"] for r, s in sr if s["fsw_hard_impact"] and not s["truth_outside"]],
        "truth_outside_no_fsw_hard_impact": [r["flight"] for r, s in sr if s["truth_outside"] and not s["fsw_hard_impact"]],
    }


def drift_landing_ratio(records: Sequence[dict[str, Any]]) -> dict[str, Any] | None:
    """FDIR-10's second clause: the landing error over the drift accumulated from onset to the
    first touchdown (the largest ratio, and its flight)."""
    worst: dict[str, Any] | None = None
    for r in records:
        td, f, onset = r.get("first_touchdown"), r.get("fault") or {}, r.get("onset_met_s")
        if not td or onset is None or "rate_mps" not in f or td["met_s"] <= onset:
            continue
        drift = f["rate_mps"] * (td["met_s"] - onset)
        ratio = td["position_error_m"] / drift
        if worst is None or ratio > worst["ratio"]:
            worst = {"ratio": ratio, "flight": r["flight"], "error_m": td["position_error_m"], "drift_m": drift}
    return worst


def gate(campaign: Campaign, stats: dict[str, Any], full: bool) -> tuple[list[str], list[str]]:
    g = campaign.gate
    failures: list[str] = []
    notes: list[str] = []
    o = stats["overall"]
    if o["counts"][fc.INVALID_RUN] > int(g.get("max_tool_failures", 0)):
        failures.append(f"{o['counts'][fc.INVALID_RUN]} invalid run(s) > {int(g.get('max_tool_failures', 0))}")
    lb_min = g.get("min_safe_lower_bound")
    if lb_min is not None:
        if not full:
            notes.append(f"lower-bound gate skipped: {o['flights']} of {campaign.flights} flights (a subset)")
        elif o["safe_lower_bound"] is None or o["safe_lower_bound"] < float(lb_min):
            failures.append(f"safe lower bound {mc._pct(o['safe_lower_bound'])} < {mc._pct(float(lb_min))}")
    if "max_isolations" in g and stats["isolations"] > int(g["max_isolations"]):
        failures.append(f"{stats['isolations']} isolation(s) > {g['max_isolations']}")
    if "max_stage3_faults" in g and stats["stage3_faults"] > int(g["max_stage3_faults"]):
        failures.append(f"{stats['stage3_faults']} stage-3 fault(s) raised > {g['max_stage3_faults']}")
    if g.get("all_refused"):
        bad = o["counted"] - o["counts"][fc.REFUSED]
        if bad:
            failures.append(f"{bad} flight(s) not REFUSED")
    if stats["replay_errors"]:
        failures.append(f"{stats['replay_errors']} management replay error(s)")
    return failures, notes


# ---------------------------------------------------------------------------------------------
# Report


def refly_command(campaign_path: str, flight: int) -> str:
    return (f"scripts/fdir-campaign.sh --campaign {shlex.quote(campaign_path)} --flights {flight} "
            f"--out out/fdir-campaign/refly-{flight}")


def fault_text(r: dict[str, Any]) -> str:
    f = r.get("fault")
    if not f:
        return "none"
    fl = r.get("flown") or {}
    when = f"{fl.get('after')} + {fl.get('onset_s')} s" if fl.get("after") else ""
    if f["type"] == "relay":
        return f"{f['case']} {json.dumps(f['params'])} ({when})"
    if f["type"] == "pair":
        return (f"{f['case']} on {f['units']} ({when}), then {f['then']} on {f['then_units']} "
                f"at {fl.get('second_onset_s')} s")
    if f["type"] == "drift":
        return f"C1 {f['rate_enu_mps']} m/s from liftoff + {f['onset_s']} s"
    return f"{f['case']} on {f['units']}" + (f" ({when})" if when else "")


def _row(label: str, s: dict[str, Any]) -> str:
    c = s["counts"]
    return (f"| {label} | {s['flights']} | " + " | ".join(str(c[k]) for k in fc.CLASSES) + f" | "
            f"{s['safe']}/{s['counted']} = {mc._pct(s['safe_fraction'])} | {mc._pct(s['safe_lower_bound'])} |")


def _table(title: str, groups: dict[str, Any], first: str) -> list[str]:
    head = f"| {first} | Flights | " + " | ".join(fc.CLASSES) + " | Safe | Safe, 95 % lower bound |"
    sep = "|---|---:|" + "---:|" * len(fc.CLASSES) + "---|---:|"
    return [f"## {title}", "", head, sep, *[_row(k, s) for k, s in groups.items()], ""]


def render_markdown(report: dict[str, Any]) -> str:
    cfg, stats = report["config"], report["stats"]
    o = stats["overall"]
    safe = " + ".join(cfg["safe_classes"])
    lines = [
        f"# Stage-3 campaign: {cfg['name']}",
        "",
        f"Type `{cfg['type']}`; campaign seed {cfg['seed']}, flights {cfg['flights_flown']} of {cfg['flights']}; "
        f"simplex, measurement management {'on' if cfg['management'] else 'off'}; missions "
        + ", ".join(f"`{m['name']}` ({m['scenario']}, {m['sequence']})" for m in cfg["missions"])
        + (f"; phases drawn from {', '.join(cfg['phases'])} (phase-first, docs/fdir.md 7.1)" if cfg["phases"] else "")
        + ".",
        "",
        *([f"**Interrupted**: {report['missing']} flight(s) not flown yet.", ""] if report.get("missing") else []),
        f"**Gate: {'PASS' if not report['gate']['failures'] else 'FAIL'}**"
        + (f" ({'; '.join(report['gate']['failures'])})" if report["gate"]["failures"] else "")
        + f". Safe = {safe} (docs/fdir.md 7.3); gate keys {json.dumps(cfg['gate'])}.",
        "",
        *[f"* {n}" for n in report["gate"]["notes"]],
        *([""] if report["gate"]["notes"] else []),
        *_table("Outcomes", {"**all**": o}, "Campaign"),
        "INVALID_RUN flights (host reasons) are flown again and not counted; the bound is the one-sided "
        "95 % Clopper-Pearson lower bound on the safe fraction.",
        "",
    ]
    if stats["per_phase"]:
        lines += _table("By phase of onset (drawn)", stats["per_phase"], "Phase")
    if stats["per_case"]:
        lines += _table("By case", stats["per_case"], "Case")
    if len(stats["per_mission"]) > 1:
        lines += _table("By mission", stats["per_mission"], "Mission")
    if stats["latency"]:
        lines += [
            "## Detection latency",
            "",
            "Onset (hs-sim's, summary.json; the relay's for relay faults) to the first isolation of the faulted "
            "unit (management replay of the flight's own frames), to LEG_SENSOR_FAULT / TOUCHDOWN_DISAGREE for the "
            "legs, or to the first detecting FAULT_RAISED for relay faults; over the flights whose fault began "
            "before the first touchdown.",
            "",
            "| Case | Applied | Detected | Latency min / median / p95 / max |",
            "|---|---:|---:|---|",
        ]
        for k, d in stats["latency"].items():
            lat = d["latency_s"]
            text = "n/a" if lat is None else " / ".join(f"{lat[q]:.3f}" for q in ("min", "median", "p95", "max")) + " s"
            lines.append(f"| {k} | {d['applied']} | {d['detected']} | {text} |")
        lines.append("")
    sr = stats["self_report"]
    lines += [
        "## fsw's touchdown report against the simulator's verdict",
        "",
        "Reported, not a gate: fsw's own HARD_IMPACT (judged on its estimate) never sets a class.",
        "",
        f"* fsw reported HARD_IMPACT, the truth inside the limits: {len(sr['fsw_hard_impact_truth_inside'])}"
        + (f" (flights {', '.join(map(str, sr['fsw_hard_impact_truth_inside']))})" if sr["fsw_hard_impact_truth_inside"] else ""),
        f"* the truth outside the limits, no fsw HARD_IMPACT: {len(sr['truth_outside_no_fsw_hard_impact'])}"
        + (f" (flights {', '.join(map(str, sr['truth_outside_no_fsw_hard_impact']))})" if sr["truth_outside_no_fsw_hard_impact"] else ""),
        f"* over {sr['flights']} flights",
        "",
    ]
    if stats.get("drift_landing_ratio"):
        d = stats["drift_landing_ratio"]
        lines += [
            "## Landing error against the drift (FDIR-10)",
            "",
            f"Largest landing error over the drift accumulated from onset to touchdown: {d['ratio']:.3f} "
            f"(flight {d['flight']}: {d['error_m']:.2f} m against {d['drift_m']:.2f} m); FDIR-10 asks at most 0.3.",
            "",
        ]
    lines += [
        "## Isolations and stage-3 faults",
        "",
        f"* isolations: {stats['isolations']} in {stats['flights_with_isolation']} flight(s); of units not faulted: "
        f"{stats['other_isolations']}",
        f"* stage-3 faults raised: {stats['stage3_faults']} in {stats['flights_with_stage3_fault']} flight(s)",
        f"* faults that began after the first touchdown (not applied): {stats['not_applied']}",
        "",
    ]
    bad = [r for r in report["flights"] if r["class"] not in cfg["safe_classes"]]
    lines += [f"## Flights not safe ({len(bad)})", ""]
    if not bad:
        lines += ["None.", ""]
    else:
        lines += ["| Flight | Mission | Phase | hs-sim seed | Class | Fault | Why | Re-fly |",
                  "|---:|---|---|---:|---|---|---|---|"]
        for r in bad[:200]:
            why = "; ".join(r["reasons"])[:300].replace("|", "\\|") or "-"
            lines.append(f"| {r['flight']} | {r.get('mission')} | {r.get('phase') or '-'} | {r['sim_seed']} | "
                         f"{r['class']} | {fault_text(r)} | {why} | `{r['refly']}` |")
        lines.append("")
    lines += ["## Summary for the README", "", *summary_table(report), "", f"Command: `{cfg['command']}`", ""]
    return "\n".join(lines)


def summary_table(report: dict[str, Any]) -> list[str]:
    o = report["stats"]["overall"]
    return [
        "| Campaign | Flights | Safe | Safe fraction | 95 % lower bound | Invalid runs | Isolations | Stage-3 faults "
        "| fsw HARD_IMPACT, truth inside | Truth outside, no fsw HARD_IMPACT |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|",
        f"| {report['config']['name']} | {o['flights']} | {o['safe']} | {mc._pct(o['safe_fraction'])} | "
        f"{mc._pct(o['safe_lower_bound'])} | {o['counts'][fc.INVALID_RUN]} | {report['stats']['isolations']} | "
        f"{report['stats']['stage3_faults']} | {len(report['stats']['self_report']['fsw_hard_impact_truth_inside'])} | "
        f"{len(report['stats']['self_report']['truth_outside_no_fsw_hard_impact'])} |",
    ]


# ---------------------------------------------------------------------------------------------
# Running


def _digest(campaign: Campaign, files: Sequence[Path]) -> str:
    raw = json.loads(json.dumps(campaign.raw, default=str))
    raw.get("campaign", {}).pop("flights", None)
    raw.pop("gate", None)
    h = hashlib.sha256(json.dumps(raw, sort_keys=True).encode())
    for p in files:
        h.update(p.name.encode())
        h.update(mc._file_digest(p).encode())
    return h.hexdigest()[:16]


def load_log(path: Path, digest: str, key: Any) -> dict[Any, dict[str, Any]]:
    done: dict[Any, dict[str, Any]] = {}
    if not path.is_file():
        return done
    for n, line in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
        if not line.strip():
            continue
        try:
            rec = json.loads(line)
        except ValueError:
            continue
        if rec.get("digest") != digest:
            raise ValueError(f"{path}:{n} is from a different campaign or build (digest {rec.get('digest')} "
                             f"!= {digest}); use --restart or another --out")
        done[key(rec)] = rec
    return done


def ref_key(mission: str, sim_seed: int) -> str:
    return f"{mission}:{sim_seed}"


def truth_mode_entries(truth_csv: Path) -> dict[str, float]:
    """MET [s] of the first truth.csv row of each mode fsw commanded: the event hs-sim's fault
    trigger `after = MODE` counts from (deterministic, unlike the telemetry over UDP)."""
    modes: dict[str, float] = {}
    if not truth_csv.is_file():
        return modes
    with truth_csv.open(newline="", encoding="utf-8") as f:
        reader = csv.reader(f)
        head = next(reader)
        i_mode, i_met = head.index("mode"), head.index("met_s")
        last = None
        for row in reader:
            if row[i_mode] != last:
                last = row[i_mode]
                name = hs_sil._name(hs_sil.FLIGHT_MODES, int(last))
                modes.setdefault(name, float(row[i_met]))
    return modes


def reference_of(result: dict[str, Any], mission: str, sim_seed: int, digest: str) -> dict[str, Any]:
    run_dir = Path(result.get("dir") or ".")
    events = _events(run_dir) or []
    modes = truth_mode_entries(run_dir / "sim" / "truth.csv")
    summary = None
    if (run_dir / "sim" / "summary.json").is_file():
        summary = json.loads((run_dir / "sim" / "summary.json").read_text(encoding="utf-8"))
    td = mc.touchdowns(summary)["first_touchdown"]
    cls, _ = fc.classify(summary, events or None, [])
    return {"digest": digest, "mission": mission, "sim_seed": sim_seed, "modes": modes,
            "touchdown_met_s": (td or {}).get("met_s"), "class": cls}


def _build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("--campaign", required=True, type=Path)
    p.add_argument("--fsw", type=Path)
    p.add_argument("--sim", type=Path)
    p.add_argument("--relay", type=Path, help="hs-fsw-fault-relay (relay campaigns)")
    p.add_argument("--replay", type=Path, help="hs-fsw-nav-replay (campaigns with management on)")
    p.add_argument("--flights", help="flights to fly, e.g. 1-500 (default: all)")
    p.add_argument("--out", type=Path, help="output directory (default: out/fdir-campaign/<name>)")
    p.add_argument("--jobs", type=int, default=1)
    p.add_argument("--port-base", type=int, default=47000,
                   help=f"port base of slot 0; each slot takes {mc.SLOT_STRIDE} ports (default 47000, docs/fdir.md 7.4)")
    p.add_argument("--vehicle", type=Path, default=Path("config/vehicle.toml"))
    p.add_argument("--fsw-config", type=Path, default=Path("fsw/config/fsw.toml"))
    p.add_argument("--restart", action="store_true")
    p.add_argument("--tool-retries", type=int, default=3)
    p.add_argument("--plan-only", action="store_true", help="print the flights' draws as JSON lines and exit")
    p.add_argument("--report-only", action="store_true", help="report from results.jsonl, fly nothing")
    p.add_argument("--merge", type=Path, nargs="+", default=[],
                   help="with --report-only: also read the results.jsonl of these shard directories")
    p.add_argument("--keep-truth", choices=("failed", "all", "none"), default="failed",
                   help="keep sim/truth.csv (gzipped) of these flights (default: failed, those not safe)")
    p.add_argument("--keep-flights", choices=("all", "failed"), default="all",
                   help="keep the run directories of all flights, or only of those not safe (CI shards)")
    return p


def main(argv: Sequence[str] | None = None) -> int:
    argv_list = sys.argv[1:] if argv is None else list(argv)
    args = _build_parser().parse_args(argv_list)
    try:
        campaign = load_campaign(args.campaign)
        wanted = mc.parse_flights(args.flights, campaign.flights) if args.flights else list(
            range(1, campaign.flights + 1))
    except (OSError, ValueError, KeyError, tomllib.TOMLDecodeError) as e:
        print(f"fdir_campaign: {args.campaign}: {e}", file=sys.stderr)
        return hs_sil.EXIT_USAGE
    campaign_path = args.campaign.as_posix()
    plans = {k: draw_flight(campaign, k) for k in wanted}
    if args.plan_only:
        for k in wanted:
            print(json.dumps(plans[k], sort_keys=True))
        return hs_sil.EXIT_OK
    missions = {m.name: m for m in campaign.missions}
    needs_relay = campaign.type == "relay"
    exes = [args.fsw, args.sim] + ([args.relay] if needs_relay else []) + (
        [args.replay] if campaign.management else [])
    inputs = sorted({p for m in campaign.missions for p in (m.scenario, m.sequence)}) + [
        args.vehicle, args.fsw_config, ROOT / "config/nav.toml", CATALOGUE,
        *sorted(FAULT_DIR.glob("*.toml"))]
    for path in exes + inputs:
        if path is None or not path.is_file():
            print(f"fdir_campaign: not found: {path} (--fsw, --sim"
                  f"{', --relay' if needs_relay else ''}{', --replay' if campaign.management else ''} are required)",
                  file=sys.stderr)
            return hs_sil.EXIT_USAGE
    out = args.out or Path("out/fdir-campaign") / campaign.name
    out.mkdir(parents=True, exist_ok=True)
    log_path, ref_path = out / RESULTS_LOG, out / REFERENCE_LOG
    if args.restart:
        for p in (log_path, ref_path):
            p.unlink(missing_ok=True)
        shutil.rmtree(out / "flights", ignore_errors=True)
        shutil.rmtree(out / "reference", ignore_errors=True)
    digest = _digest(campaign, inputs + exes)
    try:
        records = load_log(log_path, digest, lambda r: int(r["flight"]))
        for d in args.merge:
            records.update(load_log(d / RESULTS_LOG, digest, lambda r: int(r["flight"])))
        refs = load_log(ref_path, digest, lambda r: ref_key(r["mission"], r["sim_seed"]))
    except ValueError as e:
        print(f"fdir_campaign: {e}", file=sys.stderr)
        return hs_sil.EXIT_USAGE
    command = hs_sil.portable_command(os.environ.get("HS_MC_COMMAND") or shlex.join(["tools/sil/fdir_campaign.py", *argv_list]))
    nav = None
    if campaign.management:
        import sil_fdir  # management_nav

        nav = sil_fdir.management_nav(out)
    fsw_args = ("--nav", str(nav.resolve())) if nav is not None else ()
    started = time.monotonic()
    interrupted = False
    todo = [k for k in wanted if k not in records or records[k]["class"] == fc.INVALID_RUN]
    if todo and not args.report_only:
        if args.jobs < 1 or args.port_base < 1024 or args.port_base + args.jobs * mc.SLOT_STRIDE > 65535:
            print("fdir_campaign: --jobs must be >= 1 and the port slots inside 1024-65535", file=sys.stderr)
            return hs_sil.EXIT_USAGE
        first = missions[plans[todo[0]]["mission"]]
        tools = hs_sil.Tools(fsw=args.fsw.resolve(), sim=args.sim.resolve(), scenario=first.scenario,
                             sequence=first.sequence, vehicle=args.vehicle, fsw_config=args.fsw_config,
                             record_sensors=campaign.management)
        criteria = hs_sil.Criteria(command=command)
        print(f"fdir_campaign: {campaign.name}: {len(todo)} flight(s) to fly, {len(wanted) - len(todo)} done, "
              f"{args.jobs} job(s)", file=sys.stderr, flush=True)

        def fly(specs: list[hs_sil.RunSpec], where: Path, on_result: Any) -> bool:
            with open(os.devnull, "w", encoding="utf-8") as quiet:
                h = hs_sil.run_campaign_interruptible(
                    specs, tools, where, args.jobs, args.port_base, campaign.timeout_s, criteria, log=quiet,
                    slot_stride=mc.SLOT_STRIDE, on_result=on_result)
            return bool(h["interrupted"])

        # 1. The reference flights: fault-free, of each mission and seed a phase is drawn on.
        need = sorted({(plans[k]["mission"], plans[k]["sim_seed"]) for k in todo
                       if plans[k]["phase"] is not None and plans[k]["fault"] is not None
                       and ref_key(plans[k]["mission"], plans[k]["sim_seed"]) not in refs})
        if need:
            print(f"fdir_campaign: {len(need)} reference flight(s)", file=sys.stderr, flush=True)
            specs, by_label = [], {}
            for mission, seed in need:
                m = missions[mission]
                label = f"ref-{mission}-{seed}"
                specs.append(hs_sil.RunSpec(seed=seed, label=label, scenario=(ROOT / m.scenario).resolve(),
                                            sequence=(ROOT / m.sequence).resolve(), sim_args=m.sim_args,
                                            fsw_args=fsw_args))
                by_label[label] = (mission, seed)

            def on_ref(result: dict[str, Any]) -> None:
                mission, seed = by_label[result["name"]]
                rec = reference_of(result, mission, seed, digest)
                mc._append(ref_path, rec)
                refs[ref_key(mission, seed)] = rec
                if result.get("dir"):
                    shutil.rmtree(result["dir"], ignore_errors=True)

            interrupted = fly(specs, out / "reference", on_ref)
        # 2. The flights.
        attempt = [1]
        batch = [] if interrupted else todo
        while batch:
            specs, by_label = [], {}
            for k in batch:
                plan = plans[k]
                m = missions[plan["mission"]]
                ref = refs.get(ref_key(plan["mission"], plan["sim_seed"]))
                flown = resolve(campaign, plan, ref)
                label = f"flight-{k:05d}"
                run_dir = out / "flights" / label
                sim_args = list(m.sim_args)
                if flown["entries"]:
                    run_dir.mkdir(parents=True, exist_ok=True)
                    ftoml = run_dir / "faults.toml"
                    ftoml.write_text(faults_toml(flown["entries"]), encoding="utf-8")
                    sim_args += ["--faults", str(ftoml.resolve())]
                relay = (str(args.relay.resolve()), *flown["relay_args"]) if flown["relay_args"] else None
                specs.append(hs_sil.RunSpec(seed=plan["sim_seed"], label=label, scenario=(ROOT / m.scenario).resolve(),
                                            sequence=(ROOT / m.sequence).resolve(), sim_args=tuple(sim_args),
                                            fsw_args=fsw_args, relay=relay))
                by_label[label] = (k, flown)

            def on_result(result: dict[str, Any]) -> None:
                k, flown = by_label[result["name"]]
                plan = plans[k]
                rec = {"schema": SCHEMA, "digest": digest, **plan, "flown": flown, "attempt": attempt[0],
                       "refly": refly_command(campaign_path, k),
                       "wall_time_s": (result.get("metrics") or {}).get("wall_time_s")}
                rec.update(judge(campaign, plan, flown, result, args.replay, nav, args.vehicle))
                mc._append(log_path, rec)
                records[k] = rec
                if result.get("dir"):
                    safe = rec["class"] in campaign.safe_classes
                    if args.keep_flights == "failed" and safe:
                        shutil.rmtree(result["dir"], ignore_errors=True)
                    else:
                        mc.prune(Path(result["dir"]), args.keep_truth == "all"
                                 or (args.keep_truth == "failed" and not safe))
                if rec["class"] not in campaign.safe_classes:
                    print(f"fdir_campaign: flight {k}: {rec['class']}: {'; '.join(rec['reasons'])[:300]}\n"
                          f"  re-fly: {rec['refly']}", file=sys.stderr, flush=True)

            interrupted = fly(specs, out / "flights", on_result)
            batch = [k for k in batch if k in records and records[k]["class"] == fc.INVALID_RUN]
            if interrupted or attempt[0] > args.tool_retries:
                break
            attempt[0] += 1
    flown = [records[k] for k in wanted if k in records]
    full = {r["flight"] for r in flown} == set(range(1, campaign.flights + 1))
    stats = campaign_stats(campaign, flown)
    failures, notes = gate(campaign, stats, full)
    missing = len(wanted) - len(flown)
    if missing:
        failures.append(f"{missing} flight(s) not flown")
    report = {
        "schema": SCHEMA,
        "config": {"name": campaign.name, "type": campaign.type, "campaign": campaign_path, "seed": campaign.seed,
                   "flights": campaign.flights, "flights_flown": len(flown), "management": campaign.management,
                   "missions": [{"name": m.name, "role": m.role, "scenario": str(m.scenario),
                                 "sequence": str(m.sequence), "weight": m.weight} for m in campaign.missions],
                   "phases": list(campaign.phases), "cases": list(campaign.cases),
                   "safe_classes": list(campaign.safe_classes), "gate": campaign.gate, "command": command,
                   "jobs": args.jobs},
        "host": {"platform": sys.platform, "cpus": os.cpu_count(), "python": sys.version.split()[0]},
        "wall_time_s": time.monotonic() - started,
        "missing": missing,
        "gate": {"failures": failures, "notes": notes},
        "stats": stats,
        "flights": flown,
    }
    (out / "results.json").write_text(json.dumps(report, indent=1, default=mc._json_default) + "\n", encoding="utf-8")
    md = render_markdown(report)
    (out / "results.md").write_text(md, encoding="utf-8")
    (out / "summary.md").write_text("\n".join(summary_table(report)) + "\n", encoding="utf-8")
    print(md)
    o = stats["overall"]
    print(f"fdir_campaign: {campaign.name}: {o['safe']}/{o['counted']} safe, lower bound "
          f"{mc._pct(o['safe_lower_bound'])}; gate {'PASS' if not failures else 'FAIL (' + '; '.join(failures) + ')'}"
          f"; report in {out}/results.md", file=sys.stderr)
    if interrupted:
        return hs_sil.EXIT_INTERRUPTED
    return hs_sil.EXIT_OK if not failures else hs_sil.EXIT_FAILED


if __name__ == "__main__":
    sys.exit(main())
