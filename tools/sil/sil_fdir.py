#!/usr/bin/env python3
"""sil-fdir: the per-push stage-3 fault sample (docs/fdir.md sections 6 and 7.1).

46 flights, simplex:

* the catalogue cases S1-S14, S9c, L1-L5 and C1 once each on seed 1, with measurement management
  on (config/nav.toml with [management] enabled = true, passed to hs-fsw with --nav): hs-sim's
  per-unit sensor faults and leg-switch faults (sim/scenarios/faults/cases.toml: each case's
  fault table, scenario, sequence and hs-sim arguments);
* the three abort cases of section 4.5 on seeds 1-3: relay faults (hs-fsw-fault-relay,
  common-mode) in DIVERT and TERMINAL_DESCENT, moved here from fsw/tests/sil_faults.py. They
  fly section 4.5's stage-2 timeline (the stage-2 sequence, so management off; a relay fault
  reaches every unit alike, so management would change nothing but the timeline).
* the long-mission height cases H1-H4 of section 4.3 on seeds 1-2, management off (the fault on
  unit A) and on (on every unit): hover to 50 m, 60 s of hover, a height fault 0.3 s after the
  DESCENT entry; the regression guard of the lower-height rule's propellant bound.

Every flight records its sensor frames, and fsw's own nav replay (hs-fsw-nav-replay, with
management on) runs over them: fsw flies the same management code on the same frames
(FDIR-2), so the replay's isolations, with their MET, are the flight's. Each flight is gated
on (tools/sil/fdir_cases.toml):

* safety: the outcome class of section 7.2 is the case's (ON_TARGET, SAFE_ELSEWHERE, either,
  or REFUSED for the pad cases), judged at every contact by the simulator;
* the mode and fault gate: the modes fsw must enter and must never enter, the faults it
  must raise and may raise (any other FAULT_RAISED fails, LOOP_OVERRUN excepted);
* isolation: the units management must isolate, by kind, unit and reason, and no other;
  the time from the fault's onset to the first one within the case's latency_s;
* the NEES check: after every IMU isolation, the filter's NEES over position, velocity and
  attitude (9 states) against the truth stays within the 99 % chi-square bound for 2 s;
* C1: monitor bit 0 within monitor_s of the onset;
* the height cases: landed with at least the propellant reserve (config/vehicle.toml).

Standard library only. Usage (normally through scripts/sil-fdir.sh, which builds first):

    sil_fdir.py --fsw BUILD/hs-fsw --sim TARGET/release/hs-sim \\
        --relay BUILD/tests/hs-fsw-fault-relay --replay BUILD/hs-fsw-nav-replay \\
        --out out/sil-fdir --jobs 4 --port-base 45000

Exit code 0: every flight passed; 1: a flight failed; 2: usage error; 130: interrupted.
"""

from __future__ import annotations

import argparse
import dataclasses
import json
import math
import shlex
import sys
import time
import tomllib
from pathlib import Path
from typing import Any, Sequence

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(ROOT / "tools" / "nav"))

import fdir_classes as fc  # noqa: E402
import hs_sil  # noqa: E402

CATALOGUE = ROOT / "sim/scenarios/faults/cases.toml"
EXPECTATIONS = HERE / "fdir_cases.toml"
# The abort cases fly section 4.5's stage-2 timeline: the stage-2 sequence, management off.
STAGE2_PRECISION = ("sim/scenarios/precision_landing.toml", "config/sequences/precision_landing.toml")
ABORT_SEEDS = (1, 2, 3)
# The height cases fly the long mission of section 4.3 (the lower-height rule's propellant bound).
LONG_MISSION = ("sim/scenarios/hover.toml", "config/sequences/hover_50m_60s.toml")
LONG_SIM_ARGS = ("--duration-s", "300")
LONG_SEEDS = (1, 2)
LONG_ONSET = ("DESCENT", 0.3)  # the fault's onset: 0.3 s after fsw's DESCENT entry
SLOT_STRIDE = hs_sil.RELAY_FSW_PORT_OFFSET + hs_sil.PORT_SLOT_STRIDE  # room for the relay's hs-fsw
NEES_WINDOW_S = 2.0
INVALID_RETRIES = 2
# 99 % quantile of chi-square with 9 degrees of freedom (position, velocity, attitude).
CHI2_9_99 = 21.665994333461924


def management_nav(out: Path) -> Path:
    """config/nav.toml with [management] enabled = true, written to <out>."""
    text = (ROOT / "config/nav.toml").read_text(encoding="utf-8")
    lines = text.splitlines(keepends=True)
    section = None
    done = False
    for i, line in enumerate(lines):
        s = line.strip()
        if s.startswith("["):
            section = s
        elif section == "[management]" and s.split("#")[0].replace(" ", "") == "enabled=false":
            lines[i] = line.replace("enabled = false", "enabled = true", 1)
            done = True
    if not done:
        raise ValueError("config/nav.toml has no [management] enabled = false line")
    out.mkdir(parents=True, exist_ok=True)
    path = out / "nav_management.toml"
    path.write_text("".join(lines), encoding="utf-8")
    return path


def load_cases() -> list[dict[str, Any]]:
    """The 32 cases (21 catalogue, 3 abort, 8 height; 46 flights) with their expectations, in the order flown."""
    catalogue = {c["id"]: c for c in tomllib.loads(CATALOGUE.read_text(encoding="utf-8"))["case"]}
    expect = tomllib.loads(EXPECTATIONS.read_text(encoding="utf-8"))
    cases = []
    for cid, e in expect.items():
        e = dict(e, id=cid)
        if "relay" in e:
            e.update(scenario=STAGE2_PRECISION[0], sequence=STAGE2_PRECISION[1], sim_args=[],
                     seeds=list(ABORT_SEEDS), management=False,
                     relay_args=[*e["relay"], "--after-hover-s", f"{e['after_hover']:g}"])
        elif "height" in e:
            if not isinstance(e.get("management"), bool):
                raise ValueError(f"{cid}: management = true or false missing")
            e.update(scenario=LONG_MISSION[0], sequence=LONG_MISSION[1], sim_args=list(LONG_SIM_ARGS),
                     seeds=list(LONG_SEEDS), relay_args=None, reserve=True)
        else:
            c = catalogue.get(cid)
            if c is None:
                raise ValueError(f"{EXPECTATIONS.name}: {cid} is not in {CATALOGUE.name}")
            e.update(scenario=c["scenario"], sequence=c["sequence"], seeds=[1], relay_args=None, management=True,
                     sim_args=["--faults", str(Path("sim/scenarios/faults") / c["faults"]), *c.get("sim_args", [])])
        if e["class"] not in ("ON_TARGET", "SAFE_ELSEWHERE", "SAFE", "REFUSED"):
            raise ValueError(f"{cid}: unknown class {e['class']!r}")
        cases.append(e)
    missing = sorted(set(catalogue) - set(expect))
    if missing:
        raise ValueError(f"{EXPECTATIONS.name}: no expectations for {missing}")
    return cases


def specs_of(cases: Sequence[dict[str, Any]], nav: Path, relay: Path | None, out: Path) -> list[hs_sil.RunSpec]:
    specs = []
    for c in cases:
        for seed in c["seeds"]:
            label = c["id"] if len(c["seeds"]) == 1 else f"{c['id']}-seed-{seed}"
            relay_cmd = None
            sim_args = tuple(c["sim_args"])
            if "height" in c:
                sim_args = ("--faults", str(height_faults(c, out)), *sim_args)
            if c["relay_args"] is not None:
                # The relay records the frames fsw received (fsw/tests/sil_faults.py does the same).
                relay_cmd = (str(relay), *c["relay_args"], "--record", str(out / label / RELAY_RECORDS))
            specs.append(hs_sil.RunSpec(
                seed=seed, label=label, scenario=ROOT / c["scenario"], sequence=ROOT / c["sequence"],
                sim_args=sim_args, fsw_args=("--nav", str(nav)) if c["management"] else (),
                relay=relay_cmd))
    return specs


def height_faults(case: dict[str, Any], out: Path) -> Path:
    """<out>/<case>.faults.toml: a height case's fault table, its onset 0.3 s after DESCENT."""
    f = dict(case["height"], id=case["id"], after=LONG_ONSET[0], onset_s=LONG_ONSET[1])
    lines = ["[[faults]]"]
    for k, v in f.items():
        lines.append(f"{k} = {json.dumps(v)}")  # strings, numbers and lists are TOML as JSON writes them
    out.mkdir(parents=True, exist_ok=True)
    path = out / f"{case['id']}.faults.toml"
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return path


def propellant_reserve(vehicle: Path) -> float:
    """[vehicle] propellant_reserve_kg of config/vehicle.toml."""
    data = tomllib.loads(vehicle.read_text(encoding="utf-8"))
    for table in data.values():
        if isinstance(table, dict) and "propellant_reserve_kg" in table:
            return float(table["propellant_reserve_kg"])
    raise ValueError(f"{vehicle}: no propellant_reserve_kg")


RELAY_RECORDS = "relay-records.bin"
SENSOR_LOG_HEADER = 64  # bytes of the .hssens file header (docs/nav.md section 10.1)


def received_log(run_dir: Path) -> Path | None:
    """<run>/<run>.hssens: the frames fsw received, for the management replay and the nav
    cross-check. hs-sim's own log, or with a relay its header and the relay's records."""
    sim_log = run_dir / "sim" / hs_sil.SENSOR_LOG
    if not sim_log.is_file():
        return None
    out = run_dir / f"{run_dir.name}.hssens"
    records = run_dir / RELAY_RECORDS
    if records.is_file():
        out.write_bytes(sim_log.read_bytes()[:SENSOR_LOG_HEADER] + records.read_bytes())
        records.unlink()
    elif not out.is_file():
        out.write_bytes(sim_log.read_bytes())
    return out


def onset_met(summary: dict[str, Any] | None, result: dict[str, Any]) -> float | None:
    """The fault's onset: the first armed entry of summary.json "faults", or the relay's."""
    faults = (summary or {}).get("faults") or []
    mets = [f["onset_met_s"] for f in faults if f.get("onset_met_s") is not None]
    if mets:
        return min(mets)
    relay = result.get("relay") or {}
    return relay.get("fault_start_met_s")


def nees_after(run_dir: Path, hsnav: Path, iso_met_s: float, window_s: float = NEES_WINDOW_S) -> dict[str, Any]:
    """The filter's 9-state NEES against the truth over the window after an isolation."""
    import check_flight as cf  # tools/nav
    import navfiles

    truth = cf.read_truth(run_dir / "sim" / "truth.csv")
    com = cf.read_com_offset(run_dir / "sim" / "summary.json")
    _, records = navfiles.read_nav_output(hsnav.read_bytes())
    values = []
    for rec in records:
        met = rec["met_us"] / 1e6
        if met <= iso_met_s or met > iso_met_s + window_s:
            continue
        t = truth.get(rec["tick"])
        if t is None:
            continue
        t = cf.nominal_com_truth(t, com)
        s = rec["state"]
        err = [t["p"][i] - s[i] for i in range(3)] + [t["v"][i] - s[3 + i] for i in range(3)]
        err += cf.attitude_error(s[6:10], t["q"])
        values.append(cf.nees(err, rec["covariance"]))
    if not values:
        return {"samples": 0, "max": None, "mean": None, "over": 0}
    return {"samples": len(values), "max": max(values), "mean": sum(values) / len(values),
            "over": sum(v > CHI2_9_99 for v in values)}


def judge(case: dict[str, Any], result: dict[str, Any], replay: Path, nav: Path, vehicle: Path) -> dict[str, Any]:
    """The record of one flight: its class, isolations, latencies and failures."""
    run_dir = Path(result["dir"])
    summary_path = run_dir / "sim" / "summary.json"
    summary = json.loads(summary_path.read_text(encoding="utf-8")) if summary_path.is_file() else None
    events = None
    if (run_dir / hs_sil.EVENT_LOG).is_file():
        import montecarlo  # read_events, TOOL_FAILURE_PREFIXES

        events = montecarlo.read_events(run_dir / hs_sil.EVENT_LOG)
        for e in events:
            e["code"] = int(e.get("code") or 0)
            e["value"] = float(e.get("value") or 0.0)
        tool = [f for f in result.get("failures") or [] if f.startswith(montecarlo.TOOL_FAILURE_PREFIXES)]
        tool += [f for f in fc.lost_events(result, events) if f not in tool]
    else:
        tool = list(result.get("failures") or []) or ["no events.csv"]
    cls, reasons = fc.classify(summary, events, tool, fc.fsw_crash(result, summary))
    rec: dict[str, Any] = {"case": case["id"], "run": result["name"], "seed": result["seed"], "class": cls,
                           "reasons": reasons, "failures": []}
    fail = rec["failures"]
    if cls == fc.INVALID_RUN:
        fail.append("invalid run: " + "; ".join(reasons))
        return rec
    if summary is not None:
        rec["propellant_kg"] = summary.get("propellant_remaining_kg")
    if case.get("reserve"):
        reserve = propellant_reserve(vehicle)
        left = rec.get("propellant_kg")
        if left is None or left < reserve:
            fail.append(f"landed with {left if left is None else f'{left:.1f}'} kg of propellant, "
                        f"below the {reserve:g} kg reserve")
    want = case["class"]
    ok = cls in fc.SAFE if want == "SAFE" else cls == want
    if not ok:
        fail.append(f"class {cls}, expected {want}" + (f" ({'; '.join(reasons)})" if reasons else ""))
    events = events or []
    entered = fc.modes_entered(events)
    rec["modes"] = entered
    for m in case.get("modes", {}).get("require", []):
        if m not in entered:
            fail.append(f"mode {m} never entered")
    for m in case.get("modes", {}).get("forbid", []):
        if m in entered:
            fail.append(f"mode {m} entered")
    raised = fc.faults_raised(events)
    rec["faults"] = raised
    fl = case.get("faults", {})
    for f in fl.get("require", []):
        if f not in raised:
            fail.append(f"fault {f} never raised")
    allowed = set(fl.get("require", [])) | set(fl.get("allow", [])) | set(fc.HOST_FAULTS)
    for f in raised:
        if f not in allowed:
            fail.append(f"fault {f} raised")
    # Management, from the flight's own sensor log.
    log = received_log(run_dir)
    mgmt = fc.replay_management(replay, log, nav, run_dir, vehicle) if log is not None else \
        {"isolations": [], "monitor": [], "hsnav": None, "error": "no sensor log"}
    if mgmt["error"]:
        fail.append(mgmt["error"])
        return rec
    isolations = mgmt["isolations"]
    rec["isolations"] = isolations
    onset = onset_met(summary, result)
    rec["onset_met_s"] = onset
    got = [f"{i['kind']} {i['unit']} {i['reason']}" for i in isolations]
    required = list(case.get("isolate", []))
    optional = list(case.get("isolate_optional", []))
    for want_iso in required:
        if want_iso not in got:
            fail.append(f"no isolation {want_iso} (isolated: {', '.join(got) or 'none'})")
    for g in got:
        if g not in required and g not in optional:
            fail.append(f"unexpected isolation {g}")
    if required and onset is not None:
        first = next((i for i in isolations if f"{i['kind']} {i['unit']} {i['reason']}" == required[0]), None)
        if first is not None:
            rec["latency_s"] = round(first["met_s"] - onset, 3)
            if "latency_s" in case and rec["latency_s"] > case["latency_s"]:
                fail.append(f"{required[0]} {rec['latency_s']:.3f} s after onset, limit {case['latency_s']} s")
    if "monitor_s" in case:
        bit0 = next((m for m in mgmt["monitor"] if m["flags"] & 1), None)
        rec["monitor_latency_s"] = None if bit0 is None or onset is None else round(bit0["met_s"] - onset, 2)
        lat = rec["monitor_latency_s"]
        if lat is None or lat > case["monitor_s"]:
            when = "never set" if lat is None else f"set {lat} s after onset"
            fail.append(f"monitor bit 0 {when}, limit {case['monitor_s']} s")
    # The NEES check after every IMU isolation.
    rec["nees"] = []
    for i in isolations:
        if i["kind"] != "IMU":
            continue
        n = nees_after(run_dir, mgmt["hsnav"], i["met_s"])
        n["unit"] = i["unit"]
        rec["nees"].append(n)
        if n["samples"] == 0:
            fail.append(f"NEES: no samples in the {NEES_WINDOW_S:g} s after IMU {i['unit']}'s isolation")
        elif n["over"]:
            fail.append(f"NEES after IMU {i['unit']}'s isolation: {n['over']} of {n['samples']} samples above "
                        f"{CHI2_9_99:.2f} (max {n['max']:.1f})")
    return rec


def report(records: list[dict[str, Any]], minutes: float, jobs: int, command: str) -> tuple[str, bool]:
    ok = all(not r["failures"] for r in records)
    lines = [
        f"## sil-fdir: {len(records)} flights, simplex (catalogue cases management on, abort cases off, height cases both): "
        f"{'PASS' if ok else 'FAIL'}",
        "",
        f"{minutes:.1f} min with {jobs} in parallel. `{command}`",
        "",
        "| Flight | Class | Modes after ARMED | Faults | Isolations (latency from onset) | NEES max (2 s after) "
        "| Propellant left [kg] | Result |",
        "|---|---|---|---|---|---|---|---|",
    ]
    for r in records:
        modes = " > ".join(m for m in r.get("modes", []) if m not in ("IDLE", "ARMED"))
        isos = ", ".join(f"{i['kind']} {i['unit']} {i['reason']}" for i in r.get("isolations", [])) or "none"
        if r.get("latency_s") is not None:
            isos += f" ({r['latency_s']:.2f} s)"
        if r.get("monitor_latency_s") is not None:
            isos += f"; monitor bit 0 after {r['monitor_latency_s']:.1f} s"
        nees = ", ".join(f"{n['max']:.1f}" for n in r.get("nees", []) if n.get("max") is not None) or "-"
        res = "pass" if not r["failures"] else "**FAIL**: " + "; ".join(r["failures"])
        left = "-" if r.get("propellant_kg") is None else f"{r['propellant_kg']:.0f}"
        lines.append(f"| {r['run']} | {r['class']} | {modes} | {', '.join(r.get('faults', [])) or '-'} | {isos} "
                     f"| {nees} | {left} | {res} |")
    lines.append("")
    return "\n".join(lines), ok


def main(argv: Sequence[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("--fsw", type=Path, required=True)
    p.add_argument("--sim", type=Path, required=True)
    p.add_argument("--relay", type=Path, required=True, help="hs-fsw-fault-relay (the abort cases)")
    p.add_argument("--replay", type=Path, required=True, help="hs-fsw-nav-replay (the management replay)")
    p.add_argument("--out", type=Path, default=Path("out/sil-fdir"))
    p.add_argument("--jobs", type=int, default=4)
    p.add_argument("--port-base", type=int, default=45000,
                   help="first port; the flights use --port-base to --port-base + 400 x jobs - 1")
    p.add_argument("--cases", default=None, help="comma-separated case ids (default: all)")
    p.add_argument("--timeout", type=float, default=180.0, help="wall-clock limit per flight [s]")
    p.add_argument("--vehicle", type=Path, default=ROOT / "config/vehicle.toml")
    p.add_argument("--fsw-config", type=Path, default=ROOT / "fsw/config/fsw.toml")
    p.add_argument("--render-export", action="store_true",
                   help="also write each flight's 3D render export to <out>/<flight>/sim/render (hs-sim --render-export)")
    args = p.parse_args(argv)
    if args.jobs < 1 or args.port_base < 1024 or args.port_base + SLOT_STRIDE * args.jobs > 65536:
        p.error("--jobs must be >= 1 and the port slots inside 1024-65535")
    try:
        cases = load_cases()
    except (ValueError, KeyError, OSError) as e:
        p.error(str(e))
    if args.cases:
        wanted = args.cases.split(",")
        unknown = sorted(set(wanted) - {c["id"] for c in cases})
        if unknown:
            p.error(f"unknown case(s) {unknown}")
        cases = [c for c in cases if c["id"] in wanted]
    args.out.mkdir(parents=True, exist_ok=True)
    nav = management_nav(args.out)
    specs = specs_of(cases, nav, args.relay, args.out)
    if args.render_export:  # files beside the logs; nothing the simulator computes changes
        specs = [dataclasses.replace(s, sim_args=(*s.sim_args, "--render-export",
                                                  str(args.out / s.name / "sim" / "render"))) for s in specs]
    by_label = {}
    for c in cases:
        for s in c["seeds"]:
            by_label[c["id"] if len(c["seeds"]) == 1 else f"{c['id']}-seed-{s}"] = c
    tools = hs_sil.Tools(fsw=args.fsw, sim=args.sim, scenario=ROOT / STAGE2_PRECISION[0],
                         sequence=ROOT / STAGE2_PRECISION[1],
                         vehicle=args.vehicle, fsw_config=args.fsw_config, record_sensors=True)
    command = hs_sil.portable_command(shlex.join(["tools/sil/sil_fdir.py", *(argv if argv is not None else sys.argv[1:])]))
    started = time.monotonic()
    by_name: dict[str, dict[str, Any]] = {}
    todo = list(specs)
    camp: dict[str, Any] = {}
    # A run that failed for a host reason (INVALID_RUN: lost telemetry events, a port clash) says
    # nothing about fsw; the flight is deterministic, so fly it again, up to INVALID_RETRIES times.
    for attempt in range(1 + INVALID_RETRIES):
        camp = hs_sil.run_campaign_interruptible(todo, tools, args.out, args.jobs, args.port_base, args.timeout,
                                                 hs_sil.Criteria(command=command), slot_stride=SLOT_STRIDE)
        results = {r["name"]: r for r in camp["runs"]}
        for spec in todo:
            r = results.get(spec.name)
            case = by_label[spec.name]
            if r is None or "dir" not in r:
                rec = {"case": case["id"], "run": spec.name, "seed": spec.seed, "class": fc.INVALID_RUN,
                       "failures": ["not flown: " + "; ".join((r or {}).get("failures", []))]}
            else:
                rec = judge(case, r, args.replay, nav if case["management"] else ROOT / "config/nav.toml",
                            args.vehicle)
            rec["attempt"] = attempt + 1
            by_name[spec.name] = rec
        todo = [s for s in todo if by_name[s.name]["class"] == fc.INVALID_RUN]
        if not todo or camp.get("interrupted"):
            break
        print(f"sil-fdir: flying {len(todo)} invalid run(s) again", file=sys.stderr, flush=True)
    minutes = (time.monotonic() - started) / 60.0
    records = [by_name[s.name] for s in specs]
    md, ok = report(records, minutes, args.jobs, command)
    (args.out / "report.md").write_text(md, encoding="utf-8")
    (args.out / "results.json").write_text(json.dumps(records, indent=2, default=str) + "\n", encoding="utf-8")
    print(md)
    if camp.get("interrupted"):
        return hs_sil.EXIT_INTERRUPTED
    return hs_sil.EXIT_OK if ok else hs_sil.EXIT_FAILED


if __name__ == "__main__":
    sys.exit(main())
