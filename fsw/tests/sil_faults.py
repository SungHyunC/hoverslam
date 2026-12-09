#!/usr/bin/env python3
"""SIL sensor-fault cases: hs-sim and hs-fsw with hs-fsw-fault-relay between them.

The first seven cases fly the hover demo (config/sequences/hover_demo.toml,
sim/scenarios/hover.toml) and inject a sensor fault 2 s into HOVER through the relay
(fsw/tests/fault_relay.cpp):

    receiver-jump-3s         every GNSS fix measured in a 3 s window is off by (15, 0, 8) m
    receiver-jump-permanent  the same offset for the rest of the flight
    altimeter-plus-8m        every altimeter sample from then on reads 8 m long
    receiver-ramp-20s        the (15, 0, 8) m offset grows linearly over 20 s, then stays
    receiver-ramp-60s        the same over 60 s (a slow drift: longer than the flight)
    gnss-outage-3s           no GNSS fix measured in a 3 s window reaches fsw
    gnss-outage-8s           the same for 8 s

and, not in the default set (--cases altimeter-under-read; CI flies it in a step of its own):

    altimeter-under-read     every altimeter sample reads 0.4 m short from the first one below
                             0.8 m on the way down (issue #18's case): fsw must not cut the
                             engine above the ground (docs/fdir.md section 3.8, FDIR-11)

The last four fly the LAND_AT mission (config/sequences/precision_landing.toml,
sim/scenarios/precision_landing.toml: HOVER at MET 12.98 s, LAND_AT at 14.0 s, the terminal
gate at about 26.7 s) with the onset in the phase their name gives. They are the regression
cases of the stage-3 relay-fault campaign's crash classes (docs/fsw/README.md, "Abort" and
"Touchdown assessment"):

    divert-gnss-outage-8s              R6: no fix for 8 s from 9.2 s after HOVER entry, in
                                       DIVERT at about 18 m, 4.5 m/s horizontally, sinking 6 m/s
                                       (the abort from divert speed: lateral crashes before
                                       the arrest)
    divert-receiver-jump-down-permanent  R2 with the vertical part downward: (15, 0, -8) m from
                                       9.2 s after HOVER entry for good (the raw-GNSS tip-over
                                       check cut the engine in the air before it needed the
                                       other sensors to agree)
    terminal-altimeter-plus-8m         R3: the altimeter 8 m long from 14.5 s after HOVER
                                       entry, 0.8 s into TERMINAL_DESCENT at about 7 m (below
                                       the gate: the abort keeps the backup's gated height and
                                       lands; a regression guard of that path, it lands without
                                       the stalled-descent touchdown too)
    terminal-altimeter-plus-30cm       the altimeter 0.3 m long from the same moment: NAV_INVALID,
                                       ABORT on GNSS heights that read high, so the descent
                                       stalls on the ground and only the stalled-descent
                                       touchdown stops the engine (without it the engine ran on
                                       the ground and the vehicle skidded up to 128 m)

The jumps, the altimeter and the 20 s ramp make the navigation filter INVALID; fsw aborts
into the fallback descent on the gated backup estimator and stays on it until touchdown
(docs/icd.md section 9.1). The 60 s ramp is not detected while it matters: the filter takes the
slow drift into its receiver bias estimate b_p (docs/nav.md section 7.4) and stays NOMINAL. It
may be caught only after touchdown, or not in flight at all: on seeds 1 to 3 the filter became
INVALID 0.7 to 2.0 s before touchdown, on seed 7 0.16 s after LANDED. The vehicle lands off the
launch pad by the part of the drift b_p has not taken up. An outage aborts on GNSS_LOST with the
filter DEGRADED, not INVALID. Per case the script reports the touchdown
speeds (hs-sim's assessment), the horizontal distances from where the abort began and from
the launch point to where the vehicle touched down (hs-sim's truth.csv), whether fsw sent
HARD_IMPACT and which IMPACT_* events followed it, the faults fsw raised, and its NAV_INVALID, NAV_RESET and backup-gate numbers,
per run and per case. A NAV_RESET event's value is the distance the reset moved the position
estimate; the reset subtracts the bias estimate b_p from the fix, so the distance includes it.

hs-sim records the frames it sends, before the relay changes them, so each run directory also
gets <case>-seed-<n>.hssens: hs-sim's log header and the frames fsw received (the relay's
--record), for the replay tools (docs/nav.md section 10.3).

    python3 fsw/tests/sil_faults.py --fsw BUILD/hs-fsw --sim TARGET/release/hs-sim \\
        --relay BUILD/tests/hs-fsw-fault-relay [--seeds 1-3] [--jobs 4] [--out out/sil-faults]

The tables also go to <out>/report.md, and every run's numbers to <out>/results.json.

Ports: each of the --jobs workers owns one slot of 400 ports from --port-base (hs-sim on the
slot's base, hs-fsw 200 above it, the relay between them), and a run takes a free slot for its
duration. All runs together use --port-base to --port-base + 400 x jobs - 1.

Exit code 0: every case touched down inside hs-sim's limits without HARD_IMPACT or any IMPACT_*
event (as the precision gate, tools/sil/hs_sil.py); 1 otherwise.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import queue
import re
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]

# The missions: (sequence, scenario).
MISSIONS = {
    "hover": ("config/sequences/hover_demo.toml", "sim/scenarios/hover.toml"),
    "precision": ("config/sequences/precision_landing.toml", "sim/scenarios/precision_landing.toml"),
}
# Per case: the relay's fault arguments, the mission, and the onset after HOVER entry [s].
CASES = {
    "receiver-jump-3s": (["--gnss-offset", "15,0,8", "--duration-s", "3"], "hover", 2.0),
    "receiver-jump-permanent": (["--gnss-offset", "15,0,8", "--duration-s", "inf"], "hover", 2.0),
    "altimeter-plus-8m": (["--altimeter-offset", "8", "--duration-s", "inf"], "hover", 2.0),
    "receiver-ramp-20s": (
        ["--gnss-offset", "15,0,8", "--ramp-s", "20", "--duration-s", "inf"], "hover", 2.0),
    "receiver-ramp-60s": (
        ["--gnss-offset", "15,0,8", "--ramp-s", "60", "--duration-s", "inf"], "hover", 2.0),
    "gnss-outage-3s": (["--gnss-outage", "--duration-s", "3"], "hover", 2.0),
    "gnss-outage-8s": (["--gnss-outage", "--duration-s", "8"], "hover", 2.0),
    "divert-gnss-outage-8s": (["--gnss-outage", "--duration-s", "8"], "precision", 9.2),
    "divert-receiver-jump-down-permanent": (
        ["--gnss-offset", "15,0,-8", "--duration-s", "inf"], "precision", 9.2),
    "terminal-altimeter-plus-8m": (
        ["--altimeter-offset", "8", "--duration-s", "inf"], "precision", 14.5),
    "terminal-altimeter-plus-30cm": (
        ["--altimeter-offset", "0.3", "--duration-s", "inf"], "precision", 14.5),
    "altimeter-under-read": (
        ["--altimeter-offset", "-0.4", "--below-range-m", "0.8", "--duration-s", "inf"], "hover",
        2.0),
}
# The default campaign: CI's sil-faults step and the nav cross-check's fault logs.
DEFAULT_CASES = [c for c in CASES if c != "altimeter-under-read"]
ABORT = 7  # FlightMode.ABORT in truth.csv's mode column (interface/messages.toml)
SENSOR_LOG_HEADER = 64  # bytes (docs/nav.md section 10.1)

_GATES_RE = re.compile(
    r"backup gates rejected GNSS (?P<gnss>\d+) of (?P<gnss_n>\d+) \(max d2 (?P<gnss_d2>[\d.]+)\), "
    r"altimeter (?P<alt>\d+) of (?P<alt_n>\d+) \(max d2 (?P<alt_d2>[\d.]+)\)"
)
_FILTER_RE = re.compile(
    r"nav filter step mean (?P<mean>[\d.]+) us, p99 <= (?P<p99>\d+) us, max (?P<max>\d+) us, "
    r"final status (?P<status>\w+), resets (?P<resets>\d+)"
)


def parse_seeds(text: str) -> list[int]:
    seeds: list[int] = []
    for part in text.split(","):
        lo, _, hi = part.partition("-")
        seeds += list(range(int(lo), int(hi or lo) + 1))
    return seeds


def run_case(args: argparse.Namespace, case: str, seed: int, slot: int) -> dict:
    run_dir = args.out / f"{case}-seed-{seed:04d}"
    sim_out = run_dir / "sim"
    sim_out.mkdir(parents=True, exist_ok=True)
    for stale in (sim_out / "summary.json", run_dir / "relay.json"):
        stale.unlink(missing_ok=True)
    sim_base = args.port_base + 400 * slot
    fsw_base = sim_base + 200
    fault_args, mission, after_hover_s = CASES[case]
    sequence, scenario = MISSIONS[mission]
    fsw_cmd = [
        str(args.fsw),
        "--vehicle", str(ROOT / "config/vehicle.toml"),
        "--config", str(ROOT / "fsw/config/fsw.toml"),
        "--sequence", str(ROOT / sequence),
        "--port-base", str(fsw_base),
    ]
    relay_cmd = [
        str(args.relay),
        "--sim-port-base", str(sim_base),
        "--fsw-port-base", str(fsw_base),
        "--after-hover-s", f"{after_hover_s:g}",
        "--out", str(run_dir / "relay.json"),
        "--record", str(run_dir / "relay-records.bin"),
        *fault_args,
    ]
    sim_cmd = [
        str(args.sim),
        "--scenario", str(ROOT / scenario),
        "--vehicle", str(ROOT / "config/vehicle.toml"),
        "--seed", str(seed),
        "--pacing", "afap",
        "--port-base", str(sim_base),
        "--out-dir", str(sim_out),
        "--no-truth-udp",
        "--record-sensors", str(sim_out / "sensors.hssens"),
    ]
    with open(run_dir / "fsw.log", "wb") as fsw_log, open(run_dir / "sim.log", "wb") as sim_log, open(
        run_dir / "relay.log", "wb"
    ) as relay_log:
        fsw = subprocess.Popen(fsw_cmd, stdout=fsw_log, stderr=subprocess.STDOUT)
        relay = subprocess.Popen(relay_cmd, stdout=relay_log, stderr=subprocess.STDOUT)
        time.sleep(0.5)  # both bound before the sim says hello, also with --jobs
        sim = subprocess.Popen(sim_cmd, stdout=sim_log, stderr=subprocess.STDOUT)
        try:
            sim.wait(timeout=args.timeout_s)
            fsw.wait(timeout=10)
            relay.wait(timeout=30)
        finally:
            for p in (sim, fsw, relay):
                if p.poll() is None:
                    p.kill()
                    p.wait()
    sim_log, records = sim_out / "sensors.hssens", run_dir / "relay-records.bin"
    if sim_log.is_file() and records.is_file():
        header = sim_log.read_bytes()[:SENSOR_LOG_HEADER]
        (run_dir / f"{run_dir.name}.hssens").write_bytes(header + records.read_bytes())
        records.unlink()
    return score(case, seed, run_dir)


def score(case: str, seed: int, run_dir: Path) -> dict:
    sim_out = run_dir / "sim"
    summary = json.loads((sim_out / "summary.json").read_text(encoding="utf-8"))
    relay = json.loads((run_dir / "relay.json").read_text(encoding="utf-8"))
    fsw_log = (run_dir / "fsw.log").read_text(encoding="utf-8", errors="replace")
    td = summary.get("touchdown") or {}
    # Every contact is judged, as hs_sil does: a hop must not hide a harder first contact.
    contacts = summary.get("touchdowns")
    envelope = summary.get("touchdown_envelope")
    if td and (not contacts or envelope is None):
        raise SystemExit(f"{sim_out / 'summary.json'}: a touchdown but no touchdowns/touchdown_envelope "
                         "(an hs-sim older than this script)")
    contacts = contacts or []
    envelope = envelope or {}
    start_xy = abort_xy = touchdown_xy = None
    with open(sim_out / "truth.csv", newline="", encoding="utf-8") as f:
        last = None
        for row in csv.DictReader(f):
            last = row
            if start_xy is None:
                start_xy = (float(row["pos_x_m"]), float(row["pos_y_m"]))
            if abort_xy is None and int(row["mode"]) == ABORT:
                abort_xy = (float(row["pos_x_m"]), float(row["pos_y_m"]))
            if td and touchdown_xy is None and int(row["tick"]) >= int(td["tick"]):
                touchdown_xy = (float(row["pos_x_m"]), float(row["pos_y_m"]))
        if touchdown_xy is None and last is not None:
            touchdown_xy = (float(last["pos_x_m"]), float(last["pos_y_m"]))
    events = relay.get("events", [])

    def first(kind: str, fault: str) -> float | None:
        return next((e["met_s"] for e in events if e["kind"] == kind and e["fault"] == fault), None)

    def count(kind: str, fault: str) -> int:
        return sum(1 for e in events if e["kind"] == kind and e["fault"] == fault)

    raised: list[str] = []
    for e in events:
        if e["kind"] == "FAULT_RAISED" and e["fault"] not in raised:
            raised.append(e["fault"])

    gates = _GATES_RE.search(fsw_log)
    filt = _FILTER_RE.search(fsw_log)
    reset_values = [e["value"] for e in events if e["kind"] == "INFO" and e["code"] == "NAV_RESET"]
    result = {
        "case": case,
        "seed": seed,
        "sim_pass": bool((summary.get("pass") or {}).get("overall", summary.get("pass"))),
        "end": (summary.get("end") or {}).get("kind"),
        "touchdown_vertical_mps": envelope.get("vertical_speed_mps"),
        "touchdown_lateral_mps": envelope.get("lateral_speed_mps"),
        "touchdown_count": len(contacts),
        "touchdown_ok": bool(contacts)
        and all(c.get("vertical_ok") and c.get("lateral_ok") and c.get("tilt_ok") for c in contacts),
        "abort_to_touchdown_m": (
            math.hypot(touchdown_xy[0] - abort_xy[0], touchdown_xy[1] - abort_xy[1])
            if abort_xy and touchdown_xy
            else None
        ),
        "start_to_touchdown_m": (
            math.hypot(touchdown_xy[0] - start_xy[0], touchdown_xy[1] - start_xy[1])
            if start_xy and touchdown_xy
            else None
        ),
        "hard_impact": sum(1 for e in events if e["kind"] == "INFO" and e["code"] == "HARD_IMPACT"),
        "impact_events": [
            f"{e['code']} {e['value']:.2f}"
            for e in events
            if e["kind"] == "INFO" and str(e["code"]).startswith("IMPACT_")
        ],
        "touchdown_event": sum(1 for e in events if e["kind"] == "INFO" and e["code"] == "TOUCHDOWN"),
        "fault_start_met_s": relay.get("fault_start_met_s"),
        "nav_invalid_raised_met_s": first("FAULT_RAISED", "NAV_INVALID"),
        "nav_invalid_cleared_met_s": first("FAULT_CLEARED", "NAV_INVALID"),
        "nav_invalid_episodes": count("FAULT_RAISED", "NAV_INVALID"),
        "nav_invalid_cleared": count("FAULT_CLEARED", "NAV_INVALID"),
        "faults_raised": raised,
        "nav_reset_events": len(reset_values),
        "nav_reset_max_m": max(reset_values) if reset_values else None,
        "nav_resets": (relay.get("final") or {}).get("nav_resets"),
        "final_mode": (relay.get("final") or {}).get("mode"),
        "backup_gnss_rejected": int(gates["gnss"]) if gates else None,
        "backup_altimeter_rejected": int(gates["alt"]) if gates else None,
        "filter_step_mean_us": float(filt["mean"]) if filt else None,
    }
    return result


def fmt(v, digits: int = 2) -> str:
    if v is None:
        return "-"
    if isinstance(v, bool):
        return "yes" if v else "no"
    if isinstance(v, float):
        return f"{v:.{digits}f}"
    return str(v)


def span(values: list, digits: int = 2) -> str:
    """min-max of the values that are known, or the value if they are all equal."""
    known = [v for v in values if v is not None]
    if not known:
        return "-"
    lo, hi = fmt(min(known), digits), fmt(max(known), digits)
    return lo if lo == hi else f"{lo}\u2013{hi}"


def run_table(results: list[dict]) -> list[str]:
    lines = [
        "| Case | Seed | Touchdown vertical [m/s] | lateral [m/s] | Abort start to touchdown [m] | "
        "Launch point to touchdown [m] | HARD_IMPACT | IMPACT_* | Faults raised | NAV_INVALID episodes / cleared | "
        "first raised / cleared [s] | NAV_RESET events / resets | Largest NAV_RESET [m] | "
        "Backup rejected GNSS / altimeter | Final mode |",
        "|---|---:|---:|---:|---:|---:|---|---|---|---|---|---|---:|---|---|",
    ]
    for r in results:
        lines.append(
            f"| {r['case']} | {r['seed']} | {fmt(r['touchdown_vertical_mps'])} | "
            f"{fmt(r['touchdown_lateral_mps'])} | {fmt(r['abort_to_touchdown_m'])} | "
            f"{fmt(r['start_to_touchdown_m'])} | "
            f"{'yes' if r['hard_impact'] else 'no'} | {', '.join(r['impact_events']) or '-'} | "
            f"{', '.join(r['faults_raised']) or '-'} | "
            f"{r['nav_invalid_episodes']} / {r['nav_invalid_cleared']} | "
            f"{fmt(r['nav_invalid_raised_met_s'])} / {fmt(r['nav_invalid_cleared_met_s'])} | "
            f"{r['nav_reset_events']} / {fmt(r['nav_resets'])} | {fmt(r['nav_reset_max_m'])} | "
            f"{fmt(r['backup_gnss_rejected'])} / {fmt(r['backup_altimeter_rejected'])} | {r['final_mode']} |"
        )
    return lines


def case_table(results: list[dict], cases: list[str]) -> list[str]:
    """One row per case over its seeds, in the format of the PR #13 review."""
    lines = [
        "| Case | Touchdown v / lateral [m/s] | Abort start \u2192 touchdown [m] | "
        "Launch point \u2192 touchdown [m] | HARD_IMPACT | IMPACT_* | Faults raised | NAV_INVALID episodes | "
        "NAV_RESET events / resets | Largest NAV_RESET [m] |",
        "|---|---|---|---|---|---|---|---|---|---|",
    ]
    for case in cases:
        rs = [r for r in results if r["case"] == case]
        if not rs:
            continue
        faults: list[str] = []
        for r in rs:
            faults += [f for f in r["faults_raised"] if f not in faults]
        still = sum(1 for r in rs if r["nav_invalid_episodes"] > r["nav_invalid_cleared"])
        episodes = span([r["nav_invalid_episodes"] for r in rs])
        if still:
            episodes += f" ({still} of {len(rs)} active at the end)"
        hard = sum(1 for r in rs if r["hard_impact"])
        impacts = sum(1 for r in rs if r["impact_events"])
        lines.append(
            f"| {case} | {span([r['touchdown_vertical_mps'] for r in rs])} / "
            f"{span([r['touchdown_lateral_mps'] for r in rs])} | "
            f"{span([r['abort_to_touchdown_m'] for r in rs])} | "
            f"{span([r['start_to_touchdown_m'] for r in rs])} | "
            f"{f'{hard} of {len(rs)}' if hard else 'none'} | "
            f"{f'{impacts} of {len(rs)}' if impacts else 'none'} | {', '.join(faults) or '-'} | {episodes} | "
            f"{span([r['nav_reset_events'] for r in rs])} / {span([r['nav_resets'] for r in rs])} | "
            f"{span([r['nav_reset_max_m'] for r in rs])} |"
        )
    return lines


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("--fsw", type=Path, required=True)
    p.add_argument("--sim", type=Path, required=True)
    p.add_argument("--relay", type=Path, required=True)
    p.add_argument("--seeds", default="1")
    p.add_argument("--jobs", type=int, default=1,
                   help="runs in parallel; each worker owns a slot of 400 ports from --port-base")
    p.add_argument("--cases", default=",".join(DEFAULT_CASES))
    p.add_argument("--out", type=Path, default=ROOT / "out/sil-faults")
    p.add_argument("--port-base", type=int, default=43100,
                   help="first port; the runs use --port-base to --port-base + 400 x jobs - 1")
    p.add_argument("--timeout-s", type=float, default=300.0)
    args = p.parse_args()
    cases = args.cases.split(",")
    unknown = [c for c in cases if c not in CASES]
    if unknown:
        p.error(f"unknown case(s) {unknown}; known: {list(CASES)}")
    if args.jobs < 1 or args.port_base < 1024 or args.port_base + 400 * args.jobs > 65536:
        p.error("--jobs must be >= 1 and the port slots inside 1024-65535")
    runs = [(case, seed) for seed in parse_seeds(args.seeds) for case in cases]
    # One port slot per worker, not per run: a run borrows a free slot and returns it, so the
    # span is 400 x jobs ports however many runs there are.
    slots: queue.Queue[int] = queue.Queue()
    for slot in range(args.jobs):
        slots.put(slot)

    def fly(case: str, seed: int) -> dict:
        slot = slots.get()
        try:
            return run_case(args, case, seed, slot)
        finally:
            slots.put(slot)

    started = time.monotonic()
    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        futures = [pool.submit(fly, case, seed) for case, seed in runs]
        results = [f.result() for f in futures]
    minutes = (time.monotonic() - started) / 60.0
    args.out.mkdir(parents=True, exist_ok=True)
    (args.out / "results.json").write_text(json.dumps(results, indent=2) + "\n", encoding="utf-8")
    ok = all(r["touchdown_ok"] and not r["hard_impact"] and not r["impact_events"] for r in results)
    report = [
        f"## SIL sensor faults: {len(cases)} cases, seeds {args.seeds}, "
        f"{'PASS' if ok else 'FAIL'} ({minutes:.1f} min, {args.jobs} in parallel)",
        "",
        *case_table(results, cases),
        "",
        *run_table(results),
        "",
    ]
    (args.out / "report.md").write_text("\n".join(report), encoding="utf-8")
    print("\n".join(report))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
