#!/usr/bin/env python3
"""sil-triplex: the triplex voter's SIL cases (docs/fdir.md sections 6.3 and 7.4).

For each seed, a simplex flight (hs-fsw against hs-sim) and the same flight in triplex
(hs-voter running three hs-fsw replicas) are flown. Then the channel-fault cases X1-X5 and
X7 of fdir.md section 6.3, and RT, a fault-free triplex flight in real time, are flown on the
first seed. The real-time flights (RT, X7) fly last, alongside each other only: an
as-fast-as-possible flight next to them would take the host's CPU from their replicas. Each
run is scored on:

* FDIR-15: the triplex truth.csv is byte-identical to the simplex flight of the same seed,
  every vote is UNANIMOUS and the three replicas' downlinks are byte-identical;
* FDIR-16/17: the faulted channel is isolated as the case says, every other channel stays
  LIVE, and truth.csv is still identical to the simplex flight;
* FDIR-18 (VoterStatus gates): no healthy channel reaches an omission, its answer time stays
  below 100 ms and its planner wait below 1 s; in real time every deadline miss is a host
  overrun;
* FDIR-19 (X4c): an uplinked command whose stamp to one replica is lost is answered exactly
  once on the ground;
* RT: the landing (the simulator's verdict), no channel isolated and no omission, no
  NO_MAJORITY, and the replicas' downlinks byte-identical. Its answer times, deadline misses
  and host overruns are reported, not gated: in real time they measure the host;
* both processes exit 0 and the simulator's verdict passes.

X6 (re-integration by replay) is not flown: hs-voter does not implement --rejoin yet.

Every flight runs on its own slot of SLOT_PORTS ports above --port-base, at most --jobs at a
time. Standard library only (Python >= 3.10). Usage (normally through scripts/sil-triplex.sh,
which builds the binaries first):

    sil_triplex.py --fsw build/hs-fsw --voter target/release/hs-voter \\
        --sim target/release/hs-sim --out out/sil-triplex --jobs 4
"""

from __future__ import annotations

import argparse
import concurrent.futures
import dataclasses
import filecmp
import json
import queue
import subprocess
import sys
import time
from pathlib import Path
from typing import Any, Sequence

sys.path.insert(0, str(Path(__file__).resolve().parent))
import hs_sil  # noqa: E402  (process groups: every flight is stopped as a whole)

# hs-voter uses base + {0, 1, 100, 101} and base + 120 + 10 k + {0..3} (k = 0..2); hs-sim
# base + {0, 1, 100, 110, 180}. A slot of 200 ports holds either.
SLOT_PORTS = 200
DEFAULT_PORT_BASE = 26000  # below the ephemeral ports and Monte Carlo's 30000 (docs/sil.md)
# hs-sim's lockstep give-up for triplex as fast as possible: past the voter's 5 s omission
# timeout (sim/src/lockstep.rs TRIPLEX_AFAP_MAX_RETRANSMITS).
TRIPLEX_AFAP_MAX_RETRANSMITS = 749
ANSWER_TIME_LIMIT_US = 100_000  # FDIR-18
PLANNER_WAIT_LIMIT_US = 1_000_000  # FDIR-18
TIMEOUT_S = 240.0

# Frame ticks of the precision-landing flight (1 tick = 1 ms): LAND_AT at 14 s, touchdown
# near 36 s. The faults land in DIVERT (fdir.md section 6.3), a second crash 4 s later.
T_DIVERT = 16_000
T_SECOND = 20_000
FLIP_BIT = 52  # The lowest exponent bit: the value doubles or halves.
# The flipped double of each region: one the cycle carries forward rather than recomputes
# (a recomputed word leaves no trace, which fdir.md section 6.3 allows but proves little).
# Named fields of the registered layout (replica.cpp, StateAccess::named_field): hs-fsw
# --region-word gives each one's word in the build flown, so a layout change cannot move a
# case onto another field.
FLIP_FIELD = {
    "nav_state": "x.p.x",  # the position's x
    "nav_covariance": "p.0.0",  # P[0][0]
    "backup_estimator": "axis_x.p",  # the x-axis Kalman position
    "controller": "vertical.integral",  # the vertical integrator
    "guidance": "land_at.pad.x",  # the target pad's x, held through DIVERT
}


def region_words(fsw: str) -> dict[str, int]:
    """The word of each FLIP_FIELD in this hs-fsw build (hs-fsw --region-word)."""
    words = {}
    for region, field in FLIP_FIELD.items():
        r = subprocess.run([fsw, "--region-word", f"{region}:{field}"], capture_output=True, text=True,
                           check=False, timeout=60)
        lines = [ln for ln in r.stdout.splitlines() if ln.startswith("region-word ")]
        if r.returncode != 0 or not lines:
            raise RuntimeError(f"hs-fsw --region-word {region}:{field}: exit {r.returncode}: {r.stderr.strip()}")
        words[region] = int(lines[-1].split()[1])
    return words


@dataclasses.dataclass(frozen=True)
class Case:
    """One triplex flight and what it must show."""

    name: str
    title: str
    voter_args: tuple[str, ...] = ()
    pacing: str = "afap"
    # Channel -> accepted faults. A channel listed with "" may also stay LIVE (a flip
    # overwritten before the hash has no effect). Channels not listed must stay LIVE.
    isolated: tuple[tuple[str, frozenset[str]], ...] = ()
    truth_identical: bool = True
    all_unanimous: bool = False
    last_vote: str | None = None
    min_retransmissions: tuple[tuple[str, int], ...] = ()
    ground_answers: int | None = None
    stamps_command: int | None = None
    host_overruns_min: int = 0
    # Every missed deadline is a host overrun (FDIR-18). Not for X7: a stop that lands after
    # one replica answered a frame is a missed deadline with a live answer, which fdir.md
    # section 5.4 counts as a miss but not as a host overrun.
    misses_are_host_overruns: bool = True
    # The answer-time and planner-wait bounds of FDIR-18 on the healthy channels. Not in real
    # time without a fault (RT): there the answer time is wall time, and it is reported.
    gate_answer_time: bool = True
    downlinks_identical: bool = False


def iso(**faults: Sequence[str]) -> tuple[tuple[str, frozenset[str]], ...]:
    return tuple((k, frozenset(v)) for k, v in sorted(faults.items()))


def channel_cases(words: dict[str, int] | None = None) -> list[Case]:
    """The channel cases. `words`: each X3 region's word (region_words()); without it (the
    tests that only plan) the word is 0."""
    cases = [
        Case("X1", "replica B crashes",
             ("--inject", f"B:crash:{T_DIVERT}"), isolated=iso(B=["EXITED"])),
        Case("X2", "replica B hangs",
             ("--inject", f"B:hang:{T_DIVERT}", "--injected-hang", "B"), isolated=iso(B=["OMISSION"])),
    ]
    for region, field in FLIP_FIELD.items():
        word = (words or {}).get(region, 0)
        cases.append(Case(
            f"X3-{region}", f"bit {FLIP_BIT} of {field} (word {word}) of replica C's {region} flips",
            ("--inject", f"C:bitflip:{T_DIVERT}:{region}:{word}:{FLIP_BIT}"),
            isolated=iso(C=["DIGEST_MISCOMPARE", "MISCOMPARE", "EXITED"])))
    cases += [
        Case("X4a", "one frame to A and one command from B corrupted",
             ("--corrupt-link", f"A:{T_DIVERT}:down", "--corrupt-link", f"B:{T_DIVERT + 10}:up"),
             all_unanimous=True, min_retransmissions=(("A", 1), ("B", 1))),
        Case("X4b", "X1, then the ReplicaControl to C dropped once",
             ("--inject", f"B:crash:{T_DIVERT}", "--drop-link", f"C:{T_DIVERT}:control"),
             isolated=iso(B=["EXITED"])),
        Case("X4c", "an uplinked NOOP whose stamp to A is dropped once",
             ("--uplink", f"{T_DIVERT}:NOOP", "--drop-link", f"A:{T_DIVERT}:stamp"),
             all_unanimous=True, ground_answers=1, stamps_command=1),
        Case("X5", "X1, then replica C crashes",
             ("--inject", f"B:crash:{T_DIVERT}", "--inject", f"C:crash:{T_SECOND}"),
             isolated=iso(B=["EXITED"], C=["EXITED"]), last_vote="SINGLE"),
        Case("X7", "real time: every replica stopped together for 30 ms",
             ("--stop-replicas", f"{T_DIVERT}:30"), pacing="realtime",
             truth_identical=False, host_overruns_min=1, misses_are_host_overruns=False),
        Case("RT", "real time, no fault", pacing="realtime", truth_identical=False,
             misses_are_host_overruns=False, gate_answer_time=False, downlinks_identical=True),
    ]
    return cases


@dataclasses.dataclass(frozen=True)
class Flight:
    """One flight of the campaign."""

    key: str  # Directory name under --out.
    seed: int
    triplex: bool
    case: Case | None = None


@dataclasses.dataclass(frozen=True)
class Tools:
    fsw: str
    voter: str
    sim: str
    scenario: str
    sequence: str
    voter_config: str | None
    fsw_args: tuple[str, ...] = ()  # Extra hs-fsw options of a simplex flight.
    # hs-sim --render-export <run>/sim/render on every flight (media/blender's 3D render); it
    # writes files beside the logs and changes nothing the simulator computes.
    render_export: bool = False


def fly(flight: Flight, tools: Tools, out: Path, base: int, procs: hs_sil.ProcessGroups) -> dict[str, Any]:
    """Flies one flight on the slot at `base`; returns its record (not yet scored)."""
    d = out / flight.key
    d.mkdir(parents=True, exist_ok=True)
    pacing = flight.case.pacing if flight.case else "afap"
    sim_cmd = [tools.sim, "--scenario", tools.scenario, "--seed", str(flight.seed), "--pacing", pacing,
               "--port-base", str(base), "--out-dir", str(d / "sim"), "--no-truth-udp", "-q"]
    if tools.render_export:
        sim_cmd += ["--render-export", str(d / "sim" / "render")]
    if flight.triplex:
        if pacing == "afap":
            sim_cmd += ["--max-retransmits", str(TRIPLEX_AFAP_MAX_RETRANSMITS)]
        fsw_cmd = [tools.voter, "--port-base", str(base), "--fsw", tools.fsw, "--log-dir", str(d),
                   "--summary", str(d / "voter.json")]
        if tools.voter_config:
            fsw_cmd += ["--config", tools.voter_config]
        if flight.case:
            fsw_cmd += list(flight.case.voter_args)
        fsw_cmd += ["--", "--sequence", tools.sequence]
        fsw_log = d / "voter.log"
    else:
        fsw_cmd = [tools.fsw, "--sequence", tools.sequence, "--port-base", str(base), *tools.fsw_args]
        fsw_log = d / "fsw.log"
    rec: dict[str, Any] = {"key": flight.key, "seed": flight.seed, "port_base": base, "pacing": pacing,
                           "command": fsw_cmd, "sim_command": sim_cmd}
    t0 = time.monotonic()
    with open(fsw_log, "wb") as flog, open(d / "sim.log", "wb") as slog:
        fsw = procs.start(fsw_cmd, flog)
        sim = None
        try:
            sim = procs.start(sim_cmd, slog)
            rec["sim_exit"] = hs_sil._wait(sim, TIMEOUT_S, procs.stopping)
            rec["fsw_exit"] = hs_sil._wait(fsw, 30.0, procs.stopping)
        finally:
            if sim is not None:
                procs.stop(sim)
            procs.stop(fsw)
    rec["wall_s"] = round(time.monotonic() - t0, 2)
    try:
        summary = json.loads((d / "sim" / "summary.json").read_text())
        verdict = summary.get("pass") or {}
        rec["sim_pass"] = verdict.get("pass") is True
        # A contact outside the touchdown limits by the simulator's truth (fdir_classes.self_report).
        rec["truth_outside"] = (summary.get("end") or {}).get("loss") == "hard_touchdown" or bool(
            summary.get("touchdown") and verdict.get("touchdown_ok") is not True)
        rec["sim_failed"] = sorted(k for k, ok in verdict.items() if ok is False)
    except (OSError, ValueError, AttributeError):
        rec["sim_pass"] = False
    if flight.triplex:
        try:
            rec["voter"] = json.loads((d / "voter.json").read_text())
        except (OSError, ValueError):
            rec["voter"] = None
    return rec


def score(flight: Flight, rec: dict[str, Any], out: Path) -> list[str]:
    """The failures of one flight (empty: it passed)."""
    f: list[str] = []
    if rec.get("sim_exit") != 0:
        f.append(f"hs-sim exit {rec.get('sim_exit')}")
    if rec.get("fsw_exit") != 0:
        f.append(f"{'hs-voter' if flight.triplex else 'hs-fsw'} exit {rec.get('fsw_exit')}")
    if not rec.get("sim_pass"):
        f.append("simulator verdict: " + (", ".join(f"{k} false" for k in rec.get("sim_failed", [])) or "no pass"))
    if not flight.triplex:
        return f
    v = rec.get("voter")
    if not v:
        return f + ["no voter summary"]
    case = flight.case or Case("fault-free", "fault-free", all_unanimous=True)
    reference = out / f"simplex-seed-{flight.seed}" / "sim" / "truth.csv"
    if case.truth_identical:
        truth = out / flight.key / "sim" / "truth.csv"
        same = reference.is_file() and truth.is_file() and filecmp.cmp(reference, truth, shallow=False)
        rec["truth_identical"] = same
        if not same:
            f.append("truth.csv differs from the simplex flight")
    expected = dict(case.isolated)
    channels = {c["channel"]: c for c in v["channels"]}
    for name, c in channels.items():
        if name in expected:
            ok = c["fault"] in expected[name] or ("" in expected[name] and c["state"] == "LIVE")
            if not ok:
                f.append(f"{name}: {c['state']} {c['fault']}, expected {sorted(x or 'LIVE' for x in expected[name])}")
            continue
        if c["state"] != "LIVE":
            f.append(f"{name}: {c['state']} {c['fault']}, expected LIVE")
            continue
        # FDIR-18 on the healthy channels.
        if c["omissions"]:
            f.append(f"{name}: {c['omissions']} omissions on a healthy channel")
        if case.gate_answer_time and c["answer_time_max_us"] >= ANSWER_TIME_LIMIT_US:
            f.append(f"{name}: answer time {c['answer_time_max_us']} us >= {ANSWER_TIME_LIMIT_US}")
        if case.gate_answer_time and c["planner_wait_max_us"] >= PLANNER_WAIT_LIMIT_US:
            f.append(f"{name}: planner wait {c['planner_wait_max_us']} us >= {PLANNER_WAIT_LIMIT_US}")
    if v["results"].get("NO_MAJORITY", 0):
        f.append(f"{v['results']['NO_MAJORITY']} NO_MAJORITY votes")
    if case.misses_are_host_overruns and v["deadline_misses"] > v["host_overruns"]:
        f.append(f"{v['deadline_misses']} deadline misses, only {v['host_overruns']} host overruns")
    if case.all_unanimous:
        if v["results"].get("UNANIMOUS", 0) != v["votes"] or v["votes"] == 0:
            f.append(f"votes {v['votes']}, UNANIMOUS {v['results'].get('UNANIMOUS', 0)}")
    if (case.all_unanimous or case.downlinks_identical) and not v["downlinks_identical"]:
        f.append("replica downlinks differ")
    if case.last_vote and v["last_vote"] != case.last_vote:
        f.append(f"last vote {v['last_vote']}, expected {case.last_vote}")
    for name, n in case.min_retransmissions:
        if channels[name]["retransmissions"] < n:
            f.append(f"{name}: {channels[name]['retransmissions']} retransmissions, expected >= {n}")
    if case.ground_answers is not None and v["ground_command_answers"] != case.ground_answers:
        f.append(f"{v['ground_command_answers']} ground command answers, expected {case.ground_answers}")
    if case.stamps_command is not None and v["stamps_command"] != case.stamps_command:
        f.append(f"{v['stamps_command']} command stamps, expected {case.stamps_command}")
    if v["host_overruns"] < case.host_overruns_min:
        f.append(f"{v['host_overruns']} host overruns, expected >= {case.host_overruns_min}")
    return f


def plan(seeds: Sequence[int], cases: Sequence[Case]) -> list[Flight]:
    flights = [Flight(f"simplex-seed-{s}", s, False) for s in seeds]
    flights += [Flight(f"triplex-seed-{s}", s, True) for s in seeds]
    flights += [Flight(c.name, seeds[0], True, c) for c in cases]
    return flights


def report(results: list[dict[str, Any]], out: Path, command: str) -> bool:
    passed = all(r["pass"] for r in results)
    (out / "report.json").write_text(json.dumps({"command": command, "pass": passed, "flights": results},
                                                indent=2) + "\n")
    lines = ["# sil-triplex", "", f"`{command}`", "",
             "| Flight | Case | Pacing | Votes | Isolated | Truth | Downlinks | Answer max (ms) "
             "| Planner wait max (ms) | Deadline misses | Host overruns | Wall (s) | Result |",
             "|---|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for r in results:
        v = r.get("voter") or {}
        chans = v.get("channels", [])
        votes = ", ".join(f"{k} {n}" for k, n in v.get("results", {}).items() if n) or "-"
        isolated = ", ".join(f"{c['channel']} {c['fault']} @{c['isolated_tick']}"
                             for c in chans if c["state"] != "LIVE") or "-"
        truth = {True: "identical", False: "differs", None: "-"}[r.get("truth_identical")]
        down = {True: "identical", False: "differ", None: "-"}[v.get("downlinks_identical")]
        ans = max((c["answer_time_max_us"] for c in chans if c["state"] == "LIVE"), default=0) / 1000
        wait = max((c["planner_wait_max_us"] for c in chans if c["state"] == "LIVE"), default=0) / 1000
        res = "PASS" if r["pass"] else "**FAIL**: " + "; ".join(r["failures"])
        lines.append(f"| {r['key']} | {r.get('title', '-')} | {r.get('pacing', '-')} | {votes} | {isolated} "
                     f"| {truth} | {down} | {ans:.1f} | {wait:.1f} | {v.get('deadline_misses', '-')} "
                     f"| {v.get('host_overruns', '-')} | {r['wall_s']} | {res} |")
    lines += ["", f"{sum(r['pass'] for r in results)} of {len(results)} flights passed.", ""]
    (out / "report.md").write_text("\n".join(lines))
    return passed


def parse_seeds(s: str) -> list[int]:
    seeds: list[int] = []
    for part in s.split(","):
        a, _, b = part.partition("-")
        seeds += list(range(int(a), int(b or a) + 1))
    return seeds


def main(argv: Sequence[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("--fsw", required=True, help="hs-fsw executable")
    p.add_argument("--voter", required=True, help="hs-voter executable")
    p.add_argument("--sim", required=True, help="hs-sim executable")
    p.add_argument("--scenario", default="sim/scenarios/precision_landing.toml")
    p.add_argument("--sequence", default="config/sequences/precision_landing.toml")
    p.add_argument("--voter-config", help="hs-voter --config (default: its own)")
    p.add_argument("--seeds", default="1-3", help="fault-free seeds; the channel cases fly the first (default: 1-3)")
    p.add_argument("--cases", default="all",
                   help="channel cases: all, none, or a comma list of names (X1, X3-nav_state, ...)")
    p.add_argument("--jobs", type=int, default=4, help="parallel flights, each on its own port slot (default: 4)")
    p.add_argument("--port-base", type=int, default=DEFAULT_PORT_BASE,
                   help=f"port base of slot 0; each slot takes {SLOT_PORTS} ports (default: {DEFAULT_PORT_BASE})")
    p.add_argument("--out", default="out/sil-triplex", help="output directory")
    p.add_argument("--render-export", action="store_true",
                   help="also write each flight's 3D render export to <out>/<flight>/sim/render (hs-sim --render-export)")
    args = p.parse_args(argv)
    try:
        seeds = parse_seeds(args.seeds)
    except ValueError:
        p.error(f"--seeds {args.seeds!r}")
    if not seeds or args.jobs < 1 or args.port_base < 1024 or args.port_base + args.jobs * SLOT_PORTS > 65535:
        p.error("--seeds must name a seed, --jobs be >= 1 and the port slots lie inside 1024-65535")
    try:
        words = region_words(args.fsw) if args.cases != "none" else None
    except (OSError, RuntimeError, subprocess.SubprocessError) as e:
        print(f"sil-triplex: {e}", file=sys.stderr)
        return 2
    cases = channel_cases(words)
    if args.cases == "none":
        cases = []
    elif args.cases != "all":
        wanted = args.cases.split(",")
        unknown = set(wanted) - {c.name for c in cases}
        if unknown:
            p.error(f"unknown cases {sorted(unknown)}")
        cases = [c for c in cases if c.name in wanted]
    tools = Tools(args.fsw, args.voter, args.sim, args.scenario, args.sequence, args.voter_config,
                  render_export=args.render_export)
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    flights = plan(seeds, cases)
    slots: queue.Queue[int] = queue.Queue()
    for i in range(args.jobs):
        slots.put(args.port_base + i * SLOT_PORTS)
    procs = hs_sil.ProcessGroups()

    def run(flight: Flight) -> dict[str, Any]:
        base = slots.get()
        try:
            rec = fly(flight, tools, out, base, procs)
        finally:
            slots.put(base)
        return rec

    # The simplex references first: the triplex flights compare against them. The real-time
    # flights last, alongside each other only.
    def realtime(f: Flight) -> bool:
        return f.case is not None and f.case.pacing == "realtime"

    groups = ([f for f in flights if not f.triplex], [f for f in flights if f.triplex and not realtime(f)],
              [f for f in flights if realtime(f)])
    results: dict[str, dict[str, Any]] = {}
    try:
        with concurrent.futures.ThreadPoolExecutor(max_workers=args.jobs) as pool:
            for group in groups:
                for flight, rec in zip(group, pool.map(run, group)):
                    rec["title"] = flight.case.title if flight.case else ("simplex" if not flight.triplex
                                                                          else "fault-free")
                    rec["failures"] = score(flight, rec, out)
                    rec["pass"] = not rec["failures"]
                    results[flight.key] = rec
                    print(f"sil-triplex: {flight.key}: {'PASS' if rec['pass'] else 'FAIL'} "
                          f"({rec['wall_s']} s){'' if rec['pass'] else ': ' + '; '.join(rec['failures'])}",
                          flush=True)
    except KeyboardInterrupt:
        procs.stop_all()
        return 130
    command = " ".join(["sil_triplex.py"] + list(argv if argv is not None else sys.argv[1:]))
    ok = report([results[f.key] for f in flights], out, command)
    print((out / "report.md").read_text())
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
