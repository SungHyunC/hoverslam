"""What a fault clip says about the fault, read from the flight's logs. Pure Python (standard
library only), so CI tests it without Blender.

Nothing here is drawn in the 3D picture: a sensor or computer fault has no physical look, so
the picture shows the true vehicle only, and the fault is told in the strip under it
(compose.py) from these records.

S7 (catalogue case S7, seed 1: GNSS receiver B ramps away in DIVERT, measurement management on)
  injected   the simulator's fault table (sim/scenarios/faults/<case>.toml, named by
             sim/scenarios/faults/cases.toml) and its armed onset (sim/summary.json "faults")
  detected   fsw's own SENSOR_ISOLATED event (events.csv, INFO code 16, docs/icd.md section
             7.1: value = reason x 100 + kind x 10 + unit), cross-checked against
             tools/sil/sil_fdir.py's management replay of the flight's frames (results.json)
  statistic  each receiver's cross-compare statistic over its threshold, and its health, from
             hs-ground's export of the same flight flown in real time (sensor_health.csv)
  landed     sim/summary.json "landing" and "touchdowns"

X1 (sil-triplex case X1, seed 1: replica B crashes in DIVERT; three replicas voted by hs-voter)
  injected   hs-voter's --inject B:crash:<tick> (tools/sil/sil_triplex.py's case table; the
             tick is in the run's report.json command line)
  detected   hs-voter's summary (voter.json): each channel's state, fault and isolation tick,
             and the vote counts by result
  channels   the channel states over time, from hs-ground's export of the same flight flown
             in real time (voter.csv, VoterStatus)
  unaffected truth.csv byte-identical to the simplex flight of the same seed (sha256 of both)
"""

from __future__ import annotations

import csv
import hashlib
import json
import tomllib
from dataclasses import dataclass, field
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]

# docs/icd.md section 7.1, fsw/include/hoverslam/msgs/messages.hpp
INFO_SENSOR_ISOLATED = 16
ISOLATION_REASONS = {1: "CROSS_COMPARE", 2: "IMPLAUSIBLE", 3: "TIE_BREAK", 4: "CALIBRATION",
                     5: "STUCK_CLOSED", 6: "OPEN_ON_PAD"}
SENSOR_KINDS = {1: "IMU", 2: "GNSS", 3: "altimeter", 4: "leg"}
# The sensor chart's clip (media/render.py: "GNSS statistic / threshold, clipped at 2.4x").
STAT_CLIP = 2.4


@dataclass
class Event:
    met_s: float
    kind: str      # "injected", "detected", "landed"
    text: str      # what the strip says
    source: str    # the log it comes from


@dataclass
class Story:
    name: str
    events: list[Event]
    # unit -> list of (met_s, state) changes, state as the log names it
    states: dict[str, list[tuple[float, str]]] = field(default_factory=dict)
    # unit -> (met list, value list): the plotted series (S7: statistic over threshold)
    series: dict[str, tuple[list[float], list[float]]] = field(default_factory=dict)
    facts: dict = field(default_factory=dict)

    def state_at(self, unit: str, t: float) -> str:
        cur = self.states[unit][0][1]
        for met, st in self.states[unit]:
            if met <= t + 1e-9:
                cur = st
        return cur

    def last_event(self, t: float) -> Event | None:
        out = None
        for e in self.events:
            if e.met_s <= t + 1e-9:
                out = e
        return out


def sha256(p: Path) -> str:
    return hashlib.sha256(p.read_bytes()).hexdigest()


def read_events(path: Path) -> list[dict]:
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def decode_isolation(value: float) -> tuple[str, str, str]:
    """SENSOR_ISOLATED's value: (reason, kind, unit), e.g. 121 -> (CROSS_COMPARE, GNSS, B)."""
    v = int(round(value))
    reason, kind, unit = v // 100, v // 10 % 10, v % 10
    return ISOLATION_REASONS[reason], SENSOR_KINDS[kind], "ABCDEFGH"[unit]


def fault_table(case_id: str) -> tuple[Path, dict]:
    """The case's fault table as the simulator read it (cases.toml names the file)."""
    cases = tomllib.loads((ROOT / "sim/scenarios/faults/cases.toml").read_text(encoding="utf-8"))["case"]
    c = next(c for c in cases if c["id"] == case_id)
    path = ROOT / "sim/scenarios/faults" / c["faults"]
    table = tomllib.loads(path.read_text(encoding="utf-8"))["faults"]
    if len(table) != 1:
        raise ValueError(f"{path.name}: expected one fault, found {len(table)}")
    return path, table[0]


def clipped(series: dict[str, tuple[list[float], list[float]]], clip: float = STAT_CLIP) -> bool:
    """Whether any plotted value is over the plot's clip (only then does the strip say it clips)."""
    return any(v > clip for _, vs in series.values() for v in vs)


def spread_labels(ends: list[tuple[float, float, str]], min_dy: float, near_dx: float) -> list[tuple[float, float, str]]:
    """End-of-line labels (x, y, text) moved apart vertically: a label within near_dx in x and
    min_dy in y of one already placed goes min_dy above the highest such one."""
    placed: list[tuple[float, float, str]] = []
    for x, y, t in sorted(ends, key=lambda e: -e[1]):  # from the bottom up
        close = [q for q in placed if abs(q[0] - x) < near_dx and abs(q[1] - y) < min_dy]
        while close:
            y = min(q[1] for q in close) - min_dy
            close = [q for q in placed if abs(q[0] - x) < near_dx and abs(q[1] - y) < min_dy]
        placed.append((x, y, t))
    return placed


def ramp_offset_m(fault: dict, onset: float, t: float) -> float:
    """The magnitude of the injected position offset at t: the table's ramp, linear from the
    onset to its full value over ramp_s (sim/src/faults.rs's "ramp" kind)."""
    if t < onset:
        return 0.0
    u = min(1.0, (t - onset) / fault["ramp_s"])
    return u * sum(x * x for x in fault["magnitude"]) ** 0.5


def landed_event(summary: dict) -> Event:
    td = summary["touchdowns"][0]
    land = summary["landing"]
    return Event(td["met_s"], "landed",
                 f"Touchdown on {land['target_pad_name']}, {land['miss_distance_m']:.2f} m from its centre, "
                 f"at {td['vertical_speed_mps']:.2f} m/s",
                 "sim/summary.json")


def s7(run: Path, results: Path, sensor_health: Path, case_id: str = "S7") -> Story:
    """run: sil_fdir.py's run directory of the case (its events.csv and sim/); results: its
    results.json; sensor_health: hs-ground export-csv's sensor_health.csv of the real-time twin."""
    summary = json.loads((run / "sim/summary.json").read_text())
    faults = [f for f in summary["faults"] if f["id"] == case_id]
    if len(faults) != 1 or faults[0]["onset_met_s"] is None:
        raise ValueError(f"{case_id}: no armed fault in summary.json")
    armed = faults[0]
    table_path, table = fault_table(case_id)
    for k in ("sensor", "unit", "kind", "quantity"):
        if armed[k] != table[k]:
            raise ValueError(f"{case_id}: summary.json {k} {armed[k]!r} != {table_path.name} {table[k]!r}")
    onset = float(armed["onset_met_s"])
    unit = table["unit"]
    mag = table["magnitude"]
    events = [Event(onset, "injected",
                    f"Fault injected: GNSS receiver {unit}'s position ramps to ({mag[0]:g}, {mag[1]:g}, {mag[2]:g}) m "
                    f"over {table['ramp_s']:g} s",
                    f"simulator fault table {table_path.name}")]
    isolated = []
    for e in read_events(run / "events.csv"):
        if e["kind"] == "INFO" and int(e["code"]) == INFO_SENSOR_ISOLATED:
            reason, kind, u = decode_isolation(float(e["value"]))
            isolated.append((float(e["met_s"]), reason, kind, u))
    rec = next(r for r in json.loads(results.read_text()) if r["case"] == case_id)
    replay = sorted((float(i["met_s"]), i["reason"], i["kind"], i["unit"]) for i in rec["isolations"])
    if [(round(m, 3), r, k, u) for m, r, k, u in isolated] != [(round(m, 3), r, k, u) for m, r, k, u in replay]:
        raise ValueError(f"{case_id}: fsw's SENSOR_ISOLATED events {isolated} != the management replay {replay}")
    if len(isolated) != 1 or isolated[0][2:] != ("GNSS", unit):
        raise ValueError(f"{case_id}: expected one isolation of GNSS {unit}, got {isolated}")
    iso_t, reason, kind, u = isolated[0]
    others = " and ".join(x for x in "ABC" if x != u)
    words = {"CROSS_COMPARE": f"{u} disagreed with {others}"}
    events.append(Event(iso_t, "detected",
                        f"Detected {iso_t - onset:.2f} s after onset: fsw isolates receiver {u} "
                        f"({reason}: {words.get(reason, reason)})",
                        "fsw's SENSOR_ISOLATED event"))
    events.append(landed_event(summary))
    # The statistic and the health of each receiver, from the ground station's export.
    with open(sensor_health, newline="") as f:
        rows = list(csv.DictReader(f))
    states: dict[str, list[tuple[float, str]]] = {}
    series: dict[str, tuple[list[float], list[float]]] = {}
    for un in "ABC":
        col, hcol = f"gnss_{un.lower()}_stat", f"gnss_{un.lower()}_health"
        st: list[tuple[float, str]] = []
        ts, vs = [], []
        for r in rows:
            t, h = float(r["met_s"]), r[hcol]
            if not st or st[-1][1] != h:
                st.append((t, h))
            if h in ("OK", "SUSPECT"):  # the 2D chart's lines end at isolation, as here
                ts.append(t)
                vs.append(float(r[col]))
        states[un] = st
        series[un] = (ts, vs)
    return Story("S7", sorted(events, key=lambda e: e.met_s), states, series, facts={
        "onset_met_s": onset, "isolated_met_s": iso_t, "latency_s": iso_t - onset, "unit": unit,
        "reason": reason, "fault_table": table_path.name, "fault": table,
        "replay_isolations": rec["isolations"], "class": rec["class"],
        "touchdown_met_s": summary["touchdowns"][0]["met_s"],
        "miss_distance_m": summary["landing"]["miss_distance_m"]})


def x1(tri: Path, voter_csv: Path, case: str = "X1", seed: int = 1) -> Story:
    """tri: sil_triplex.py's output directory (report.json, <case>/, simplex-seed-<seed>/);
    voter_csv: hs-ground export-csv's voter.csv of the real-time twin."""
    report = json.loads((tri / "report.json").read_text())
    rec = next(f for f in report["flights"] if f["key"] == case)
    cmd = rec["command"]
    inj = [cmd[i + 1] for i, a in enumerate(cmd) if a == "--inject"]
    if len(inj) != 1 or inj[0].split(":")[1] != "crash":
        raise ValueError(f"{case}: expected one --inject <ch>:crash:<tick>, got {inj}")
    ch, _, tick = inj[0].split(":")
    tick = int(tick)
    v = json.loads((tri / case / "voter.json").read_text())
    chans = {c["channel"]: c for c in v["channels"]}
    bad = chans[ch]
    if bad["state"] != "ISOLATED" or any(c["state"] != "LIVE" for k, c in chans.items() if k != ch):
        raise ValueError(f"{case}: channel states {[(k, c['state']) for k, c in chans.items()]}")
    truth = tri / case / "sim/truth.csv"
    simplex = tri / f"simplex-seed-{seed}/sim/truth.csv"
    h_case, h_simplex = sha256(truth), sha256(simplex)
    summary = json.loads((tri / case / "sim/summary.json").read_text())
    others = " and ".join(k for k in sorted(chans) if k != ch)
    events = [
        Event(tick / 1000.0, "injected",
              f"Fault injected: replica {ch}'s process crashes",
              "sil_triplex.py's X1 case"),
        Event(bad["isolated_tick"] / 1000.0, "detected",
              (f"Same voter frame: the voter isolates {ch} ({bad['fault']}); {others} vote on"
               if bad["isolated_tick"] == tick else
               f"Detected at tick {bad['isolated_tick']}: the voter isolates replica {ch} ({bad['fault']}); "
               f"{others} vote on"),
              "hs-voter's summary, voter.json"),
        landed_event(summary),
    ]
    with open(voter_csv, newline="") as f:
        rows = list(csv.DictReader(f))
    states: dict[str, list[tuple[float, str]]] = {}
    for c in "ABC":
        st: list[tuple[float, str]] = []
        for r in rows:
            s = r[f"{c.lower()}_state"]
            if r[f"{c.lower()}_fault"] not in ("", "NONE", "-"):
                s = f"{s} {r[f'{c.lower()}_fault']}"
            if not st or st[-1][1] != s:
                st.append((float(r["met_s"]), s))
        states[c] = st
    vote: list[tuple[float, str]] = []  # the voter's result of each frame, as downlinked
    for r in rows:
        if not vote or vote[-1][1] != r["last_vote"]:
            vote.append((float(r["met_s"]), r["last_vote"]))
    states["vote"] = vote
    return Story("X1", events, states, {}, facts={
        "channel": ch, "inject": inj[0], "crash_tick": tick, "isolated_tick": bad["isolated_tick"],
        "fault": bad["fault"], "votes": v["votes"], "vote_results": {k: n for k, n in v["results"].items() if n},
        "truth_sha256": h_case, "simplex_truth_sha256": h_simplex, "truth_identical": h_case == h_simplex,
        "touchdown_met_s": summary["touchdowns"][0]["met_s"],
        "miss_distance_m": summary["landing"]["miss_distance_m"]})


def to_json(st: Story) -> dict:
    return {"name": st.name, "events": [e.__dict__ for e in st.events], "states": st.states,
            "series": st.series, "facts": st.facts}


def from_json(d: dict) -> Story:
    return Story(d["name"], [Event(**e) for e in d["events"]],
                 {k: [tuple(x) for x in v] for k, v in d["states"].items()},
                 {k: (v[0], v[1]) for k, v in d["series"].items()}, d["facts"])


def main(argv: list[str] | None = None) -> int:
    import argparse
    import sys
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    sub = ap.add_subparsers(dest="case", required=True)
    a7 = sub.add_parser("s7")
    a7.add_argument("--run", type=Path, required=True, help="sil_fdir.py's S7 run directory")
    a7.add_argument("--results", type=Path, required=True, help="sil_fdir.py's results.json")
    a7.add_argument("--sensor-health", type=Path, required=True, help="hs-ground export-csv sensor_health.csv")
    ax = sub.add_parser("x1")
    ax.add_argument("--triplex", type=Path, required=True, help="sil_triplex.py's output directory")
    ax.add_argument("--voter-csv", type=Path, required=True, help="hs-ground export-csv voter.csv")
    for p in (a7, ax):
        p.add_argument("--out", type=Path, required=True)
    a = ap.parse_args(argv)
    st = s7(a.run, a.results, a.sensor_health) if a.case == "s7" else x1(a.triplex, a.voter_csv)
    a.out.write_text(json.dumps(to_json(st), indent=1) + "\n")
    for e in st.events:
        print(f"story.py: T+{e.met_s:6.3f} {e.kind:8s} {e.text}  [{e.source}]", file=sys.stderr)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
