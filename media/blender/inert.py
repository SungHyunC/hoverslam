#!/usr/bin/env python3
"""Proves the render export inert: compares a runner's result files flown without and with
hs-sim --render-export, file by file. Standard library only.

  inert.py --runner <name> --plain <dir> --export <dir> --out <inert.json> FILE...

FILE: paths relative to both directories. A non-JSON file must be byte-identical (sha256). A
JSON file is compared with its host-dependent values removed, each at its own path in its own
kind of file (HOST_PATHS, by file name; "[]" is any element of a list): how long the run took
on this machine and how fast each peer answered; in hs-sim's summary.json also the link's
transport counts (SimHello packets sent before the peer listened, sensor frames sent again after
a late answer, and the late answers then dropped); in the fault relay's relay.json the time each
event was received; in a runner's report.json its command lines and output directories. These
differ between any two runs of the same flight, whose lockstep makes the flight itself the same. Every other value, at any other path, must be equal (hs-voter's
per-channel retransmissions, for one, are its recovery count, FDIR-16, and are compared); the
hash printed is that of the remaining JSON. Exit 1 if any file differs or is missing.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import sys
from pathlib import Path

# Host-dependent values, by file name and path (sim/src/bin/hs-sim.rs's summary.json, hs-voter's
# summary, the fault relay's relay.json, hs-fsw-nav-replay's replay.json, the runners' report.json).
HOST_PATHS = {
    "summary.json": {
        "wall_time_s", "speed_factor", "fsw.exec_time_max_us",
        "link.max_round_trip_us", "link.mean_round_trip_us", "link.median_round_trip_us",
        "link.p99_round_trip_us", "link.round_trips_over_2ms", "link.hellos_sent",
        "link.retransmissions", "link.dropped_packets",
    },
    "voter.json": {"vote_latency_max_us", "channels[].answer_time_max_us", "channels[].planner_wait_max_us"},
    "relay.json": {"events[].met_s"},
    # The runners' reports: hs_sil.py's (config.command, runs[], aggregate.stats) and sil_triplex.py's
    # (command, flights[]). Their command lines name the output directories and, on the export side,
    # --render-export itself.
    "report.json": {
        "wall_time_s", "config.command", "runs[].dir", "runs[].sim_args",
        *(f"{w}.{k}" for w in ("runs[].metrics", "aggregate.stats")
          for k in ("wall_time_s", "exec_mean_us", "exec_p50_us", "exec_p99_us", "exec_p999_us", "exec_max_us",
                    "retransmissions")),
        "runs[].metrics.max_round_trip_us",
        "command", "flights[].command", "flights[].sim_command", "flights[].wall_s",
        # where the binaries are and the machine: absolute paths, the CPU count, the ports chosen
        "config.fsw", "config.sim", "host.platform", "host.cpus", "runs[].port_base", "flights[].port_base",
        "flights[].voter.vote_latency_max_us", "flights[].voter.channels[].answer_time_max_us",
        "flights[].voter.channels[].planner_wait_max_us",
    },
    "replay.json": {"elapsed_s", "throughput_frames_per_s", "step_us.mean", "step_us.p50", "step_us.p99",
                    "step_us.max"},
}


def strip_host(d, ignore: set[str], path: str = "", dropped: set[str] | None = None):
    """d without the values at the paths in ignore; the paths dropped are added to dropped."""
    if isinstance(d, dict):
        out = {}
        for k, v in d.items():
            sub = f"{path}.{k}" if path else k
            if sub in ignore:
                if dropped is not None:
                    dropped.add(sub)
                continue
            out[k] = strip_host(v, ignore, sub, dropped)
        return out
    if isinstance(d, list):
        return [strip_host(v, ignore, f"{path}[]", dropped) for v in d]
    return d


def digest(p: Path) -> tuple[str, list[str]]:
    """sha256 of the file, or of its JSON without its HOST_PATHS (and the paths dropped)."""
    if p.suffix == ".json":
        raw = json.loads(p.read_text(encoding="utf-8"))
        dropped: set[str] = set()
        kept = strip_host(raw, HOST_PATHS.get(p.name, set()), dropped=dropped)
        canon = json.dumps(kept, sort_keys=True, separators=(",", ":")).encode()
        return hashlib.sha256(canon).hexdigest(), sorted(dropped)
    return hashlib.sha256(p.read_bytes()).hexdigest(), []


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--runner", required=True)
    ap.add_argument("--plain", type=Path, required=True)
    ap.add_argument("--export", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("files", nargs="+")
    a = ap.parse_args(argv)
    rows, ok = [], True
    for rel in a.files:
        p, e = a.plain / rel, a.export / rel
        if not p.is_file() or not e.is_file():
            rows.append({"file": rel, "missing": [str(x) for x in (p, e) if not x.is_file()], "identical": False})
            ok = False
            continue
        (hp, dropped), (he, _) = digest(p), digest(e)
        rows.append({"file": rel, "export_off_sha256": hp, "export_on_sha256": he, "identical": hp == he,
                     "host_paths_ignored": dropped})
        ok &= hp == he
    res = {"runner": a.runner, "identical": ok, "files": rows}
    a.out.parent.mkdir(parents=True, exist_ok=True)
    a.out.write_text(json.dumps(res, indent=2) + "\n")
    for r in rows:
        mark = "same" if r["identical"] else "DIFFERS"
        h = r.get("export_off_sha256", "missing")[:16]
        print(f"inert.py: {a.runner}: {mark:7s} {h} {r['file']}"
              + (f" (without {', '.join(r['host_paths_ignored'])})" if r.get("host_paths_ignored") else ""),
              file=sys.stderr)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
