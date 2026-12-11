#!/usr/bin/env python3
"""Proves the render export inert: compares a runner's result files flown without and with
hs-sim --render-export, file by file. Standard library only.

  inert.py --runner <name> --plain <dir> --export <dir> --out <inert.json> FILE...

FILE: paths relative to both directories. A non-JSON file must be byte-identical (sha256). A
JSON file is compared with the host's wall-clock measurements removed, by key name (HOST_KEYS:
how long the run took on this machine, how fast the link answered, how many SimHello
handshake packets the simulator sent before its peer was listening, and how many sensor frames it
sent again after an answer came later than its timeout, with the late answers it then dropped;
these differ between any two runs of the same flight, whose lockstep makes the flight itself the
same); every other value must be equal, and the hash printed is that of
the remaining JSON. Exit 1 if any file differs or is missing.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import sys
from pathlib import Path

# Host timing, not flight results (sim/src/bin/hs-sim.rs summary.json, voter/hs-voter's summary).
HOST_KEYS = {
    "wall_time_s", "speed_factor", "exec_time_max_us", "max_round_trip_us", "mean_round_trip_us",
    "median_round_trip_us", "p99_round_trip_us", "answer_time_max_us", "planner_wait_max_us",
    "vote_latency_max_us", "round_trips_over_2ms", "hellos_sent",
    "retransmissions", "dropped_packets",
}


def strip_host(d):
    if isinstance(d, dict):
        return {k: strip_host(v) for k, v in d.items() if k not in HOST_KEYS}
    if isinstance(d, list):
        return [strip_host(v) for v in d]
    return d


def digest(p: Path) -> tuple[str, list[str]]:
    """sha256 of the file, or of its JSON without HOST_KEYS (and the keys dropped)."""
    if p.suffix == ".json":
        raw = json.loads(p.read_text(encoding="utf-8"))
        dropped: set[str] = set()

        def walk(d):
            if isinstance(d, dict):
                dropped.update(k for k in d if k in HOST_KEYS)
                for v in d.values():
                    walk(v)
            elif isinstance(d, list):
                for v in d:
                    walk(v)
        walk(raw)
        canon = json.dumps(strip_host(raw), sort_keys=True, separators=(",", ":")).encode()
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
                     "host_keys_ignored": dropped})
        ok &= hp == he
    res = {"runner": a.runner, "identical": ok, "files": rows}
    a.out.parent.mkdir(parents=True, exist_ok=True)
    a.out.write_text(json.dumps(res, indent=2) + "\n")
    for r in rows:
        mark = "same" if r["identical"] else "DIFFERS"
        h = r.get("export_off_sha256", "missing")[:16]
        print(f"inert.py: {a.runner}: {mark:7s} {h} {r['file']}"
              + (f" (without {', '.join(r['host_keys_ignored'])})" if r.get("host_keys_ignored") else ""),
              file=sys.stderr)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
