#!/usr/bin/env python3
"""Flies the SIL flights the media shows, with the repository's own runners and binaries.

As fast as possible (the CI runners, so each flight is the one CI's gates judge):

  crosswind   tools/sil/hs_sil.py: sil-precision's crosswind case, seed 1
              (sim/scenarios/precision_crosswind.toml, config/sequences/precision_landing.toml,
              tools/sil/precision_bounds.toml), management off: stage 2
  s7          tools/sil/sil_fdir.py --cases S7: catalogue case S7 on seed 1 (receiver B ramped
              to (15, 0, 8) m over 20 s from 1 s into DIVERT), management on
  triplex     tools/sil/sil_triplex.py --seeds 1 --cases X1: precision_landing seed 1 simplex,
              the same in triplex, and X1 (replica B crashes at frame tick 16000)

In real time, each recorded by `hs-ground live` for the dashboard captures (the same flights:
lockstep makes a seed's flight identical in either pacing; fly.py fails unless each real-time
truth.csv is byte-identical to its as-fast-as-possible twin):

  rt-crosswind, rt-s7, rt-x1

Writes <work>/flights/... and <work>/flights/fly.json. Only the processes this script starts
are ever stopped, each by its own process group.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import signal
import socket
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools" / "sil"))
import sil_fdir  # noqa: E402  (management_nav: config/nav.toml with management on)
import sil_triplex  # noqa: E402  (T_DIVERT: X1's crash tick)

S7_FAULTS = "sim/scenarios/faults/s07_receiver_ramp_20s.toml"
X1_TICK = sil_triplex.T_DIVERT  # X1's crash tick, in DIVERT
PORT_SPAN = 1600  # make_all.sh's whole range: base .. base + 1599


def sha256(p: Path) -> str:
    return hashlib.sha256(p.read_bytes()).hexdigest()


def run(cmd: list[str], log: Path) -> int:
    print("fly.py:", " ".join(str(c) for c in cmd[:3]), "...", file=sys.stderr)
    with open(log, "wb") as f:
        return subprocess.run([str(c) for c in cmd], cwd=ROOT, stdout=f, stderr=subprocess.STDOUT).returncode


class Procs:
    """Processes this script started, each the leader of its own process group."""

    def __init__(self) -> None:
        self.live: list[subprocess.Popen] = []

    def start(self, cmd: list, log: Path) -> subprocess.Popen:
        f = open(log, "wb")
        p = subprocess.Popen([str(c) for c in cmd], cwd=ROOT, stdout=f, stderr=subprocess.STDOUT,
                             start_new_session=True)
        self.live.append(p)
        return p

    def stop(self, p: subprocess.Popen, sig: int = signal.SIGINT, grace: float = 5.0) -> None:
        if p.poll() is None:
            try:
                os.killpg(p.pid, sig)
                p.wait(timeout=grace)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL)
                p.wait()
            except ProcessLookupError:
                pass
        if p in self.live:
            self.live.remove(p)

    def stop_all(self) -> None:
        for p in list(self.live):
            self.stop(p, grace=2.0)


def wait_port(port: int, p: subprocess.Popen, timeout: float = 20.0) -> None:
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        if p.poll() is not None:
            raise RuntimeError(f"process exited ({p.returncode}) before listening on :{port}")
        try:
            with socket.create_connection(("127.0.0.1", port), timeout=0.2):
                return
        except OSError:
            time.sleep(0.1)
    raise RuntimeError(f"nothing listening on :{port}")


def realtime(name: str, d: Path, fsw_cmd: list, sim_cmd: list, base: int, bins: dict, procs: Procs) -> dict:
    """One real-time flight with hs-ground live recording it."""
    d.mkdir(parents=True, exist_ok=True)
    for old in (d / "rec").glob("*"):
        old.unlink()
    (d / "rec").mkdir(exist_ok=True)
    ground = procs.start([bins["ground"], "live", "--port-base", base, "--record-dir", d / "rec"], d / "ground-live.log")
    wait_port(base + 180, ground)
    fsw = procs.start(fsw_cmd, d / "fsw.log")
    print(f"fly.py: {name}: real-time flight (about 50 s)", file=sys.stderr)
    sim = procs.start(sim_cmd, d / "sim.log")
    sim_rc = sim.wait(timeout=400)
    try:
        fsw_rc = fsw.wait(timeout=30)
    except subprocess.TimeoutExpired:
        procs.stop(fsw)
        fsw_rc = None
    time.sleep(0.5)
    procs.stop(ground)
    procs.live = [p for p in procs.live if p.poll() is None]
    recs = sorted((d / "rec").glob("*.hsrec"))
    if recs:  # the station's own CSV export of what it received (sensor_health.csv, voter.csv, ...)
        subprocess.run([str(bins["ground"]), "export-csv", str(recs[0]), "--out-dir", str(d / "export")],
                       cwd=ROOT, check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    summary = json.loads((d / "sim" / "summary.json").read_text())
    return {"sim_exit": sim_rc, "fsw_exit": fsw_rc, "recording": str(recs[0].relative_to(d)) if recs else None,
            "sim_pass": (summary.get("pass") or {}).get("pass") is True,
            "truth_sha256": sha256(d / "sim" / "truth.csv")}


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--work", type=Path, required=True)
    ap.add_argument("--port-base", type=int, default=30000)
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--only", default="", help="comma list of flights to fly (default: all)")
    a = ap.parse_args()
    if not (1024 <= a.port_base and a.port_base + PORT_SPAN - 1 <= 65535):
        ap.error(f"--port-base must keep base .. base + {PORT_SPAN - 1} within 1024-65535")
    build = Path(os.environ["HS_BUILD_ROOT"])
    target = Path(os.environ["CARGO_TARGET_DIR"]) / "release"
    fsw_dir = build / "fsw-faults"
    bins = {"fsw": fsw_dir / "hs-fsw", "relay": fsw_dir / "tests" / "hs-fsw-fault-relay",
            "replay": fsw_dir / "hs-fsw-nav-replay", "sim": target / "hs-sim", "ground": target / "hs-ground",
            "voter": target / "hs-voter"}
    out = a.work / "flights"
    out.mkdir(parents=True, exist_ok=True)
    only = set(filter(None, a.only.split(",")))
    want = lambda n: not only or n in only  # noqa: E731
    fly_json = out / "fly.json"
    rec: dict = {}  # this run's flights only: nothing is carried over from an earlier fly.json
    procs = Procs()
    base = a.port_base
    try:
        if want("crosswind"):
            cmd = ["python3", "tools/sil/hs_sil.py", "--fsw", bins["fsw"], "--sim", bins["sim"],
                   "--scenario", "sim/scenarios/precision_crosswind.toml",
                   "--sequence", "config/sequences/precision_landing.toml",
                   "--bounds", "tools/sil/precision_bounds.toml", "--seeds", "1",
                   "--out", out / "crosswind", "--port-base", base]
            rc = run(cmd, out / "crosswind.log")
            rec["crosswind"] = {"exit": rc, "command": "scripts/sil.sh --scenario sim/scenarios/precision_crosswind.toml "
                                "--sequence config/sequences/precision_landing.toml --bounds tools/sil/precision_bounds.toml "
                                "--seeds 1", "dir": "crosswind/seed-0001"}
        if want("s7"):
            cmd = ["python3", "tools/sil/sil_fdir.py", "--fsw", bins["fsw"], "--sim", bins["sim"],
                   "--relay", bins["relay"], "--replay", bins["replay"], "--cases", "S7",
                   "--out", out / "s7", "--port-base", base, "--jobs", "1"]
            rc = run(cmd, out / "s7.log")
            rec["s7"] = {"exit": rc, "command": "scripts/sil-fdir.sh --cases S7", "dir": "s7/S7"}
        if want("triplex"):
            cmd = ["python3", "tools/sil/sil_triplex.py", "--fsw", bins["fsw"], "--voter", bins["voter"],
                   "--sim", bins["sim"], "--seeds", "1", "--cases", "X1", "--out", out / "triplex",
                   "--port-base", base, "--jobs", str(min(a.jobs, 3))]
            rc = run(cmd, out / "triplex.log")
            rec["triplex"] = {"exit": rc, "command": "scripts/sil-triplex.sh --seeds 1 --cases X1", "dir": "triplex"}

        live = base + 1000  # the live station's slot (base + 1000 .. + 1180); replays use base + 1200
        nav = sil_fdir.management_nav(out / "rt-s7")
        if want("rt-crosswind"):
            d = out / "rt-crosswind"
            r = realtime("rt-crosswind", d,
                         [bins["fsw"], "--port-base", live, "--handshake-timeout", "30",
                          "--sequence", "config/sequences/precision_landing.toml"],
                         [bins["sim"], "--scenario", "sim/scenarios/precision_crosswind.toml", "--seed", "1",
                          "--pacing", "realtime", "--port-base", live, "--out-dir", d / "sim"], live, bins, procs)
            rec["rt-crosswind"] = r
        if want("rt-s7"):
            d = out / "rt-s7"
            r = realtime("rt-s7", d,
                         [bins["fsw"], "--port-base", live, "--handshake-timeout", "30", "--nav", nav,
                          "--sequence", "config/sequences/precision_landing_managed.toml"],
                         [bins["sim"], "--scenario", "sim/scenarios/precision_landing.toml", "--seed", "1",
                          "--faults", S7_FAULTS, "--pacing", "realtime", "--port-base", live,
                          "--out-dir", d / "sim"], live, bins, procs)
            rec["rt-s7"] = r
        if want("rt-x1"):
            d = out / "rt-x1"
            r = realtime("rt-x1", d,
                         [bins["voter"], "--port-base", live, "--fsw", bins["fsw"], "--log-dir", d,
                          "--summary", d / "voter.json", "--inject", f"B:crash:{X1_TICK}",
                          "--", "--sequence", "config/sequences/precision_landing.toml"],
                         [bins["sim"], "--scenario", "sim/scenarios/precision_landing.toml", "--seed", "1",
                          "--pacing", "realtime", "--port-base", live, "--out-dir", d / "sim"], live, bins, procs)
            rec["rt-x1"] = r
    finally:
        procs.stop_all()

    # The same flight in either pacing: compare each real-time truth with its afap twin.
    pairs = {"rt-crosswind": out / "crosswind/seed-0001/sim/truth.csv",
             "rt-s7": out / "s7/S7/sim/truth.csv",
             "rt-x1": out / "triplex/simplex-seed-1/sim/truth.csv"}
    for k, afap in pairs.items():
        if k in rec:
            rec[k]["afap_truth"] = str(afap.relative_to(out))
            rec[k]["truth_identical_to_afap"] = afap.is_file() and rec[k]["truth_sha256"] == sha256(afap)
    fly_json.write_text(json.dumps(rec, indent=2, default=str) + "\n")
    print(json.dumps(rec, indent=2, default=str), file=sys.stderr)

    def failed(v: dict) -> bool:
        if "exit" in v:  # an as-fast-as-possible runner
            return v["exit"] != 0
        # a real-time flight: both processes clean, the sim's gate passed, and the same flight
        return (v["sim_exit"] != 0 or v["fsw_exit"] != 0 or v["sim_pass"] is not True
                or v.get("truth_identical_to_afap") is not True)

    bad = [k for k, v in rec.items() if failed(v)]
    if bad:
        print(f"fly.py: flights that failed: {bad}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
