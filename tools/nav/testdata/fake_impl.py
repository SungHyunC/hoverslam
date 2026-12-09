#!/usr/bin/env python3
"""A stand-in third implementation for the cross-check's end-to-end tests (test_replay_tools.py).

    crosscheck.py ... --impl "fake=python3 fake_impl.py MODE HS_NAV_REPLAY"

crosscheck.py appends `--vehicle V --site S --nav N LOG OUTPUT`. The tool runs
hs-nav-replay with them, then, by MODE:

* faithful: relabels the output as implementation 1, as fsw's C++ filter would write it;
* stage-2: like faithful, but refuses a nav.toml with management.enabled = true as not
  implemented (exit 2, as fsw's C++ filter does until its port of section 12 lands);
* flip:K: the same, and flips the lowest bit of record K's tick;
* same-code: leaves the output as Rust's (implementation 2);
* read-all: like faithful, but writes an output without records where hs-nav-replay refuses the log;
* mgmt-flip:K: like faithful, and adds 1 to record K's monitor_flags in the management records
  (given --management PATH, which hs-nav-replay writes);
* refuse: exits with 1 without an output, as for a log that section 10.1 refuses;
* crash: exits with 3;
* mutant:DEST=SRC: runs the Python reference instead, with the parameter DEST read
  from SRC (hs_nav_ref.Params names), and labels the output as implementation 1:
  an implementation that reads the wrong configuration key.
"""

from __future__ import annotations

import argparse
import dataclasses
import json
import struct
import subprocess
import sys
import tomllib
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import navfiles  # noqa: E402
import replay_ref  # noqa: E402


def mutant(spec: str, args: list) -> int:
    dest, src = spec.split("=")
    p = argparse.ArgumentParser()
    for k in ("--vehicle", "--site", "--nav"):
        p.add_argument(k, type=Path, required=True)
    p.add_argument("log", type=Path)
    p.add_argument("output", type=Path)
    a = p.parse_args(args)
    config = replay_ref.load_config(a.vehicle, a.site, a.nav)
    config.params = dataclasses.replace(config.params, **{dest: getattr(config.params, src)})
    replay_ref.replay_file(a.log, config, a.output)
    data = bytearray(a.output.read_bytes())
    data[10:12] = struct.pack(">H", navfiles.FSW_CPP)
    a.output.write_bytes(bytes(data))
    return 0


def main() -> int:
    mode, rust, *args = sys.argv[1:]
    output = Path(args[-1])
    if mode == "crash":
        return 3
    if mode == "refuse":
        return 1
    if mode.startswith("mutant:"):
        return mutant(mode.split(":", 1)[1], args)
    if mode == "stage-2":
        nav = Path(args[args.index("--nav") + 1])
        if tomllib.loads(nav.read_text(encoding="utf-8"))["management"]["enabled"]:
            print("fake: management.enabled = true: measurement management is not implemented", file=sys.stderr)
            return 2
    code = subprocess.run([rust, "-q", *args]).returncode
    if code == 1 and mode == "read-all":
        output.write_bytes(navfiles.NavOutputHeader(navfiles.FSW_CPP, 0, 0, 0, 0, 0).encode())
        return 0
    if code != 0:
        return code
    data = bytearray(output.read_bytes())
    if mode != "same-code":
        data[10:12] = struct.pack(">H", navfiles.FSW_CPP)
    if mode.startswith("mgmt-flip:") and "--management" in args:
        path = Path(args[args.index("--management") + 1])
        lines = path.read_text(encoding="utf-8").splitlines()
        k = int(mode.split(":")[1])
        record = json.loads(lines[k])
        record["monitor_flags"] += 1
        lines[k] = json.dumps(record)
        path.write_text("".join(line + "\n" for line in lines), encoding="utf-8")
    if mode.startswith("flip:"):
        k = int(mode.split(":")[1])
        data[navfiles.FILE_HEADER_SIZE + k * navfiles.NAV_RECORD_SIZE + 7] ^= 1
    output.write_bytes(bytes(data))
    return 0


if __name__ == "__main__":
    sys.exit(main())
