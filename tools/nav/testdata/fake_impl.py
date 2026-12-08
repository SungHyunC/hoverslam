#!/usr/bin/env python3
"""A stand-in third implementation for the cross-check's end-to-end tests (test_replay_tools.py).

    crosscheck.py ... --impl "fake=python3 fake_impl.py MODE HS_NAV_REPLAY"

crosscheck.py appends `--vehicle V --site S --nav N LOG OUTPUT`. The tool runs
hs-nav-replay with them, then, by MODE:

* faithful: relabels the output as implementation 1, as fsw's C++ filter would write it;
* flip:K: the same, and flips the lowest bit of record K's tick;
* same-code: leaves the output as Rust's (implementation 2);
* read-all: like faithful, but writes an output without records where hs-nav-replay refuses the log;
* refuse: exits with 1 without an output, as for a log that section 10.1 refuses;
* crash: exits with 3.
"""

from __future__ import annotations

import struct
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import navfiles  # noqa: E402


def main() -> int:
    mode, rust, *args = sys.argv[1:]
    output = Path(args[-1])
    if mode == "crash":
        return 3
    if mode == "refuse":
        return 1
    code = subprocess.run([rust, "-q", *args]).returncode
    if code == 1 and mode == "read-all":
        output.write_bytes(navfiles.NavOutputHeader(navfiles.FSW_CPP, 0, 0, 0, 0, 0).encode())
        return 0
    if code != 0:
        return code
    data = bytearray(output.read_bytes())
    if mode != "same-code":
        data[10:12] = struct.pack(">H", navfiles.FSW_CPP)
    if mode.startswith("flip:"):
        k = int(mode.split(":")[1])
        data[navfiles.FILE_HEADER_SIZE + k * navfiles.NAV_RECORD_SIZE + 7] ^= 1
    output.write_bytes(bytes(data))
    return 0


if __name__ == "__main__":
    sys.exit(main())
