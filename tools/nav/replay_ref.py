#!/usr/bin/env python3
"""Runs the reference filter over a sensor replay log and writes its nav output (docs/nav.md section 10.3).

The Python side of the navigation cross-check: reads a `.hssens` (section
10.1), runs hs_nav_ref.py over every SensorFrame and writes a `.hsnav`
(section 10.2) as implementation 3, for hs-nav-compare to check the Rust and
C++ filters against.

    python3 tools/nav/replay_ref.py out/sil/seed-0001/sim/sensors.hssens out/nav/seed-0001.python.hsnav
    python3 tools/nav/replay_ref.py --nav my-nav.toml --stats stats.json LOG OUTPUT

With nav.toml management.enabled = true the frames go through the measurement
management of section 12 (mm_ref.py) first; the nav output is still format
version 2, the filter's records, the --stats file lists the management
events, and --management PATH writes every frame's management record as a JSON
line (MgmtRecord.to_json; non-finite floats as "nan", "inf", "-inf"), as
hs-nav-replay does, for the cross-check to compare exactly. fsw's C++ replay
tool refuses such a nav.toml until its port lands.

The configuration files default to the repository's config/vehicle.toml,
site.toml and nav.toml. Every packet is decoded as strictly as the generated
codecs do (navfiles.py), so a log hs-nav-replay refuses is refused here too.

Exit code 0: written; 1: the log could not be read (a record the codec
rejects, section 10.1) or the output could not be written; 2: usage or
configuration error; 3: unexpected exception (a bug in this tool or the
reference, never a refusal). After exit code 1 or 3 neither the output nor
the --stats (or --management) file exists.
"""

from __future__ import annotations

import argparse
import contextlib
import json
import math
import os
import sys
import time
import tomllib
import traceback
from dataclasses import dataclass, field
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import hs_nav_ref as ref  # noqa: E402
import mm_ref  # noqa: E402
import navfiles  # noqa: E402

ROOT = HERE.parent.parent
STATUS_NAMES = {ref.UNINITIALIZED: "UNINITIALIZED", ref.ALIGNING: "ALIGNING", ref.NOMINAL: "NOMINAL",
                ref.DEGRADED: "DEGRADED", ref.INVALID: "INVALID"}


class ConfigError(ValueError):
    """A configuration file is missing or invalid."""


@dataclass
class Config:
    """What the filter reads, and the config hashes of the three files."""

    params: ref.Params
    vehicle_hash: int
    site_hash: int
    nav_hash: int
    mgmt: mm_ref.MgmtParams | None = None


def load_config(vehicle: Path, site: Path, nav: Path) -> Config:
    docs, hashes = [], []
    for kind, path in (("vehicle", vehicle), ("site", site), ("nav", nav)):
        try:
            data = path.read_bytes()
            docs.append(tomllib.loads(data.decode("utf-8")))
        except (OSError, UnicodeDecodeError, tomllib.TOMLDecodeError) as e:
            raise ConfigError(f"reading {kind} file {path}: {e}") from None
        hashes.append(navfiles.config_hash(data))
    try:
        params = ref.params_from_config(*docs)
        mgmt = mm_ref.mgmt_params_from_config(docs[0], docs[2])
    except (KeyError, StopIteration, TypeError, ValueError) as e:
        raise ConfigError(f"configuration {vehicle}, {site}, {nav}: {type(e).__name__}: {e}") from None
    return Config(params, *hashes, mgmt)


@dataclass
class ReplayStats:
    frames: int
    ignored: int  # frames not after the previous processed one (section 4.2, step 1)
    elapsed_s: float  # decoding, filtering, encoding and writing
    step_s: float  # sum of NavFilter.step times
    last: ref.NavRecord | None
    warnings: list
    managed: bool = False
    events: list = field(default_factory=list)  # (frame, met_us, name, value) of every management event
    last_management: dict | None = None  # the last frame's management record (to_json)

    def to_json(self) -> dict:
        last = self.last
        return {
            "frames": self.frames,
            "ignored_frames": self.ignored,
            "elapsed_s": self.elapsed_s,
            "throughput_frames_per_s": self.frames / max(self.elapsed_s, 1e-12),
            "step_us_mean": 1e6 * self.step_s / max(self.frames, 1),
            "final_status": STATUS_NAMES.get(last.nav_status, str(last.nav_status)) if last else None,
            "final_counts": list(last.counts) if last else None,
            "warnings": self.warnings,
            "management": {
                "events": [{"frame": k, "met_us": t, "event": n, "value": json_safe(v)} for k, t, n, v in self.events],
                "final": json_safe(self.last_management),
            } if self.managed else None,
        }


def json_safe(x):
    """x with non-finite floats as the strings "nan", "inf", "-inf" (JSON has no such numbers)."""
    if isinstance(x, float) and not math.isfinite(x):
        return repr(x)
    if isinstance(x, (list, tuple)):
        return [json_safe(e) for e in x]
    if isinstance(x, dict):
        return {k: json_safe(v) for k, v in x.items()}
    return x


def replay(log: bytes, config: Config, out, management=None) -> ReplayStats:
    """Writes the nav output of the whole sensor log `log` to the binary stream `out`, and with
    management on each frame's management record as a JSON line to the text stream `management`."""
    start = time.perf_counter()
    managed = config.mgmt is not None and config.mgmt.enabled
    header, frames = navfiles.read_sensor_log(log, per_unit=managed)
    schema = navfiles.schema_hash()
    warnings = []
    for what, logged, given in (("vehicle.toml", header.vehicle_hash, config.vehicle_hash),
                                ("site.toml", header.site_hash, config.site_hash)):
        if logged != given:
            warnings.append(f"the log was recorded with another {what} (hash {logged:#018x}, given {given:#018x})")
    if header.schema_hash != schema:
        warnings.append(f"the log's packets use schema {header.schema_hash:#018x}, this tool decodes {schema:#018x}")
    out.write(navfiles.NavOutputHeader(
        navfiles.PYTHON_REFERENCE, navfiles.fnv1a64(log), config.vehicle_hash, config.site_hash,
        config.nav_hash, schema,
    ).encode())
    nav = mm_ref.ManagedNavFilter(config.params, config.mgmt) if managed else ref.NavFilter(config.params)
    ignored, last_met, step_s, record = 0, None, 0.0, None
    events, last_management = [], None
    for k, frame in enumerate(frames):
        if last_met is not None and frame["met_us"] <= last_met:
            ignored += 1
        else:
            last_met = frame["met_us"]
        t0 = time.perf_counter()
        if managed:
            record, mr = nav.step(frame)
        else:
            record = nav.step(frame)
        step_s += time.perf_counter() - t0
        if managed:
            last_management = mr.to_json()
            if management is not None:
                management.write(json.dumps(json_safe(last_management)) + "\n")
            events.extend((k, frame["met_us"], name, value) for name, value in mr.events)
        out.write(navfiles.encode_nav_record(record))
    return ReplayStats(len(frames), ignored, time.perf_counter() - start, step_s, record, warnings, managed, events,
                       last_management)


def replay_file(log: Path, config: Config, output: Path, stats_path: Path | None = None,
                management_path: Path | None = None) -> ReplayStats:
    """replay() from and to files, ReplayStats.to_json() to stats_path and the management records
    to management_path if given.

    The output is renamed into place last: on success every file exists, on
    failure none.
    """
    data = log.read_bytes()
    tmp = output.with_name(output.name + ".partial")
    mtmp = management_path.with_name(management_path.name + ".partial") if management_path else None
    stats_written = False
    try:
        with open(tmp, "wb") as f, (open(mtmp, "w", encoding="utf-8", newline="\n") if mtmp
                                    else contextlib.nullcontext()) as m:
            stats = replay(data, config, f, m)
        if mtmp is not None:
            os.replace(mtmp, management_path)
        if stats_path is not None:
            stats_path.write_text(json.dumps(stats.to_json(), indent=2) + "\n", encoding="utf-8")
            stats_written = True
        os.replace(tmp, output)
    except BaseException:
        tmp.unlink(missing_ok=True)
        if mtmp is not None:
            mtmp.unlink(missing_ok=True)
            management_path.unlink(missing_ok=True)
        if stats_written:
            stats_path.unlink(missing_ok=True)
        raise
    return stats


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description="Run the reference nav filter over a sensor log; write a .hsnav.")
    p.add_argument("log", type=Path, help="sensor replay log (.hssens) to read")
    p.add_argument("output", type=Path, help="nav output file (.hsnav) to write")
    p.add_argument("--vehicle", type=Path, default=ROOT / "config" / "vehicle.toml")
    p.add_argument("--site", type=Path, default=ROOT / "config" / "site.toml")
    p.add_argument("--nav", type=Path, default=ROOT / "config" / "nav.toml")
    p.add_argument("--stats", type=Path, metavar="PATH", help="also write timing and final state as JSON")
    p.add_argument("--management", type=Path, metavar="PATH",
                   help="also write every frame's management record as a JSON line (empty with management off)")
    p.add_argument("-q", "--quiet", action="store_true", help="print only errors and warnings")
    args = p.parse_args(argv)
    try:
        return run(args)
    except Exception:  # noqa: BLE001 - a bug: exit 3, so that it never passes for a refusal (exit 1)
        traceback.print_exc()
        print("replay_ref: unexpected exception (exit code 3)", file=sys.stderr)
        return 3


def run(args) -> int:
    try:
        config = load_config(args.vehicle, args.site, args.nav)
    except ConfigError as e:
        print(f"replay_ref: {e}", file=sys.stderr)
        return 2
    if not args.log.is_file():
        print(f"replay_ref: sensor log {args.log} does not exist", file=sys.stderr)
        return 2
    try:
        stats = replay_file(args.log, config, args.output, args.stats, args.management)
    except (OSError, navfiles.FormatError) as e:
        print(f"replay_ref: replaying {args.log}: {e}", file=sys.stderr)
        return 1
    for w in stats.warnings:
        print(f"replay_ref: warning: {w}", file=sys.stderr)
    if not args.quiet:
        for _, met_us, name, value in stats.events:
            shown = int(value) if math.isfinite(value) and value.is_integer() else repr(value)
            print(f"replay_ref: management event at met {met_us} us: {name} {shown}", file=sys.stderr)
        s = stats.to_json()
        print(
            f"replay_ref: {stats.frames} frames ({stats.ignored} ignored) -> {args.output} in "
            f"{stats.elapsed_s:.2f} s ({s['throughput_frames_per_s']:.0f} frames/s); filter step mean "
            f"{s['step_us_mean']:.0f} us; final status {s['final_status']}, counts {s['final_counts']}",
            file=sys.stderr,
        )
    return 0


if __name__ == "__main__":
    sys.exit(main())
