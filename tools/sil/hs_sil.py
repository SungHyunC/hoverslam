#!/usr/bin/env python3
"""hoverslam SIL campaign runner: fly hs-fsw against hs-sim for a list of seeds.

Each run starts one hs-fsw and one hs-sim on their own UDP port base, waits for
both, reads the simulator's summary.json and the execution-time statistics fsw
prints at exit, and scores the run. The campaign then writes report.json and
report.md and exits non-zero if any run failed.

Standard library only (Python >= 3.10), so it runs on a bare CI image.

The unit of work is a RunSpec (seed plus extra simulator and fsw arguments, and
optionally its own scenario file and a fault relay between hs-sim and hs-fsw).
The Monte Carlo runner, tools/sil/montecarlo.py, builds on this: it generates
RunSpecs from a seeded campaign and flies them with run_campaign; every concurrent
run gets its own port slot.

Usage (normally through scripts/sil.sh, which builds the binaries first):

    hs_sil.py --fsw build/hs-fsw --sim target/release/hs-sim --seeds 1-10 --out out/sil
"""

from __future__ import annotations

import argparse
import binascii
import concurrent.futures
import csv
import dataclasses
import json
import math
import os
import queue
import re
import shlex
import shutil
import signal
import socket
import statistics
import struct
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Any, Iterable, Sequence

# Ports used by one run are port_base + {0, 1, 100, 101, 110, 180} (docs/icd.md section 2),
# so slots 200 apart never overlap.
PORT_SLOT_STRIDE = 200
EXIT_OK, EXIT_FAILED, EXIT_USAGE, EXIT_INTERRUPTED = 0, 1, 2, 130

# hs-fsw's exit code after LOCKSTEP_LOST (fsw/include/hoverslam/exit_code.hpp).
FSW_EXIT_LOCKSTEP_TIMEOUT = 4
# hs-fsw prints this at exit (fsw/src/app.cpp). The runner fails a run whose
# output does not match, so a format change cannot silently drop the numbers.
_FSW_EXIT_RE = re.compile(r"^hs-fsw: exit (?P<code>-?\d+), final mode (?P<mode>\w+)\s*$", re.M)
_FSW_STATS_RE = re.compile(
    r"cycles (?P<cycles>\d+), exec time mean (?P<mean>[\d.]+) us, "
    r"p50 <= (?P<p50>\d+) us, p99 <= (?P<p99>\d+) us, p99\.9 <= (?P<p999>\d+) us, "
    r"max (?P<max>\d+) us, overruns (?P<overruns>\d+)"
)
_FSW_EVENTS_RE = re.compile(r", events (?P<sent>\d+), .*, events dropped (?P<dropped>\d+)")


# Sensor replay log of a run with --record-sensors (docs/nav.md section 10.1).
SENSOR_LOG = "sensors.hssens"

# interface/messages.toml enums the runner reads (test_hs_sil.py checks them against the schema).
FLIGHT_MODES = ("BOOT", "IDLE", "ARMED", "ASCENT", "HOVER", "DESCENT", "LANDED", "ABORT", "DIVERT", "TERMINAL_DESCENT")
EVENT_KINDS = ("INFO", "MODE_CHANGE", "FAULT_RAISED", "FAULT_CLEARED", "CMD_ACK", "CMD_NACK")
FAULT_CODES = (
    "NONE", "IMU_INVALID", "GNSS_LOST", "ALTIMETER_INVALID", "ENGINE_PRESSURE", "ATTITUDE_LIMIT",
    "LOOP_OVERRUN", "LOCKSTEP_LOST", "PROPELLANT_LOW", "NAV_INVALID", "PLANNER_OVERRUN", "IMU_DISAGREE",
    "GNSS_DISAGREE", "ALTIMETER_DISAGREE", "SENSOR_REDUNDANCY_LOW", "NAV_MONITOR", "LEG_SENSOR_FAULT",
    "TOUCHDOWN_DISAGREE", "CHANNEL_ISOLATED",
)
INFO_CODES = (
    "NONE", "BOOT_COMPLETE", "LOCKSTEP_GAP", "TOUCHDOWN", "ENGINE_CUTOFF", "STALE_SENSOR_FRAME", "HOVER_START",
    "PROPELLANT_DESCENT", "HARD_IMPACT", "IMU_DEGRADED", "DIVERT_ABANDONED", "NAV_RESET", "IMPACT_SINK_RATE",
    "IMPACT_HORIZONTAL_SPEED", "IMPACT_TILT", "IMPACT_TIP_OVER", "SENSOR_ISOLATED", "GNSS_CALIBRATED",
    "NAV_MONITOR_CHANGE", "LEG_CONTACT", "CHANNEL_REJOINED",
)
# fsw's own out-of-limits touchdown verdict (docs/icd.md section 7.1): any of these fails a gated run.
IMPACT_INFO = ("HARD_IMPACT", "IMPACT_SINK_RATE", "IMPACT_HORIZONTAL_SPEED", "IMPACT_TILT", "IMPACT_TIP_OVER")
GROUND_PORT_OFFSET = 100  # fsw sends TelemetryEvent here (docs/icd.md section 2)
RELAY_FSW_PORT_OFFSET = PORT_SLOT_STRIDE  # hs-fsw's port base above hs-sim's when a relay runs
RELAY_RESULT = "relay.json"
EVENT_LOG = "events.csv"
LANDED_STATE = "fsw_landed.json"  # fsw's first LANDED TelemetryState and its base-centre estimate


def _name(names: Sequence[str], value: int) -> str:
    return names[value] if 0 <= value < len(names) else str(value)


def crc16_ccitt_false(data: bytes) -> int:
    """CRC-16/CCITT-FALSE (docs/icd.md section 3): binascii's CRC-CCITT (polynomial 0x1021, not
    reflected) from 0xFFFF, in C. The event listener checks every telemetry datagram of a
    flight, and a bitwise loop in Python fell behind fsw as fast as possible on a CI runner."""
    return binascii.crc_hqx(data, 0xFFFF)


# TelemetryEvent (APID 0x101): 6 B primary + 16 B secondary header, 25 B payload, 2 B CRC.
_EVENT_APID = 0x101
_EVENT_SIZE = 6 + 16 + 25 + 2


def decode_event(datagram: bytes) -> dict[str, Any] | None:
    """A TelemetryEvent packet as a dict, or None for any other or malformed datagram.

    Checks what the ICD's strict decoder checks except the enum ranges: unknown
    enum values come back as numbers, so a new mode or fault still reaches the gate.
    """
    if len(datagram) != _EVENT_SIZE:
        return None
    word = int.from_bytes(datagram[0:2], "big")
    if word >> 13 != 0 or (word >> 12) & 1 != 0 or (word >> 11) & 1 != 1 or word & 0x7FF != _EVENT_APID:
        return None
    if datagram[2] >> 6 != 0b11 or int.from_bytes(datagram[4:6], "big") != _EVENT_SIZE - 6 - 1:
        return None
    if crc16_ccitt_false(datagram[:-2]) != int.from_bytes(datagram[-2:], "big"):
        return None
    p = datagram[22:-2]
    kind = p[4]
    return {
        "tick": int.from_bytes(datagram[6:14], "big"),
        "met_s": int.from_bytes(datagram[14:22], "big") / 1e6,
        "event_id": int.from_bytes(p[0:4], "big"),
        "kind": _name(EVENT_KINDS, kind),
        "mode_from": _name(FLIGHT_MODES, p[6]) if kind == 1 else "",
        "mode_to": _name(FLIGHT_MODES, p[7]) if kind == 1 else "",
        "fault": _name(FAULT_CODES, int.from_bytes(p[8:10], "big")) if kind in (2, 3) else "",
        "code": int.from_bytes(p[17:21], "big"),
        "value": struct.unpack(">f", p[21:25])[0],
    }


# TelemetryState (APID 0x100): 6 B primary + 16 B secondary header, 224 B payload, 2 B CRC.
# Payload offsets (interface/messages.toml, packed big-endian): mode u8 at 0, active_faults
# u32 at 1, position_est_m f32[3] at 5, velocity_est_mps f32[3] at 17, attitude_est_q
# f32[4] (w, x, y, z) at 29.
_STATE_APID = 0x100
_STATE_SIZE = 6 + 16 + 224 + 2


def _check_header(datagram: bytes, apid: int, size: int) -> bool:
    if len(datagram) != size:
        return False
    word = int.from_bytes(datagram[0:2], "big")
    if word >> 13 != 0 or (word >> 12) & 1 != 0 or (word >> 11) & 1 != 1 or word & 0x7FF != apid:
        return False
    if datagram[2] >> 6 != 0b11 or int.from_bytes(datagram[4:6], "big") != size - 6 - 1:
        return False
    return crc16_ccitt_false(datagram[:-2]) == int.from_bytes(datagram[-2:], "big")


_LANDED = FLIGHT_MODES.index("LANDED")  # TelemetryState payload byte 0 (offset 22): the mode


def decode_state(datagram: bytes) -> dict[str, Any] | None:
    """The fields of a TelemetryState packet the gate uses, or None for any other or malformed datagram."""
    if not _check_header(datagram, _STATE_APID, _STATE_SIZE):
        return None
    p = datagram[22:-2]
    return {
        "tick": int.from_bytes(datagram[6:14], "big"),
        "met_s": int.from_bytes(datagram[14:22], "big") / 1e6,
        "mode": _name(FLIGHT_MODES, p[0]),
        "position_est_m": list(struct.unpack(">3f", p[5:17])),
        "attitude_est_q": list(struct.unpack(">4f", p[29:45])),
    }


def base_centre(position_com_m: Sequence[float], q_wxyz: Sequence[float], com_height_m: float) -> list[float]:
    """Base centre (the landing-gear plane's centre) from the CoM and the body-to-world attitude.

    base = p_com + R(q) (0, 0, -h), with h the CoM height above the base (docs/icd.md section 1).
    R(q) (0, 0, 1) is R's third column. The quaternion is normalised first: it arrives as f32.
    """
    w, x, y, z = q_wxyz
    n = math.sqrt(w * w + x * x + y * y + z * z)
    if not n > 0.0:
        return [math.nan, math.nan, math.nan]
    w, x, y, z = w / n, x / n, y / n, z / n
    col = (2.0 * (x * z + w * y), 2.0 * (y * z - w * x), 1.0 - 2.0 * (x * x + y * y))
    return [position_com_m[i] - com_height_m * col[i] for i in range(3)]


class EventListener:
    """Collects fsw's TelemetryEvent packets on a run's ground port, on a thread.

    The runner has no ground station, so it binds the ground port itself; fsw sends
    telemetry there whether or not anyone listens (docs/icd.md section 2). Of the
    telemetry state packets on the same port it keeps the first one in LANDED: fsw's
    own estimate at touchdown (`first_landed`); plan packets are discarded.
    """

    def __init__(self, port: int) -> None:
        self.events: list[dict[str, Any]] = []
        self.first_landed: dict[str, Any] | None = None
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 22)
        except OSError:
            pass
        self._sock.bind(("127.0.0.1", port))
        self._sock.settimeout(0.05)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                data = self._sock.recv(2048)
            except TimeoutError:
                continue
            except OSError:
                return
            self._take(data)

    def _take(self, data: bytes) -> None:
        if len(data) == _EVENT_SIZE and (event := decode_event(data)) is not None:
            self.events.append(event)
        elif (len(data) == _STATE_SIZE and self.first_landed is None and data[22] == _LANDED
              and (state := decode_state(data)) is not None):
            # Only the first LANDED state is kept: the others are skipped before their CRC, so the
            # thread keeps up with fsw's 4500 state packets of a long flight. Datagrams on
            # loopback arrive in order.
            self.first_landed = state

    def close(self) -> list[dict[str, Any]]:
        """Stop after draining what has arrived; the events in arrival order."""
        self._stop.set()
        self._thread.join()
        self._sock.setblocking(False)
        while True:
            try:
                data = self._sock.recv(2048)
            except OSError:
                break
            self._take(data)
        self._sock.close()
        return self.events


def event_failures(
    events: list[dict[str, Any]],
    fsw: dict[str, Any] | None,
    forbidden_modes: Sequence[str],
    forbid_faults: bool,
    allowed_faults: Sequence[str] = (),
) -> list[str]:
    """Gate failures from fsw's event stream: forbidden mode entries, raised faults, fsw's own
    HARD_IMPACT verdict, lost events."""
    failures: list[str] = []
    for e in events:
        info = _name(INFO_CODES, e["code"]) if e["kind"] == "INFO" else ""
        if info in IMPACT_INFO:
            # Defence in depth: HARD_IMPACT also leaves fsw in ABORT, which the mode checks catch.
            failures.append(f"fsw event: INFO {info} at MET {e['met_s']:.2f} s (value {e['value']:g})")
        elif e["kind"] == "MODE_CHANGE" and e["mode_to"] in forbidden_modes:
            failures.append(f"fsw event: MODE_CHANGE {e['mode_from']} -> {e['mode_to']} at MET {e['met_s']:.2f} s")
        elif e["kind"] == "FAULT_RAISED" and forbid_faults and e["fault"] not in allowed_faults:
            failures.append(f"fsw event: FAULT_RAISED {e['fault']} at MET {e['met_s']:.2f} s (value {e['value']:g})")
    # A gate on events needs all of them: compare with what fsw says it sent.
    ids = sorted(e["event_id"] for e in events)
    sent = None if fsw is None else fsw.get("events_sent")
    if sent is None:
        failures.append("fsw events: hs-fsw did not report how many events it sent")
    elif len(set(ids)) != sent or (ids and ids[-1] - ids[0] + 1 != sent):
        failures.append(f"fsw events: received {len(set(ids))} of {sent} sent")
    if fsw is not None and fsw.get("events_dropped"):
        failures.append(f"fsw events: {fsw['events_dropped']} dropped from fsw's event queue")
    return failures


def write_events(path: Path, events: list[dict[str, Any]]) -> None:
    fields = ("tick", "met_s", "event_id", "kind", "mode_from", "mode_to", "fault", "code", "value")
    with path.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=fields, lineterminator="\n")
        w.writeheader()
        w.writerows(events)


@dataclasses.dataclass(frozen=True)
class RunSpec:
    """One SIL flight. Everything that varies between runs of a campaign lives here."""

    seed: int
    sim_args: tuple[str, ...] = ()
    fsw_args: tuple[str, ...] = ()
    # The run directory's name; default seed-NNNN.
    label: str | None = None
    # hs-sim --scenario for this run only (a generated copy); default Tools.scenario.
    scenario: Path | None = None
    # hs-fsw --sequence for this run only; default Tools.sequence.
    sequence: Path | None = None
    # A man-in-the-middle on the lockstep link: the hs-fsw-fault-relay executable and its
    # fault options (fsw/tests/fault_relay.cpp). fly() adds the port bases, --out and
    # --telemetry-forward. hs-sim then uses the slot's port base and hs-fsw the base
    # RELAY_FSW_PORT_OFFSET above it, so the campaign's slot stride must be at least
    # 2 * PORT_SLOT_STRIDE (run_campaign checks).
    relay: tuple[str, ...] | None = None

    @property
    def name(self) -> str:
        return self.label or f"seed-{self.seed:04d}"


@dataclasses.dataclass(frozen=True)
class Bounds:
    """Regression bounds of one scenario (tools/sil/precision_bounds.toml, docs/sil.md).

    None leaves a quantity ungated. That is for programmatic use: a table read from
    a bounds file must set every key or name it in its `ungated` list (from_table).
    """

    target_pad_id: int | None = None  # the run must be scored against this pad
    # e.g. LANDED: HARD_IMPACT leaves fsw in ABORT. A final IDLE passes for LANDED
    # when truth.csv's mode sequence ends LANDED > IDLE, or LANDED (fsw switched after
    # the last logged row): fsw leaves LANDED for IDLE
    # 5 s after touchdown (docs/icd.md, mode transitions), so a run that ends later
    # than that ends in IDLE.
    fsw_final_mode: str | None = None
    # Modes the flight must never enter: neither in truth.csv's commanded mode nor
    # as a MODE_CHANGE event. A commanded or fault ABORT still ends in LANDED.
    forbidden_modes: tuple[str, ...] | None = None
    # The collapsed truth.csv mode sequence from the mode before the first entry of
    # land_at_modes[1] to the end must be exactly this (HOVER, DIVERT,
    # TERMINAL_DESCENT, LANDED), optionally followed by IDLE when it ends in LANDED:
    # no DESCENT after LAND_AT, so DIVERT_ABANDONED fails.
    land_at_modes: tuple[str, ...] | None = None
    forbid_faults: bool | None = None  # fail on a FAULT_RAISED event from fsw...
    # ...unless its fault is listed here. LOOP_OVERRUN is wall-clock: in afap SIL it
    # measures the host's load, and a flight with overruns is bit-identical to one
    # without (docs/sil.md), so the bounds file allows it and the report counts it.
    allowed_faults: tuple[str, ...] | None = None
    max_truth_miss_m: float | None = None  # landing.miss_distance_m
    # |fsw's base-centre estimate in its first LANDED telemetry packet - pad|: the miss as
    # fsw believes it (fsw_miss).
    max_fsw_miss_m: float | None = None
    max_touchdown_vertical_mps: float | None = None
    max_touchdown_lateral_mps: float | None = None
    # Campaign-level: the median over the campaign's runs (campaign_failures). The
    # per-run maxima above come from the worst of 50-100 seeds; a systematic error
    # moves every run, so the median of even a few seeds sees it first.
    max_median_truth_miss_m: float | None = None
    max_median_fsw_miss_m: float | None = None

    @property
    def needs_events(self) -> bool:
        return bool(self.forbidden_modes) or bool(self.forbid_faults)

    @classmethod
    def from_table(cls, name: str, table: dict[str, Any]) -> "Bounds":
        """Bounds from one TOML table: every field set, or named in `ungated` with a reason in a comment."""
        fields = [f.name for f in dataclasses.fields(cls)]
        unknown = sorted(set(table) - set(fields) - {"derivation", "median_derivation", "ungated"})
        if unknown:
            raise ValueError(f"bounds for {name!r}: unknown keys {unknown}")
        ungated = table.get("ungated", [])
        if not isinstance(ungated, list) or any(k not in fields for k in ungated):
            raise ValueError(f"bounds for {name!r}: ungated must list bound keys, got {ungated!r}")
        both = sorted(k for k in ungated if k in table)
        if both:
            raise ValueError(f"bounds for {name!r}: {both} both set and listed as ungated")
        missing = [k for k in fields if k not in table and k not in ungated]
        if missing:
            raise ValueError(f"bounds for {name!r}: missing keys {missing} (set them or list them in ungated)")
        values = {k: (tuple(v) if isinstance(v, list) else v) for k, v in table.items() if k in fields}
        for key, known in (("forbidden_modes", FLIGHT_MODES), ("land_at_modes", FLIGHT_MODES),
                           ("allowed_faults", FAULT_CODES)):
            bad = [m for m in values.get(key) or () if m not in known]
            if bad:
                raise ValueError(f"bounds for {name!r}: {key} has unknown names {bad}")
        if values.get("land_at_modes") is not None and len(values["land_at_modes"]) < 2:
            raise ValueError(f"bounds for {name!r}: land_at_modes needs at least two modes")
        return cls(**values)


def load_bounds(path: Path) -> dict[str, Bounds]:
    """Scenario name ([scenario] name) -> Bounds, from a TOML file of one table per scenario."""
    import tomllib  # Python >= 3.11; only --bounds needs it

    data = tomllib.loads(path.read_text(encoding="utf-8"))
    return {name: Bounds.from_table(name, table) for name, table in data.items() if isinstance(table, dict)}


def scenario_name(path: Path) -> str | None:
    """[scenario] name of a scenario file (stdlib TOML when available, else a line scan)."""
    text = path.read_text(encoding="utf-8")
    try:
        import tomllib

        return tomllib.loads(text).get("scenario", {}).get("name")
    except ImportError:
        m = re.search(r'^\[scenario\][^\[]*?^name\s*=\s*"([^"]*)"', text, re.M | re.S)
        return m[1] if m else None


@dataclasses.dataclass(frozen=True)
class Criteria:
    """Campaign-level pass criteria on top of the simulator's own verdict."""

    max_overruns: int | None = None  # None: report overruns but do not fail on them
    # Scenario name -> regression bounds. None: no bounds. A scenario missing
    # from a given table fails the run, so a renamed scenario cannot go ungated.
    bounds: dict[str, Bounds] | None = None
    bounds_file: Path | None = None  # for the report only
    command: str | None = None  # the command line that ran the campaign, for the report


@dataclasses.dataclass(frozen=True)
class Tools:
    fsw: Path
    sim: Path
    scenario: Path
    sequence: Path
    vehicle: Path
    fsw_config: Path
    record_sensors: bool = False  # hs-sim --record-sensors <run>/sim/sensors.hssens


def portable_command(command: str, cwd: Path | None = None) -> str:
    """`command` for a committed report: each absolute path under `cwd` (default: the current
    directory) made relative to it, and any other under the home directory written from `~`,
    so no report carries a local path."""
    base = (cwd or Path.cwd()).resolve()
    home = Path.home().resolve()
    out = []
    for word in shlex.split(command):
        key, eq, val = word.partition("=") if word.startswith("--") and "=" in word else ("", "", word)
        if val.startswith("/") or re.match(r"^[A-Za-z]:[\\/]", val):
            pth = Path(val)
            if pth.is_relative_to(base):
                val = pth.relative_to(base).as_posix()
            elif pth.is_relative_to(home):
                val = "~/" + pth.relative_to(home).as_posix()
        word = key + eq + val
        out.append(word if re.fullmatch(r"[A-Za-z0-9_./=:,+@~%-]+", word) else shlex.quote(word))
    return " ".join(out)


def parse_seeds(text: str) -> list[int]:
    """'1-3,7,10-11' -> [1, 2, 3, 7, 10, 11]; order kept, duplicates rejected."""
    seeds: list[int] = []
    for part in text.split(","):
        part = part.strip()
        if not part:
            continue
        if "-" in part:
            lo_s, hi_s = part.split("-", 1)
            lo, hi = int(lo_s), int(hi_s)
            if hi < lo:
                raise ValueError(f"descending seed range {part!r}")
            seeds.extend(range(lo, hi + 1))
        else:
            seeds.append(int(part))
    if not seeds:
        raise ValueError("no seeds given")
    if any(s < 0 for s in seeds):
        raise ValueError("seeds must be non-negative")
    if len(set(seeds)) != len(seeds):
        raise ValueError("duplicate seeds")
    return seeds


def parse_fsw_output(text: str) -> dict[str, Any] | None:
    """Exit line and execution-time statistics from hs-fsw's stdout, or None if absent."""
    exit_m = _FSW_EXIT_RE.search(text)
    stats_m = _FSW_STATS_RE.search(text)
    if exit_m is None or stats_m is None:
        return None
    return {
        "exit_code": int(exit_m["code"]),
        "final_mode": exit_m["mode"],
        "cycles": int(stats_m["cycles"]),
        "exec_mean_us": float(stats_m["mean"]),
        # Histogram upper bounds: "p99 <= 46 us".
        "exec_p50_us": int(stats_m["p50"]),
        "exec_p99_us": int(stats_m["p99"]),
        "exec_p999_us": int(stats_m["p999"]),
        "exec_max_us": int(stats_m["max"]),
        "overruns": int(stats_m["overruns"]),
        **(
            {"events_sent": int(events_m["sent"]), "events_dropped": int(events_m["dropped"])}
            if (events_m := _FSW_EVENTS_RE.search(text))
            else {}
        ),
    }


def touchdown_envelope(summary: dict[str, Any]) -> dict[str, Any] | None:
    """The largest vertical speed, lateral speed and tilt over every touchdown of a run.

    hs-sim's summary.json `touchdown_envelope`: the per-field maxima over `touchdowns` (each
    contact). {} for a run without a touchdown; None if the summary has a touchdown but not
    those fields (an older hs-sim), so a caller cannot fall back to the latest touchdown alone.
    """
    if summary.get("touchdown") is None:
        return {}
    contacts = summary.get("touchdowns")
    envelope = summary.get("touchdown_envelope")
    if not isinstance(contacts, list) or not contacts or not isinstance(envelope, dict):
        return None
    return envelope


def truth_metrics(truth_csv: Path, touchdown_tick: int | None) -> dict[str, Any]:
    """LAND_AT-to-touchdown figures from the simulator's truth.csv (empty if it has none).

    The LAND_AT time is the first row whose commanded mode is DIVERT (fsw accepted
    the LAND_AT); the propellant is the mass at the row before it minus the mass at
    the last row at or before the touchdown tick. mode_sequence is the commanded
    mode of every row with repeats collapsed (BOOT, IDLE, ..., LANDED).
    """
    out: dict[str, Any] = {}
    if not truth_csv.is_file():
        return out
    prev: dict[str, str] | None = None
    land_at: dict[str, str] | None = None
    terminal_met: float | None = None
    at_touchdown: dict[str, str] | None = None
    modes: list[int] = []
    with truth_csv.open(newline="", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            mode = int(row["mode"])
            if not modes or modes[-1] != mode:
                modes.append(mode)
            if land_at is None and mode == MODE_DIVERT:
                land_at = prev or row
            if terminal_met is None and mode == MODE_TERMINAL_DESCENT:
                terminal_met = float(row["met_s"])
            if touchdown_tick is not None and int(row["tick"]) <= touchdown_tick:
                at_touchdown = row
            prev = row
    if land_at is not None:
        out["land_at_met_s"] = float(land_at["met_s"])
        out["mass_at_land_at_kg"] = float(land_at["mass_kg"])
        if at_touchdown is not None and int(at_touchdown["tick"]) >= int(land_at["tick"]):
            out["propellant_land_at_to_touchdown_kg"] = float(land_at["mass_kg"]) - float(at_touchdown["mass_kg"])
            out["land_at_to_touchdown_s"] = float(at_touchdown["met_s"]) - float(land_at["met_s"])
    if terminal_met is not None:
        out["terminal_descent_met_s"] = terminal_met
    out["mode_sequence"] = [_name(FLIGHT_MODES, m) for m in modes]
    return out


# ActuatorCommand.mode values in truth.csv (interface/messages.toml FlightMode).
MODE_DIVERT, MODE_TERMINAL_DESCENT = 8, 9


def hypot2(x: float, y: float) -> float:
    """sqrt(x² + y²): correctly rounded on every host and Python version, like the simulator's
    and fsw's hypot2 (docs/sil.md, Determinism). math.hypot's last bit depends on the Python
    version's own algorithm."""
    return math.sqrt(x * x + y * y)


def fsw_landed_base(state: dict[str, Any] | None, com_height_m: float) -> list[float] | None:
    """fsw's estimate of the base centre [E, N, U] in its first LANDED telemetry packet, or None."""
    if state is None:
        return None
    return base_centre(state["position_est_m"], state["attitude_est_q"], com_height_m)


def fsw_miss(summary: dict[str, Any], base_est: list[float] | None) -> float | None:
    """|fsw's base-centre estimate at its first LANDED packet - target pad|, horizontal.

    The miss as the flight software believes it (docs/fsw/guidance.md, "Landing accuracy"):
    guidance flies the estimate onto the pad, so this is the part guidance and control
    answer for, and the truth miss minus it (roughly) is the navigation error at
    touchdown. None without a LANDED packet or a target pad.
    """
    pad = (summary.get("landing") or {}).get("target_pad_position_m")
    if base_est is None or pad is None:
        return None
    return hypot2(base_est[0] - pad[0], base_est[1] - pad[1])


def vehicle_com_height(path: Path) -> float:
    """geometry.com_height_above_base_m of a vehicle.toml (tomllib when available, else a line scan)."""
    text = path.read_text(encoding="utf-8")
    try:
        import tomllib

        return float(tomllib.loads(text)["geometry"]["com_height_above_base_m"])
    except ImportError:
        for line in text.splitlines():
            key, _, rest = line.partition("=")
            if key.strip() == "com_height_above_base_m":
                return float(rest.split("#")[0])
        raise ValueError(f"{path}: no geometry.com_height_above_base_m")


def gnss_bias(summary: dict[str, Any]) -> list[float] | None:
    """The run's GNSS position bias [E, N, U] in m, or None if summary.json does not say.

    The simulator writes "dispersions": null when dispersions are off: zero bias.
    A missing key, or a dispersions object without the bias, is missing data.
    """
    if "dispersions" not in summary:
        return None
    disp = summary["dispersions"]
    if disp is None:
        return [0.0, 0.0, 0.0]
    bias = disp.get("gnss_position_bias_m") if isinstance(disp, dict) else None
    if not isinstance(bias, list) or len(bias) < 2:
        return None
    return bias


def landed_then_idle(seq: list[str] | None) -> bool:
    """True when a mode sequence ends LANDED > IDLE: fsw's timed return to IDLE after a landing."""
    return bool(seq) and len(seq) >= 2 and seq[-2:] == ["LANDED", "IDLE"]


def final_mode_ok(want: str, final: Any, seq: list[str] | None) -> bool:
    """fsw's final mode matches `want`; IDLE counts as LANDED only right after LANDED.

    truth.csv's sequence must end LANDED > IDLE, or LANDED when fsw went to IDLE after
    the simulator's last logged row.
    """
    if final == want:
        return True
    if want != "LANDED" or final != "IDLE" or not seq:
        return False
    return seq[-1] == "LANDED" or landed_then_idle(seq)


def check_bounds(bounds: Bounds, metrics: dict[str, Any]) -> list[str]:
    """Failure texts of one run against its scenario's bounds (a missing or non-finite value fails)."""
    failures: list[str] = []
    if bounds.target_pad_id is not None:
        if metrics.get("target_pad_id") != bounds.target_pad_id or metrics.get("landing_scored") is not True:
            failures.append(
                f"bounds: not scored against pad {bounds.target_pad_id} "
                f"(pad {metrics.get('target_pad_id')}, scored {metrics.get('landing_scored')})"
            )
    seq = metrics.get("mode_sequence")
    if bounds.fsw_final_mode is not None and not final_mode_ok(bounds.fsw_final_mode, metrics.get("final_mode"), seq):
        expected = bounds.fsw_final_mode + (", or IDLE after LANDED" if bounds.fsw_final_mode == "LANDED" else "")
        failures.append(f"bounds: fsw final mode {metrics.get('final_mode')} (expected {expected})")
    if bounds.forbidden_modes or bounds.land_at_modes:
        if not seq:
            failures.append("bounds: no mode sequence (truth.csv)")
            seq = []
    entered = [m for m in bounds.forbidden_modes or () if m in seq]
    if entered:
        failures.append(f"bounds: entered {', '.join(entered)} (mode sequence {' > '.join(seq)})")
    if bounds.land_at_modes and seq:
        want = list(bounds.land_at_modes)
        i = seq.index(want[1]) if want[1] in seq else -1
        tail = seq[i - 1 :]
        if want[-1] == "LANDED" and landed_then_idle(tail):
            tail = tail[:-1]
        if i < 1 or tail != want:
            failures.append(
                f"bounds: mode sequence from LAND_AT {' > '.join(seq[i - 1 :]) if i >= 1 else f'has no {want[1]}'} "
                f"(expected {' > '.join(want)})"
            )
    for key, limit, label, unit in (
        ("landing_miss_m", bounds.max_truth_miss_m, "truth miss", "m"),
        ("fsw_miss_m", bounds.max_fsw_miss_m, "fsw-estimated miss (first LANDED packet)", "m"),
        ("touchdown_vertical_mps", bounds.max_touchdown_vertical_mps, "touchdown vertical speed", "m/s"),
        ("touchdown_lateral_mps", bounds.max_touchdown_lateral_mps, "touchdown lateral speed", "m/s"),
    ):
        if limit is None:
            continue
        value = metrics.get(key)
        if value is None:
            failures.append(f"bounds: no {label}")
        elif not (isinstance(value, (int, float)) and math.isfinite(value) and value <= limit):
            failures.append(f"bounds: {label} {value:.3f} {unit} > {limit:g} {unit}")
    return failures


# A median bound applies to a campaign of at least this many runs (CI's smallest
# campaign flies 4 seeds): the median of one or two seeds is a worst case, which the
# per-run bounds already cover.
MEDIAN_MIN_RUNS = 4
MEDIAN_BOUNDS = (
    ("max_median_truth_miss_m", "landing_miss_m", "truth miss"),
    ("max_median_fsw_miss_m", "fsw_miss_m", "fsw-estimated miss"),
)


def campaign_failures(bounds: dict[str, Bounds] | None, runs: Sequence[dict[str, Any]]) -> tuple[list[str], list[str]]:
    """(failures, notes) of the campaign-level median bounds over every run of one scenario.

    A run without the value (it did not land, or sent no LANDED packet) is left out of
    the median; it fails on its own. No value at all fails the bound.
    """
    if bounds is None or not runs:
        return [], []
    names = {r["metrics"].get("scenario") for r in runs} - {None}
    if len(names) != 1:
        return [], []  # nothing flew (each run fails), or the scenario check failed the runs
    b = bounds.get(next(iter(names)))
    gated = [(k, m, label) for k, m, label in MEDIAN_BOUNDS if b is not None and getattr(b, k) is not None]
    if not gated:
        return [], []
    if len(runs) < MEDIAN_MIN_RUNS:
        return [], [f"median bounds not checked: {len(runs)} run(s), fewer than {MEDIAN_MIN_RUNS}"]
    failures, notes = [], []
    for key, metric, label in gated:
        limit = getattr(b, key)
        values = [r["metrics"][metric] for r in runs
                  if isinstance(r["metrics"].get(metric), (int, float)) and math.isfinite(r["metrics"][metric])]
        if not values:
            failures.append(f"median bound: no {label} in any run")
            continue
        med = statistics.median(values)
        text = f"median {label} {med:.3f} m over {len(values)} runs"
        if med > limit:
            failures.append(f"median bound: {text} > {limit:g} m")
        else:
            notes.append(f"{text} <= {limit:g} m")
    return failures, notes


def evaluate(
    spec: RunSpec,
    sim_rc: int | None,
    fsw_rc: int | None,
    summary: dict[str, Any] | None,
    fsw: dict[str, Any] | None,
    criteria: Criteria,
    sim_log_tail: str = "",
    fsw_log_tail: str = "",
    truth: dict[str, Any] | None = None,
    events: list[dict[str, Any]] | None = None,
    fsw_landed: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Score one run. Pure function of the collected outputs (unit tested).

    sim_rc is None when hs-sim hit the wall-clock limit; fsw_rc is None when hs-fsw
    had not exited by then. The log tails (last output line) go into the failure
    text of a process that exited non-zero, so the report says why (for example
    a port already in use). events is fsw's TelemetryEvent stream (None: not
    collected), gated when the scenario's bounds forbid modes or faults. fsw_landed is
    fsw's first LANDED telemetry state with its base-centre estimate (`base_m`), or None.
    """
    failures: list[str] = []
    if sim_rc is None:
        failures.append("hs-sim timed out")
    elif sim_rc != 0:
        failures.append(f"hs-sim exit {sim_rc}" + (f" ({sim_log_tail})" if sim_log_tail else ""))
    if fsw_rc is None:
        failures.append("hs-fsw still running after hs-sim ended")
    elif fsw_rc == FSW_EXIT_LOCKSTEP_TIMEOUT:
        # LOCKSTEP_LOST: hs-sim was silent for 2 s. In afap pacing only a stalled host does
        # that (docs/icd.md section 6.3); a tool error, never a flight outcome.
        failures.append(f"host stall: hs-fsw lost lockstep (exit {fsw_rc})")
    elif fsw_rc != 0:
        failures.append(f"hs-fsw exit {fsw_rc}" + (f" ({fsw_log_tail})" if fsw_log_tail else ""))
    if summary is None:
        failures.append("no summary.json")
    elif (summary.get("end") or {}).get("kind") == "host_stall":
        # afap pacing: the host stalled (or fsw died) past the retransmissions;
        # a tool error, never a flight outcome (docs/icd.md section 6.3).
        end = summary["end"]
        failures.append(
            f"host stall: no answer to SensorFrame({end.get('tick')}) in {end.get('waited_ms')} ms"
        )
    if fsw is None:
        failures.append("no execution-time statistics in hs-fsw output")

    metrics: dict[str, Any] = {}
    if summary is not None:
        verdict = summary.get("pass", {})
        failed_flags = [
            flag
            for flag in (
                "vehicle_intact",
                "touchdown_ok",
                "landing_position_ok",
                "hover_ok",
                "precision_landing_ok",
            )
            if verdict.get(flag) is not True
        ]
        if verdict.get("pass") is not True and not failed_flags:
            failed_flags.append("pass")
        failures.extend(f"sim verdict: {flag} false" for flag in failed_flags)
        flight = summary.get("flight", {})
        settled = flight.get("hover_error_settled") or {}
        whole = flight.get("hover_error_all") or {}
        td = summary.get("touchdown") or {}
        # Speeds and tilt: the largest of each over every touchdown, `touchdown_envelope`
        # (per-field maxima, possibly of different contacts: a hop must not hide a harder first
        # contact); the position is the latest touchdown's, where the vehicle came to rest.
        worst = touchdown_envelope(summary)
        if worst is None:
            failures.append(
                "summary.json has a touchdown but no touchdowns/touchdown_envelope "
                "(an hs-sim older than this tool): every contact cannot be judged"
            )
            worst = {}
        landing = summary.get("landing") or {}
        bias = gnss_bias(summary)
        metrics.update(
            {
                "scenario": summary.get("scenario"),
                # Touched down intact within the vehicle.toml limits and the landing
                # zone of the target pad; precision_ok adds the [pass.landing] score.
                "landed_on_target": all(
                    verdict.get(k) is True for k in ("vehicle_intact", "touchdown_ok", "landing_position_ok")
                ),
                "precision_ok": verdict.get("precision_landing_ok") is True,
                "end": (summary.get("end") or {}).get("kind"),
                "sim_time_s": summary.get("sim_time_s"),
                "wall_time_s": summary.get("wall_time_s"),
                "max_altitude_m": flight.get("max_altitude_m"),
                "hover_time_s": summary.get("hover_time_s"),
                "hover_error_settled_max_m": settled.get("max_abs_m"),
                "hover_error_settled_rms_m": settled.get("rms_m"),
                "hover_error_all_max_m": whole.get("max_abs_m"),
                "hover_max_horizontal_drift_m": flight.get("hover_max_horizontal_drift_m"),
                "touchdown_vertical_mps": worst.get("vertical_speed_mps"),
                "touchdown_lateral_mps": worst.get("lateral_speed_mps"),
                "touchdown_tilt_deg": _deg(worst.get("tilt_rad")),
                "touchdown_position_error_m": td.get("position_error_m"),
                "touchdown_count": summary.get("touchdown_count"),
                "controller": summary.get("controller"),
                "target_pad_id": landing.get("target_pad_id"),
                "target_pad_name": landing.get("target_pad_name"),
                "landing_miss_m": landing.get("miss_distance_m"),
                "fsw_miss_m": fsw_miss(summary, None if fsw_landed is None else fsw_landed["base_m"]),
                "fsw_landed_base_m": None if fsw_landed is None else fsw_landed["base_m"],
                "fsw_landed_met_s": None if fsw_landed is None else fsw_landed["met_s"],
                "gnss_bias_horizontal_m": None if bias is None else hypot2(bias[0], bias[1]),
                "touchdown_position_m": landing.get("touchdown_position_m"),
                "landing_scored": landing.get("scored"),
                "landing_score_ok": landing.get("ok"),
                "propellant_used_kg": summary.get("propellant_used_kg"),
                "clamped_commands": (summary.get("clamped_throttle_commands") or 0)
                + (summary.get("clamped_gimbal_commands") or 0),
                "retransmissions": (summary.get("link") or {}).get("retransmissions"),
                "max_round_trip_us": (summary.get("link") or {}).get("max_round_trip_us"),
            }
        )
    if truth:
        metrics.update(truth)
    if fsw is not None:
        metrics.update({k: v for k, v in fsw.items() if k != "exit_code"})
        if criteria.max_overruns is not None and fsw["overruns"] > criteria.max_overruns:
            failures.append(f"{fsw['overruns']} fsw overruns (limit {criteria.max_overruns})")
    if criteria.bounds is not None and summary is not None:
        name = summary.get("scenario")
        bounds = criteria.bounds.get(name) if isinstance(name, str) else None
        if bounds is None:
            failures.append(f"bounds: none for scenario {name!r}")
        else:
            failures.extend(check_bounds(bounds, metrics))
            if bounds.needs_events:
                if events is None:
                    failures.append("fsw events: not collected")
                else:
                    failures.extend(event_failures(events, fsw, bounds.forbidden_modes or (), bool(bounds.forbid_faults),
                                                   bounds.allowed_faults or ()))
    if events is not None:
        metrics["fsw_events"] = len(events)
        metrics["fsw_faults_raised"] = sorted({e["fault"] for e in events if e["kind"] == "FAULT_RAISED"})

    return {
        "name": spec.name,
        "seed": spec.seed,
        "sim_args": list(spec.sim_args),
        "fsw_args": list(spec.fsw_args),
        "sim_exit": sim_rc,
        "fsw_exit": fsw_rc,
        "pass": not failures,
        "failures": failures,
        "metrics": metrics,
    }


def _deg(rad: float | None) -> float | None:
    return None if rad is None else rad * 57.29577951308232


# Aggregated metrics: (key, label, unit, format). Order is the report order.
AGGREGATES: tuple[tuple[str, str, str, str], ...] = (
    ("hover_error_settled_max_m", "Hover altitude error, settled, max", "m", "{:.3f}"),
    ("hover_error_settled_rms_m", "Hover altitude error, settled, RMS", "m", "{:.3f}"),
    ("hover_error_all_max_m", "Hover altitude error, whole HOVER, max", "m", "{:.3f}"),
    ("hover_time_s", "Time in HOVER", "s", "{:.2f}"),
    ("max_altitude_m", "Apex altitude", "m", "{:.3f}"),
    ("touchdown_vertical_mps", "Touchdown vertical speed", "m/s", "{:.3f}"),
    ("touchdown_lateral_mps", "Touchdown lateral speed", "m/s", "{:.3f}"),
    ("touchdown_tilt_deg", "Touchdown tilt", "deg", "{:.2f}"),
    ("touchdown_position_error_m", "Touchdown distance from pad", "m", "{:.3f}"),
    ("landing_miss_m", "Miss distance from the target pad center (truth miss)", "m", "{:.3f}"),
    ("fsw_miss_m", "fsw-estimated miss, |fsw's base estimate at LANDED - pad|", "m", "{:.3f}"),
    ("gnss_bias_horizontal_m", "GNSS horizontal bias (dispersion draw)", "m", "{:.3f}"),
    ("propellant_used_kg", "Propellant used", "kg", "{:.1f}"),
    ("propellant_land_at_to_touchdown_kg", "Propellant, LAND_AT to touchdown", "kg", "{:.1f}"),
    ("land_at_to_touchdown_s", "LAND_AT to touchdown", "s", "{:.2f}"),
    ("exec_mean_us", "fsw cycle time, mean", "µs", "{:.1f}"),
    ("exec_p50_us", "fsw cycle time, p50 (bin upper bound)", "µs", "{:.0f}"),
    ("exec_p99_us", "fsw cycle time, p99 (bin upper bound)", "µs", "{:.0f}"),
    ("exec_p999_us", "fsw cycle time, p99.9 (bin upper bound)", "µs", "{:.0f}"),
    ("exec_max_us", "fsw cycle time, max", "µs", "{:.0f}"),
    ("overruns", "fsw overruns (10 ms budget)", "", "{:.0f}"),
    ("retransmissions", "Lockstep retransmissions", "", "{:.0f}"),
    ("sim_time_s", "Simulated flight time", "s", "{:.2f}"),
    ("wall_time_s", "Wall time per run", "s", "{:.2f}"),
)


def aggregate(results: Sequence[dict[str, Any]]) -> dict[str, Any]:
    """min / median / max of every numeric metric over the runs that produced it."""
    stats: dict[str, Any] = {}
    for key, _label, _unit, _fmt in AGGREGATES:
        values = [r["metrics"][key] for r in results if r["metrics"].get(key) is not None]
        if values:
            stats[key] = {
                "n": len(values),
                "min": min(values),
                "median": statistics.median(values),
                "max": max(values),
            }
    passed = sum(1 for r in results if r["pass"])
    return {"runs": len(results), "passed": passed, "failed": len(results) - passed, "stats": stats}


def render_markdown(report: dict[str, Any]) -> str:
    agg = report["aggregate"]
    precision = any(r["metrics"].get("target_pad_id") is not None and r["metrics"].get("landing_scored")
                    for r in report["runs"])
    bounds_file = report["config"].get("bounds")
    camp = report.get("campaign") or {}
    lines = [
        "# SIL report" if precision else "# SIL hover report",
        "",
        f"**{agg['passed']} of {agg['runs']} runs passed.** "
        f"Scenario `{report['config']['scenario']}`, sequence `{report['config']['sequence']}`, "
        f"pacing afap, {report['config']['jobs']} parallel run(s), "
        f"campaign wall time {report['wall_time_s']:.1f} s.",
        "",
        *(
            ["**Interrupted** (SIGINT or SIGTERM): runs marked `interrupted` or `not run` were not scored.", ""]
            if report.get("interrupted")
            else []
        ),
        *([f"Regression bounds from `{bounds_file}` (docs/sil.md).", ""] if bounds_file else []),
        *[f"**Campaign FAIL**: {t}." for t in camp.get("failures", [])],
        *[f"Campaign: {t}." for t in camp.get("notes", [])],
        *([""] if camp.get("failures") or camp.get("notes") else []),
        (
            "| Seed | Result | Pad | Truth / fsw-estimated miss | Touchdown vertical / lateral | "
            "Propellant LAND_AT → touchdown | fsw p50 / p99 / p99.9 / max | Overruns |"
            if precision
            else "| Seed | Result | Hover err settled max / RMS | Touchdown vertical / lateral | "
            "Off pad | Propellant | fsw p50 / p99 / p99.9 / max | Overruns |"
        ),
        "|---|---|---|---|---|---|---|---|",
    ]
    for r in report["runs"]:
        m = r["metrics"]
        ex = (" / ".join(_one(m, k, "{:.0f}", "") for k in ("exec_p50_us", "exec_p99_us", "exec_p999_us"))
              + " / " + _one(m, "exec_max_us", "{:.0f}", "µs"))
        res = "PASS" if r["pass"] else "**FAIL**: " + "; ".join(r["failures"])
        td = _pair(m, "touchdown_vertical_mps", "touchdown_lateral_mps", "{:.2f}", "m/s")
        ov = _one(m, "overruns", "{:.0f}", "")
        if precision:
            cells = (r["seed"], res, m.get("target_pad_name") or "n/a",
                     _pair(m, "landing_miss_m", "fsw_miss_m", "{:.2f}", "m"), td,
                     _one(m, "propellant_land_at_to_touchdown_kg", "{:.1f}", "kg"), ex, ov)
        else:
            cells = (r["seed"], res, _pair(m, "hover_error_settled_max_m", "hover_error_settled_rms_m", "{:.3f}", "m"),
                     td, _one(m, "touchdown_position_error_m", "{:.2f}", "m"),
                     _one(m, "propellant_used_kg", "{:.1f}", "kg"), ex, ov)
        lines.append("| " + " | ".join(str(c) for c in cells) + " |")
    lines += ["", "## Over all runs", "", "| Metric | min | median | max |", "|---|---|---|---|"]
    for key, label, unit, fmt in AGGREGATES:
        s = agg["stats"].get(key)
        if s is None:
            continue
        u = f" {unit}" if unit else ""
        lines.append(f"| {label} | {fmt.format(s['min'])}{u} | {fmt.format(s['median'])}{u} | {fmt.format(s['max'])}{u} |")
    lines += [
        "",
        "Pass criteria: both processes exit 0 and the simulator's verdict passes "
        "(vehicle intact, touchdown within the `vehicle.toml` limits, landing within the "
        "scenario's distance of the target pad, HOVER held for the commanded time within the "
        "scenario's altitude error, and the precision-landing score when the scenario has "
        "`[pass.landing]`)"
        + (
            f", and at most {report['config']['max_overruns']} fsw overruns."
            if report["config"]["max_overruns"] is not None
            else ". fsw overruns are reported, not scored: in afap SIL they measure the host."
        )
        + (
            f" Each run is also held to its scenario's regression bounds in `{bounds_file}`,"
            f" and a campaign of at least {MEDIAN_MIN_RUNS} runs to its median bounds."
            if bounds_file
            else ""
        ),
        "fsw cycle-time percentiles are upper bounds of 1 µs histogram bins, measured by "
        "hs-fsw from SensorFrame receipt to ActuatorCommand sent.",
        "",
    ]
    return "\n".join(lines)


def _one(m: dict[str, Any], key: str, fmt: str, unit: str) -> str:
    v = m.get(key)
    if v is None:
        return "n/a"
    return fmt.format(v) + (f" {unit}" if unit else "")


def _pair(m: dict[str, Any], a: str, b: str, fmt: str, unit: str) -> str:
    va, vb = m.get(a), m.get(b)
    if va is None or vb is None:
        return "n/a"
    return f"{fmt.format(va)} / {fmt.format(vb)} {unit}"


def _last_line(path: Path) -> str:
    """Last non-empty line of a log file, shortened for the report."""
    try:
        lines = [ln.strip() for ln in path.read_text(encoding="utf-8", errors="replace").splitlines() if ln.strip()]
    except OSError:
        return ""
    return lines[-1][:200] if lines else ""


class ProcessGroups:
    """Child processes of a campaign, each the leader of its own process group.

    Every hs-fsw and hs-sim starts in a new session, so stopping it signals the
    whole group: a wrapper (shell script, taskset, valgrind, a redundant-fsw
    launcher) cannot leave the real process behind. Because the children are not
    in the terminal's process group, a Ctrl-C reaches only the runner, which then
    stops them through this registry.
    """

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._live: set[subprocess.Popen[bytes]] = set()
        self.stopping = threading.Event()

    def start(self, cmd: Sequence[str], log: Any) -> subprocess.Popen[bytes]:
        with self._lock:
            if self.stopping.is_set():
                raise Interrupted()
            proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            self._live.add(proc)
            return proc

    def stop(self, proc: subprocess.Popen[bytes], grace_s: float = 3.0) -> None:
        """SIGINT to the group, SIGKILL after grace_s; also kills leftover group members.

        Returns once the whole group is gone (or after GROUP_EXIT_TIMEOUT_S), so
        an orphan cannot hold the UDP ports of the next run.
        """
        if proc.poll() is None:
            _signal_group(proc, signal.SIGINT)
            try:
                proc.wait(timeout=grace_s)
            except subprocess.TimeoutExpired:
                _signal_group(proc, signal.SIGKILL)
                proc.wait()
        # The leader may be gone while children it spawned still run.
        _signal_group(proc, signal.SIGKILL)
        # SIGKILL takes effect asynchronously: wait until the group is empty.
        if not _wait_group_gone(proc.pid, GROUP_EXIT_TIMEOUT_S):
            print(f"hs_sil: process group {proc.pid} still alive {GROUP_EXIT_TIMEOUT_S:g} s after SIGKILL",
                  file=sys.stderr)
        with self._lock:
            self._live.discard(proc)

    def stop_all(self) -> None:
        self.stopping.set()
        with self._lock:
            live = list(self._live)
        for proc in live:
            self.stop(proc, grace_s=1.0)


class Interrupted(Exception):
    """The campaign is stopping; do not start or continue a run."""


def _signal_group(proc: subprocess.Popen[bytes], sig: int) -> None:
    try:
        os.killpg(proc.pid, sig)
    except (ProcessLookupError, PermissionError):
        pass


GROUP_EXIT_TIMEOUT_S = 10.0


def _group_alive(pgid: int) -> bool:
    """True while a process of the group still runs; zombies do not count."""
    proc_dir = Path("/proc")
    if not proc_dir.is_dir():
        try:
            os.killpg(pgid, 0)
        except (ProcessLookupError, PermissionError):
            return False
        return True
    for entry in proc_dir.iterdir():
        if not entry.name.isdigit():
            continue
        try:
            stat = (entry / "stat").read_text()
        except OSError:
            continue  # exited meanwhile
        # pid (comm) state ppid pgrp ...; comm may contain spaces and parentheses.
        fields = stat[stat.rfind(")") + 2:].split()
        if len(fields) > 2 and int(fields[2]) == pgid and fields[0] not in ("Z", "X"):
            return True
    return False


def _wait_group_gone(pgid: int, timeout_s: float) -> bool:
    """Wait until no process of the group runs; False on timeout."""
    deadline = time.monotonic() + timeout_s
    while _group_alive(pgid):
        if time.monotonic() >= deadline:
            return False
        time.sleep(0.01)
    return True


def _wait(proc: subprocess.Popen[bytes], timeout_s: float, stopping: threading.Event) -> int | None:
    """Exit code, or None on timeout. Raises Interrupted if the campaign stops."""
    deadline = time.monotonic() + timeout_s
    while True:
        rc = proc.poll()
        if rc is not None:
            return rc
        if stopping.is_set():
            raise Interrupted()
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            return None
        try:
            return proc.wait(timeout=min(0.05, remaining))
        except subprocess.TimeoutExpired:
            continue


def fly(
    spec: RunSpec,
    tools: Tools,
    port_base: int,
    run_dir: Path,
    timeout_s: float,
    criteria: Criteria,
    procs: ProcessGroups | None = None,
) -> dict[str, Any]:
    """Run one hs-fsw + hs-sim pair and score it. Raises Interrupted if stopped."""
    procs = procs or ProcessGroups()
    run_dir.mkdir(parents=True, exist_ok=True)
    sim_out = run_dir / "sim"
    summary_path = sim_out / "summary.json"
    # Outputs of an earlier campaign in the same directory must not be scored or
    # cross-checked if this run crashes before writing its own.
    shutil.rmtree(sim_out, ignore_errors=True)
    (run_dir / EVENT_LOG).unlink(missing_ok=True)
    (run_dir / LANDED_STATE).unlink(missing_ok=True)
    (run_dir / RELAY_RESULT).unlink(missing_ok=True)
    # Without a relay both processes share the port base. With one, fsw sends telemetry to
    # the relay (its own base + 100), which passes it on to this listener (hs-sim's base +
    # 100, a port no process of the run binds).
    fsw_base = port_base + (RELAY_FSW_PORT_OFFSET if spec.relay else 0)
    listener = EventListener(port_base + GROUND_PORT_OFFSET)
    fsw_cmd = [
        str(tools.fsw),
        "--vehicle", str(tools.vehicle),
        "--config", str(tools.fsw_config),
        "--sequence", str(spec.sequence or tools.sequence),
        "--port-base", str(fsw_base),
        *spec.fsw_args,
    ]
    relay_cmd = None if not spec.relay else [
        *spec.relay,
        "--sim-port-base", str(port_base),
        "--fsw-port-base", str(fsw_base),
        "--out", str(run_dir / RELAY_RESULT),
        "--telemetry-forward", str(port_base + GROUND_PORT_OFFSET),
    ]
    sim_cmd = [
        str(tools.sim),
        "--scenario", str(spec.scenario or tools.scenario),
        "--vehicle", str(tools.vehicle),
        "--seed", str(spec.seed),
        "--pacing", "afap",
        "--port-base", str(port_base),
        "--out-dir", str(sim_out),
        "--no-truth-udp",
        *(["--record-sensors", str(sim_out / SENSOR_LOG)] if tools.record_sensors else []),
        *spec.sim_args,
    ]
    (run_dir / "commands.txt").write_text(
        "".join(shlex.join(c) + "\n" for c in (fsw_cmd, relay_cmd, sim_cmd) if c), encoding="utf-8")
    relay_rc: int | None = None
    with open(run_dir / "fsw.log", "wb") as fsw_log, open(run_dir / "sim.log", "wb") as sim_log, \
            open(run_dir / "relay.log" if relay_cmd else os.devnull, "wb") as relay_log:
        sim_proc: subprocess.Popen[bytes] | None = None
        fsw_proc: subprocess.Popen[bytes] | None = None
        relay_proc: subprocess.Popen[bytes] | None = None
        try:
            fsw_proc = procs.start(fsw_cmd, fsw_log)
            if relay_cmd:
                relay_proc = procs.start(relay_cmd, relay_log)
                time.sleep(RELAY_START_S)  # bound before hs-sim says hello
            sim_proc = procs.start(sim_cmd, sim_log)
            sim_rc = _wait(sim_proc, timeout_s, procs.stopping)
            # fsw exits after the shutdown handshake (ICD 6.4); give it a moment.
            fsw_rc = _wait(fsw_proc, 10.0 if sim_rc is not None else 0.1, procs.stopping)
            if relay_proc is not None:
                # The relay ends 0.5 s after fsw's shutdown acknowledgement, or after 20 s of quiet.
                relay_rc = _wait(relay_proc, 25.0 if sim_rc is not None else 0.1, procs.stopping)
            # A stop can end the pair before _wait sees it (hs-sim exits 0 on SIGINT).
            if procs.stopping.is_set():
                raise Interrupted()
        finally:
            for proc in (sim_proc, fsw_proc, relay_proc):
                if proc is not None:
                    procs.stop(proc)
            events = listener.close()
    write_events(run_dir / EVENT_LOG, events)
    fsw_landed = None
    if listener.first_landed is not None:
        fsw_landed = dict(listener.first_landed,
                          base_m=fsw_landed_base(listener.first_landed, vehicle_com_height(tools.vehicle)))
        (run_dir / LANDED_STATE).write_text(json.dumps(fsw_landed, indent=2) + "\n", encoding="utf-8")
    summary = json.loads(summary_path.read_text(encoding="utf-8")) if summary_path.exists() else None
    fsw = parse_fsw_output((run_dir / "fsw.log").read_text(encoding="utf-8", errors="replace"))
    truth = None
    if summary is not None:
        truth = truth_metrics(sim_out / "truth.csv", (summary.get("touchdown") or {}).get("tick"))
    result = evaluate(
        spec, sim_rc, fsw_rc, summary, fsw, criteria,
        sim_log_tail=_last_line(run_dir / "sim.log") if sim_rc not in (0, None) else "",
        fsw_log_tail=_last_line(run_dir / "fsw.log") if fsw_rc not in (0, None) else "",
        truth=truth,
        events=events,
        fsw_landed=fsw_landed,
    )
    if relay_cmd:
        relay_path = run_dir / RELAY_RESULT
        try:
            result["relay"] = json.loads(relay_path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            result["relay"] = None
        if relay_rc != 0 or result["relay"] is None:
            tail = _last_line(run_dir / "relay.log")
            text = "fault relay " + ("timed out" if relay_rc is None else f"exit {relay_rc}")
            if result["relay"] is None:
                text += f", no {RELAY_RESULT}"
            result["failures"].append(text + (f" ({tail})" if tail else ""))
            result["pass"] = False
    result["port_base"] = port_base
    result["dir"] = str(run_dir)
    return result


RELAY_START_S = 0.3  # the relay binds its ports this long before hs-sim starts


def unscored(spec: RunSpec, reason: str) -> dict[str, Any]:
    """Result of a run that did not produce outputs to score (interrupted, not run, runner error)."""
    return {
        "name": spec.name,
        "seed": spec.seed,
        "sim_args": list(spec.sim_args),
        "fsw_args": list(spec.fsw_args),
        "sim_exit": None,
        "fsw_exit": None,
        "pass": False,
        "failures": [reason],
        "metrics": {},
    }


def run_campaign(
    specs: Sequence[RunSpec],
    tools: Tools,
    out: Path,
    jobs: int,
    port_base: int,
    timeout_s: float,
    criteria: Criteria,
    log: Any = sys.stderr,
    procs: ProcessGroups | None = None,
    slot_stride: int = PORT_SLOT_STRIDE,
    on_result: Any = None,
) -> dict[str, Any]:
    """Fly every spec, at most `jobs` at a time.

    on_result(result) is called on the main thread as each run finishes (not for runs
    the stop left unscored), so a caller can save results as they come.

    Stops early when procs.stopping is set (run_campaign_interruptible sets it on
    SIGINT/SIGTERM): no new run starts, running pairs are stopped, and the report
    marks those runs "interrupted" and the rest "not run (interrupted)". An
    exception inside one run becomes a failed run ("runner error: ...").
    """
    procs = procs or ProcessGroups()
    if any(s.relay for s in specs) and slot_stride < RELAY_FSW_PORT_OFFSET + PORT_SLOT_STRIDE:
        raise ValueError(f"runs with a relay need a slot stride of at least {RELAY_FSW_PORT_OFFSET + PORT_SLOT_STRIDE}")
    slots: queue.Queue[int] = queue.Queue()
    for i in range(jobs):
        slots.put(port_base + i * slot_stride)

    def task(spec: RunSpec) -> dict[str, Any]:
        if procs.stopping.is_set():
            return unscored(spec, "not run (interrupted)")
        base = slots.get()
        try:
            return fly(spec, tools, base, out / spec.name, timeout_s, criteria, procs)
        except Interrupted:
            return unscored(spec, "interrupted")
        except Exception as e:  # noqa: BLE001 - one broken run must not lose the campaign report
            return unscored(spec, f"runner error: {e!r}")
        finally:
            slots.put(base)

    start = time.monotonic()
    results: dict[str, dict[str, Any]] = {}
    pool = concurrent.futures.ThreadPoolExecutor(max_workers=jobs)
    try:
        pending = {pool.submit(task, s) for s in specs}
        while pending:
            done, pending = concurrent.futures.wait(
                pending, timeout=0.1, return_when=concurrent.futures.FIRST_COMPLETED
            )
            for fut in done:
                r = fut.result()
                results[r["name"]] = r
                if on_result is not None and not _unscored_by_stop(r):
                    on_result(r)
                status = "PASS" if r["pass"] else "FAIL (" + "; ".join(r["failures"]) + ")"
                print(f"hs-sil: {r['name']}: {status}", file=log, flush=True)
            if procs.stopping.is_set():
                procs.stop_all()
    except BaseException:
        procs.stopping.set()  # e.g. KeyboardInterrupt without run_campaign_interruptible
        raise
    finally:
        if procs.stopping.is_set():
            procs.stop_all()
        pool.shutdown(wait=True, cancel_futures=True)
    interrupted = procs.stopping.is_set()
    ordered = [results.get(s.name) or unscored(s, "not run (interrupted)") for s in specs]
    c_failures, c_notes = ([], []) if interrupted else campaign_failures(criteria.bounds, ordered)
    for text in c_failures:
        print(f"hs-sil: campaign: FAIL ({text})", file=log, flush=True)
    return {
        "schema": "hoverslam.sil-report/1",
        "config": {
            "fsw": str(tools.fsw),
            "sim": str(tools.sim),
            "scenario": str(tools.scenario),
            "sequence": str(tools.sequence),
            "vehicle": str(tools.vehicle),
            "fsw_config": str(tools.fsw_config),
            "seeds": [s.seed for s in specs],
            "jobs": jobs,
            "timeout_s": timeout_s,
            "max_overruns": criteria.max_overruns,
            "bounds": None if criteria.bounds is None else str(criteria.bounds_file or ""),
            "bounds_table": None if criteria.bounds is None else {
                k: dataclasses.asdict(v) for k, v in criteria.bounds.items()
            },
            "command": criteria.command,
        },
        "host": {"platform": sys.platform, "cpus": os.cpu_count()},
        "interrupted": interrupted,
        "wall_time_s": time.monotonic() - start,
        "aggregate": aggregate(ordered),
        "campaign": {"failures": c_failures, "notes": c_notes},
        "runs": ordered,
    }


def _unscored_by_stop(result: dict[str, Any]) -> bool:
    return result["failures"] in (["interrupted"], ["not run (interrupted)"]) and not result["metrics"]


def run_campaign_interruptible(*args: Any, **kwargs: Any) -> dict[str, Any]:
    """run_campaign with SIGINT and SIGTERM turned into a clean stop (main thread only)."""
    procs = ProcessGroups()

    def on_signal(signum: int, _frame: Any) -> None:
        if not procs.stopping.is_set():
            print(f"hs-sil: {signal.Signals(signum).name}: stopping the campaign", file=sys.stderr, flush=True)
        procs.stopping.set()

    previous = {sig: signal.signal(sig, on_signal) for sig in (signal.SIGINT, signal.SIGTERM)}
    try:
        return run_campaign(*args, procs=procs, **kwargs)
    finally:
        for sig, handler in previous.items():
            signal.signal(sig, handler)


def _remove_stale_runs(out: Path, specs: Sequence[RunSpec]) -> None:
    """Delete seed-* directories of an earlier campaign that this one will not write."""
    keep = {s.name for s in specs}
    for d in sorted(out.glob("seed-*")):
        if d.is_dir() and d.name not in keep and (d / "commands.txt").is_file():
            shutil.rmtree(d)
            print(f"hs-sil: removed stale {d}", file=sys.stderr)


def _build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("--fsw", required=True, type=Path, help="hs-fsw executable")
    p.add_argument("--sim", required=True, type=Path, help="hs-sim executable")
    p.add_argument("--seeds", default="1", help="seed list, e.g. 1-10 or 1,7,42 (default: 1)")
    p.add_argument("--scenario", type=Path, default=Path("sim/scenarios/hover.toml"))
    p.add_argument("--sequence", type=Path, default=Path("config/sequences/hover_demo.toml"))
    p.add_argument("--vehicle", type=Path, default=Path("config/vehicle.toml"))
    p.add_argument("--fsw-config", type=Path, default=Path("fsw/config/fsw.toml"))
    p.add_argument("--out", type=Path, default=Path("out/sil"), help="output directory (default: out/sil)")
    p.add_argument("--jobs", type=int, default=1, help="parallel runs, each on its own port slot (default: 1)")
    p.add_argument("--port-base", type=int, default=41000, help="port base of slot 0 (default: 41000)")
    p.add_argument("--timeout", type=float, default=120.0, help="wall-clock limit per run [s] (default: 120)")
    p.add_argument("--max-overruns", type=int, default=None, help="fail a run with more fsw overruns than this")
    p.add_argument(
        "--bounds",
        type=Path,
        default=None,
        help="regression bounds per scenario name, e.g. tools/sil/precision_bounds.toml (docs/sil.md)",
    )
    p.add_argument("--sim-arg", action="append", default=[], help="extra hs-sim argument (repeatable)")
    p.add_argument("--fsw-arg", action="append", default=[], help="extra hs-fsw argument (repeatable)")
    p.add_argument(
        "--record-sensors",
        action="store_true",
        help=f"record each run's SensorFrames to <run>/sim/{SENSOR_LOG} (tools/nav/check_flight.py)",
    )
    return p


def main(argv: Iterable[str] | None = None) -> int:
    argv_list = sys.argv[1:] if argv is None else list(argv)
    args = _build_parser().parse_args(argv_list)
    try:
        seeds = parse_seeds(args.seeds)
    except ValueError as e:
        print(f"hs-sil: bad --seeds: {e}", file=sys.stderr)
        return EXIT_USAGE
    if args.jobs < 1:
        print("hs-sil: --jobs must be >= 1", file=sys.stderr)
        return EXIT_USAGE
    if args.port_base < 1024 or args.port_base + args.jobs * PORT_SLOT_STRIDE > 65535:
        print("hs-sil: port slots out of range", file=sys.stderr)
        return EXIT_USAGE
    for path in (args.fsw, args.sim, args.scenario, args.sequence, args.vehicle, args.fsw_config):
        if not path.is_file():
            print(f"hs-sil: not found: {path}", file=sys.stderr)
            return EXIT_USAGE
    for path in (args.fsw, args.sim):
        if not os.access(path, os.X_OK):
            print(f"hs-sil: not executable: {path}", file=sys.stderr)
            return EXIT_USAGE
    tools = Tools(
        fsw=args.fsw.resolve(),
        sim=args.sim.resolve(),
        scenario=args.scenario,
        sequence=args.sequence,
        vehicle=args.vehicle,
        fsw_config=args.fsw_config,
        record_sensors=args.record_sensors,
    )
    bounds = None
    if args.bounds is not None:
        try:
            bounds = load_bounds(args.bounds)
        except (OSError, ValueError, TypeError, ImportError) as e:
            print(f"hs-sil: bad --bounds {args.bounds}: {e}", file=sys.stderr)
            return EXIT_USAGE
        name = scenario_name(args.scenario)
        if name not in bounds:
            print(f"hs-sil: {args.bounds} has no bounds for scenario {name!r}", file=sys.stderr)
            return EXIT_USAGE
    specs = [RunSpec(seed=s, sim_args=tuple(args.sim_arg), fsw_args=tuple(args.fsw_arg)) for s in seeds]
    args.out.mkdir(parents=True, exist_ok=True)
    _remove_stale_runs(args.out, specs)
    criteria = Criteria(
        args.max_overruns, bounds=bounds, bounds_file=args.bounds,
        command=os.environ.get("HS_SIL_COMMAND") or shlex.join(["tools/sil/hs_sil.py", *argv_list]),
    )
    report = run_campaign_interruptible(
        specs, tools, args.out, args.jobs, args.port_base, args.timeout, criteria
    )
    (args.out / "report.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    md = render_markdown(report)
    (args.out / "report.md").write_text(md, encoding="utf-8")
    print(md)
    agg = report["aggregate"]
    c_failures = report["campaign"]["failures"]
    print(f"hs-sil: {agg['passed']}/{agg['runs']} passed"
          + (f", campaign FAIL ({'; '.join(c_failures)})" if c_failures else "")
          + f"; report in {args.out}/report.md", file=sys.stderr)
    if report["interrupted"]:
        return EXIT_INTERRUPTED
    return EXIT_OK if agg["failed"] == 0 and not c_failures else EXIT_FAILED


if __name__ == "__main__":
    sys.exit(main())
