#!/usr/bin/env python3
"""The sensor logs of the section 10.1 reading rules (docs/nav.md section 10.3).

Every replay tool must refuse each log in tools/nav/testdata/conformance/refuse
(exit code 1, no output) and read each log in .../read; `crosscheck.py
--conformance` requires this of every implementation it runs, and compares the
outputs of the logs they read like any other. Each log holds eight frames of a
vehicle at rest on the launch pad. The refused logs break record 5, after five
good records, in one way each:

* bad-crc: the last CRC byte is flipped;
* bool-byte-2: imu_valid holds 2 (the CRC is recomputed);
* length-0: the record's length prefix is 0;
* length-1025: a complete 1025-byte record (the packet and zero padding);
* wrong-apid: the packet header names another APID (the CRC is recomputed).

The read log, truncated-tail, ends in the middle of its last record, as when
the recorder is stopped: a reader takes the seven complete frames. The headers
carry zero config hashes, so the replay tools warn that the logs were recorded
with another vehicle.toml and site.toml.

The files are committed, and test_replay_tools.py checks that they are what
this script writes. After a change to the SensorFrame layout, regenerate them:

    python3 tools/nav/conformance_logs.py --write
"""

from __future__ import annotations

import argparse
import struct
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import navfiles  # noqa: E402

DIRECTORY = HERE / "testdata" / "conformance"
FRAMES = 8
BROKEN = 5  # the record the refused logs break
PHYSICS_RATE_HZ = 1000
FSW_RATE_DIVIDER = 10
G0_MPS2 = 9.80665


def _frames() -> list[dict]:
    return [
        {
            "tick": 10 * (k + 1),
            "met_us": 10_000 * (k + 1),
            "imu_specific_force_mps2": [0.0, 0.0, G0_MPS2],
            "imu_angular_rate_radps": [0.0, 0.0, 0.0],
            "imu_valid": True,
        }
        for k in range(FRAMES)
    ]


def _with_crc(pkt: bytearray) -> bytes:
    pkt[-2:] = struct.pack(">H", navfiles.crc16_ccitt_false(bytes(pkt[:-2])))
    return bytes(pkt)


def _bool_offset(layout: navfiles.MessageLayout, field: str) -> int:
    """Byte offset of `field` in the packet."""
    fmt = ">"
    for name, t, n in layout.fields:
        if name == field:
            return navfiles.PRIMARY_HEADER + navfiles.SECONDARY_HEADER + struct.calcsize(fmt)
        fmt += f"{n}{navfiles._SCALARS[t]}"
    raise KeyError(field)


def conformance_logs() -> dict[str, tuple[str, bytes]]:
    """{name: (expected outcome "refuse" or "read", log bytes)}."""
    layout = navfiles.message_layout("SensorFrame")
    header = navfiles.SensorLogHeader(
        protocol_version=navfiles.protocol_version(),
        schema_hash=navfiles.schema_hash(),
        vehicle_hash=0,
        site_hash=0,
        physics_rate_hz=PHYSICS_RATE_HZ,
        fsw_rate_divider=FSW_RATE_DIVIDER,
    )
    packets = [navfiles.encode_packet(layout, navfiles.to_wire(f), seq) for seq, f in enumerate(_frames())]

    def log(records: list[bytes]) -> bytes:
        return header.encode() + b"".join(records)

    def record(pkt: bytes, length: int | None = None) -> bytes:
        return struct.pack(">H", len(pkt) if length is None else length) + pkt

    good = [record(p) for p in packets]

    def broken(rec: bytes) -> bytes:
        return log(good[:BROKEN] + [rec] + good[BROKEN + 1 :])

    pkt = packets[BROKEN]
    bad_crc = bytearray(pkt)
    bad_crc[-1] ^= 0x01
    bool_2 = bytearray(pkt)
    bool_2[_bool_offset(layout, "imu_valid")] = 2
    apid = bytearray(pkt)
    (word0,) = struct.unpack_from(">H", apid, 0)
    struct.pack_into(">H", apid, 0, word0 ^ 0x0001)
    return {
        "refuse/bad-crc": ("refuse", broken(record(bytes(bad_crc)))),
        "refuse/bool-byte-2": ("refuse", broken(record(_with_crc(bool_2)))),
        "refuse/length-0": ("refuse", broken(record(pkt, length=0))),
        "refuse/length-1025": ("refuse", broken(record(pkt + bytes(1025 - len(pkt))))),
        "refuse/wrong-apid": ("refuse", broken(record(_with_crc(apid)))),
        "read/truncated-tail": ("read", log(good)[: -(len(pkt) // 2)]),
    }


def committed() -> dict[str, tuple[str, Path]]:
    """{name: (expected outcome, path)} of the committed logs."""
    return {
        f"{d.name}/{p.stem}": (d.name, p)
        for d in (DIRECTORY / "refuse", DIRECTORY / "read")
        for p in sorted(d.glob("*.hssens"))
    }


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description="Write the section 10.1 conformance sensor logs.")
    p.add_argument("--write", action="store_true", help=f"write them under {DIRECTORY}")
    args = p.parse_args(argv)
    logs = conformance_logs()
    stale = [n for n, (_, data) in logs.items()
             if not (DIRECTORY / f"{n}.hssens").is_file() or (DIRECTORY / f"{n}.hssens").read_bytes() != data]
    extra = sorted(set(committed()) - set(logs))
    if not args.write:
        for n in stale:
            print(f"conformance_logs: {n}.hssens is missing or out of date", file=sys.stderr)
        for n in extra:
            print(f"conformance_logs: {n}.hssens is not one of the conformance logs", file=sys.stderr)
        return 1 if stale or extra else 0
    for n, (_, data) in logs.items():
        path = DIRECTORY / f"{n}.hssens"
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(data)
    for n in extra:
        (DIRECTORY / f"{n}.hssens").unlink()
    print(f"conformance_logs: wrote {len(logs)} logs under {DIRECTORY}", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
