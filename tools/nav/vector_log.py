#!/usr/bin/env python3
"""Writes the reference vector's sensor stream as a sensor replay log (docs/nav.md section 10.3).

interface/nav/reference_vector.json holds the SensorFrame inputs of the
section 11.1 scenario as JSON. This tool encodes them as SensorFrame packets
(the fields the filter does not read are zero) in a `.hssens` whose header
carries the vector's config hashes, so the replay tools run on exactly the
stream the vector pins down and the cross-check covers every path it
exercises: alignment, ZUPT, late and replaced measurements, rejections,
outages, GNSS resets and ignored frames.

    python3 tools/nav/vector_log.py out/nav-crosscheck/reference-vector.hssens
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import make_reference_vector as gen  # noqa: E402
import navfiles  # noqa: E402

VECTOR = navfiles.ROOT / "interface" / "nav" / "reference_vector.json"


def vector_sensor_log(vector: dict) -> bytes:
    """The sensor log of the vector's frames."""
    layout = navfiles.message_layout("SensorFrame")
    hashes = vector["config_hashes"]
    header = navfiles.SensorLogHeader(
        protocol_version=navfiles.protocol_version(),
        schema_hash=navfiles.schema_hash(),
        vehicle_hash=int(hashes["vehicle"], 16),
        site_hash=int(hashes["site"], 16),
        physics_rate_hz=gen.PHYSICS_HZ,
        fsw_rate_divider=gen.DIVIDER,
    )
    return navfiles.encode_sensor_log(
        header, (navfiles.encode_packet(layout, navfiles.to_wire(f), seq) for seq, f in enumerate(vector["frames"]))
    )


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description="Write the reference vector's SensorFrames as a .hssens.")
    p.add_argument("output", type=Path, help="sensor replay log (.hssens) to write")
    p.add_argument("--vector", type=Path, default=VECTOR, help="reference vector (default: the committed one)")
    args = p.parse_args(argv)
    try:
        vector = json.loads(args.vector.read_text(encoding="utf-8"))
        data = vector_sensor_log(vector)
        args.output.write_bytes(data)
    except (OSError, KeyError, ValueError) as e:
        print(f"vector_log: {e}", file=sys.stderr)
        return 1
    print(f"vector_log: {len(vector['frames'])} frames -> {args.output}", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
