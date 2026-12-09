#!/usr/bin/env python3
"""Synthetic sensor logs for filter paths that the flights and the reference vector miss
(docs/nav.md section 10.3).

The cross-check replays each log like a recorded flight, with the repository's
configuration and with the variant of testdata/variant, so every event below
reaches its path under either one. Each log is the vehicle at rest on the launch
pad (level, at the origin): the IMU reads g0 up and no rotation; GNSS fixes at
10 Hz, each carried 20 ms after it was measured, at an antenna position between
the two configurations' (no altimeter samples: on the pad the sensor reads below
its minimum range).

* held-epoch-reset: the IMU-hold term of the section 7.4 reset precondition, a
  fix whose epoch is the last held epoch of an IMU dropout while the newer
  epochs are usable. The precondition holds only if no epoch from the fused
  one to the newest is held, so such a fix must not reset:
  - the IMU drops out for 12 frames (2.09 to 2.20 s; longer than either
    configuration's max_imu_hold_frames, 10 and 11), which makes the filter
    INVALID; the fix measured in the dropout's last frame (2.20 s) is used up
    without a reset, and the next one (2.30 s) resets;
  - the fixes measured from 3.10 to 3.50 s are 30 m east, and the IMU drops
    out for one frame at 3.40 and at 3.50 s: the rejection that reaches
    gnss_reject_limit (4 in the variant, 3.40 s; 5 in the repository's
    configuration, 3.50 s) has a held epoch, so it makes the filter INVALID
    instead of resetting, and the fix at 3.60 s resets.

The files are committed, and test_replay_tools.py checks that they are what
this script writes and that the reference takes those paths. After a change to
the SensorFrame layout, regenerate them:

    python3 tools/nav/synthetic_logs.py --write
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import navfiles  # noqa: E402

DIRECTORY = HERE / "testdata" / "synthetic"
PHYSICS_RATE_HZ = 1000
FSW_RATE_DIVIDER = 10
FRAME_US = 10_000
G0_MPS2 = 9.80665
GNSS_EVERY = 10  # frames between fixes (10 Hz)
GNSS_LATENCY = 2  # frames from a fix's epoch to the first frame that carries it
ANTENNA_M = [0.15, -0.1, 5.8]  # within 0.21 m of the antenna on the pad in either configuration
JUMP_M = [30.0, 0.0, 0.0]

# held-epoch-reset: frame k is measured at (k + 1) * 10 ms.
HELD_FRAMES = 450
HELD_DROPOUT = range(208, 220)  # 12 frames, ending on the fix epoch 219 (2.20 s)
HELD_JUMPED_FIXES = (309, 319, 329, 339, 349)  # epochs of the fixes 30 m east
HELD_SINGLE_DROPOUTS = (339, 349)  # the epochs of the 4th and 5th jumped fixes


def frame(k: int, imu_valid: bool, fix: int | None, fix_count: int, jumped: bool) -> dict:
    """SensorFrame k (the fields the filter does not read are zero)."""
    f = {
        "tick": (k + 1) * FSW_RATE_DIVIDER,
        "met_us": (k + 1) * FRAME_US,
        "imu_specific_force_mps2": [0.0, 0.0, G0_MPS2] if imu_valid else [0.0, 0.0, 0.0],
        "imu_angular_rate_radps": [0.0, 0.0, 0.0],
        "imu_valid": imu_valid,
    }
    if fix is not None:
        f.update(
            gnss_position_m=[a + (j if jumped else 0.0) for a, j in zip(ANTENNA_M, JUMP_M)],
            gnss_velocity_mps=[0.0, 0.0, 0.0],
            gnss_valid=True,
            gnss_fix_count=fix_count,
            gnss_time_met_us=(fix + 1) * FRAME_US,
        )
    return f


def held_epoch_reset() -> list[dict]:
    frames = []
    fix, fix_count = None, 0
    dropped = set(HELD_DROPOUT) | set(HELD_SINGLE_DROPOUTS)
    for k in range(HELD_FRAMES):
        epoch = k - GNSS_LATENCY
        if epoch >= 0 and (epoch + 1) % GNSS_EVERY == 0:
            fix, fix_count = epoch, fix_count + 1
        frames.append(frame(k, k not in dropped, fix, fix_count, fix in HELD_JUMPED_FIXES))
    return frames


LOGS = {"held-epoch-reset": held_epoch_reset}


def synthetic_logs() -> dict[str, bytes]:
    """{name: log bytes}."""
    layout = navfiles.message_layout("SensorFrame")
    header = navfiles.SensorLogHeader(
        protocol_version=navfiles.protocol_version(),
        schema_hash=navfiles.schema_hash(),
        vehicle_hash=0,
        site_hash=0,
        physics_rate_hz=PHYSICS_RATE_HZ,
        fsw_rate_divider=FSW_RATE_DIVIDER,
    )
    return {
        name: navfiles.encode_sensor_log(
            header, (navfiles.encode_packet(layout, navfiles.to_wire(f), seq) for seq, f in enumerate(make()))
        )
        for name, make in LOGS.items()
    }


def committed() -> dict[str, Path]:
    """{name: path} of the committed logs."""
    return {p.stem: p for p in sorted(DIRECTORY.glob("*.hssens"))}


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description="Write the synthetic sensor logs of testdata/synthetic.")
    p.add_argument("--write", action="store_true", help=f"write them under {DIRECTORY}")
    args = p.parse_args(argv)
    logs = synthetic_logs()
    stale = [n for n, data in logs.items()
             if not (DIRECTORY / f"{n}.hssens").is_file() or (DIRECTORY / f"{n}.hssens").read_bytes() != data]
    extra = sorted(set(committed()) - set(logs))
    if not args.write:
        for n in stale:
            print(f"synthetic_logs: {n}.hssens is missing or out of date", file=sys.stderr)
        for n in extra:
            print(f"synthetic_logs: {n}.hssens is not one of the synthetic logs", file=sys.stderr)
        return 1 if stale or extra else 0
    DIRECTORY.mkdir(parents=True, exist_ok=True)
    for n, data in logs.items():
        (DIRECTORY / f"{n}.hssens").write_bytes(data)
    for n in extra:
        (DIRECTORY / f"{n}.hssens").unlink()
    print(f"synthetic_logs: wrote {len(logs)} logs under {DIRECTORY}", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
