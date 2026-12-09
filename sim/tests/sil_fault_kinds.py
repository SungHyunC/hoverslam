#!/usr/bin/env python3
"""SIL flights of each sensor-fault kind with measurement management off (docs/fdir.md
section 9.2, FDIR-1): fsw reads unit A of each kind only, so a fault on unit B or C, or on a
leg switch (which fsw only telemeters), must reach that unit's SensorFrame fields and nothing
else: every other field of every frame, and the truth trajectory, are those of the fault-free
flight.

    python3 sim/tests/sil_fault_kinds.py --fsw <hs-fsw> --sim <hs-sim> --port-base 32000 \\
        --out out/sil-fault-kinds

Each kind flies the precision mission (seed 1) with one fault from 0.5 s into HOVER for 3 s
(the stuck-open leg: on the pad),
after a fault-free flight of the same seed; the flights run one at a time on one port slot.
Exit code 0 when every kind passes.
"""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools" / "nav"))
import navfiles  # noqa: E402

SCENARIO = "sim/scenarios/precision_landing.toml"
SEQUENCE = "config/sequences/precision_landing.toml"
# The default trigger and duration; a kind's own keys take precedence.
WHEN = {"after": '"HOVER"', "onset_s": "0.5", "duration_s": "3.0"}

# (label, sensor, unit, the kind's keys)
KINDS = [
    ("imu-value", "imu", "C", 'kind = "value"\nquantity = "gyro"\nvalue = 1e300'),
    ("imu-stuck", "imu", "B", 'kind = "stuck"'),
    ("imu-bias", "imu", "B", 'kind = "bias"\nquantity = "gyro"\nmagnitude = [0.0, 0.0, 0.02]'),
    ("imu-ramp", "imu", "C", 'kind = "ramp"\nquantity = "accel"\nmagnitude = [0.5, 0.0, 0.0]\nramp_s = 2.0'),
    ("imu-drift", "imu", "B", 'kind = "drift"\nquantity = "accel"\naxis = 2\nrate = 0.1'),
    ("imu-noise", "imu", "C", 'kind = "noise"\nquantity = "accel"\nmagnitude = 0.2'),
    ("imu-dropout", "imu", "C", 'kind = "dropout"'),
    ("gnss-value", "gnss", "B", 'kind = "value"\nquantity = "position"\nvalue = nan'),
    ("gnss-stuck", "gnss", "C", 'kind = "stuck"'),
    ("gnss-bias", "gnss", "C", 'kind = "bias"\nquantity = "position"\nmagnitude = [15.0, 0.0, 8.0]'),
    ("gnss-ramp", "gnss", "B", 'kind = "ramp"\nquantity = "position"\nmagnitude = [3.0, 0.0, 0.0]\nramp_s = 2.0'),
    ("gnss-drift", "gnss", "C", 'kind = "drift"\nquantity = "velocity"\nrate = [0.0, 0.1, 0.0]'),
    ("gnss-noise", "gnss", "B", 'kind = "noise"\nquantity = "position"\nmagnitude = 2.0'),
    ("gnss-dropout", "gnss", "B", 'kind = "dropout"'),
    ("gnss-intermittent", "gnss", "C", 'kind = "dropout"\nprobability = 0.5'),
    ("altimeter-value", "altimeter", "C", 'kind = "value"\nvalue = 1e300'),
    ("altimeter-stuck", "altimeter", "B", 'kind = "stuck"'),
    ("altimeter-bias", "altimeter", "B", 'kind = "bias"\nmagnitude = 8.0'),
    ("altimeter-ramp", "altimeter", "C", 'kind = "ramp"\nmagnitude = -0.4\nramp_s = 1.0'),
    ("altimeter-drift", "altimeter", "B", 'kind = "drift"\nrate = 0.3'),
    ("altimeter-noise", "altimeter", "C", 'kind = "noise"\nmagnitude = 0.5'),
    ("altimeter-dropout", "altimeter", "C", 'kind = "dropout"'),
    ("leg-closed", "leg", 1, 'kind = "closed"'),
    ("leg-spurious", "leg", 0, 'kind = "closed"\nduration_s = 0.02'),
    # The legs are open in flight anyway: stuck open shows on the pad.
    ("leg-open", "leg", 2, 'kind = "open"\nafter = "start"\nonset_s = 1.0'),
]

PREFIX = {"imu": "imu_", "gnss": "gnss_", "altimeter": "altimeter_"}


def owner(field: str, index: int, size: int) -> str:
    """The unit a wire field's component belongs to: "imu B", "leg 2", or "other". A sensor's
    field of 3 entries holds one per unit, of 9 a 3-vector per unit (unit-major)."""
    if field == "leg_contact":
        return f"leg {index}"
    sensor = next((s for s, p in PREFIX.items() if field.startswith(p)), None)
    if sensor is None or size not in (3, 9):
        return "other"
    return f"{sensor} {'ABC'[index // (size // 3)]}"


def frames(run: Path) -> list[dict]:
    log = next(run.rglob("sensors.hssens"))
    return navfiles.read_sensor_log(log.read_bytes(), per_unit=True)[1]


def truth(run: Path) -> bytes:
    return next(run.rglob("truth.csv")).read_bytes()


def fly(args, out: Path, table: str | None) -> Path:
    cmd = [
        sys.executable, str(ROOT / "tools" / "sil" / "hs_sil.py"),
        "--fsw", str(args.fsw), "--sim", str(args.sim),
        "--scenario", SCENARIO, "--sequence", SEQUENCE,
        "--seeds", str(args.seed), "--jobs", "1", "--port-base", str(args.port_base),
        "--out", str(out), "--record-sensors",
    ]
    if table is not None:
        out.mkdir(parents=True, exist_ok=True)
        path = out / "faults.toml"
        path.write_text(table)
        cmd += [f"--sim-arg=--faults={path.resolve()}"]
    r = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True)
    if r.returncode != 0:
        raise SystemExit(f"{out}: hs_sil.py exited {r.returncode}\n{r.stdout[-2000:]}\n{r.stderr[-2000:]}")
    return out


def compare(base: list[dict], faulty: list[dict]) -> dict:
    """Per owner: the number of frames in which any of its components differ (bitwise; NaN
    equals NaN)."""
    if len(base) != len(faulty):
        return {"frame count": abs(len(base) - len(faulty))}
    counts: dict[str, int] = {}
    for a, b in zip(base, faulty):
        hit = set()
        for k, va in a.items():
            if k in ("tick", "met_us"):
                if va != b[k]:
                    hit.add("other")
                continue
            xs = va if isinstance(va, list) else [va]
            ys = b[k] if isinstance(b[k], list) else [b[k]]
            for i, (x, y) in enumerate(zip(xs, ys)):
                if repr(x) != repr(y):
                    hit.add(owner(k, i, len(xs)))
        for h in hit:
            counts[h] = counts.get(h, 0) + 1
    return counts


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--fsw", type=Path, required=True)
    p.add_argument("--sim", type=Path, required=True)
    p.add_argument("--port-base", type=int, required=True)
    p.add_argument("--seed", type=int, default=1)
    p.add_argument("--out", type=Path, default=Path("out/sil-fault-kinds"))
    p.add_argument("--kinds", default="", help="comma-separated labels (default: all)")
    args = p.parse_args()
    args.fsw, args.sim, args.out = args.fsw.resolve(), args.sim.resolve(), args.out.resolve()
    wanted = set(filter(None, args.kinds.split(",")))

    base_run = fly(args, args.out / "nominal", None)
    base, base_truth = frames(base_run), truth(base_run)
    results, failed = [], 0
    for label, sensor, unit, keys in KINDS:
        if wanted and label not in wanted:
            continue
        unit_toml = f'"{unit}"' if isinstance(unit, str) else str(unit)
        when = "".join(f"{k} = {v}\n" for k, v in WHEN.items() if f"{k} =" not in keys)
        table = f'[[faults]]\nid = "{label}"\nsensor = "{sensor}"\nunit = {unit_toml}\n{keys}\n{when}'
        run = fly(args, args.out / label, table)
        own = f"{sensor} {unit}"
        diff = compare(base, frames(run))
        same_truth = truth(run) == base_truth
        ok = same_truth and set(diff) == {own}
        failed += not ok
        results.append({"kind": label, "unit": own, "frames_differing": diff,
                         "truth_identical": same_truth, "pass": ok})
        print(f"{'PASS' if ok else 'FAIL'} {label:18s} {own:12s} differing frames {diff} "
              f"truth {'identical' if same_truth else 'DIFFERS'}", flush=True)
    (args.out / "report.json").write_text(json.dumps(results, indent=1) + "\n")
    print(f"{len(results) - failed}/{len(results)} kinds reach only their unit", flush=True)
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
