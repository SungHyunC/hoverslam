#!/usr/bin/env python3
"""Consistency check of the navigation filter on recorded hs-sim flights (docs/nav.md section 11.2).

For each SIL run directory (made by `tools/sil/hs_sil.py --record-sensors`):
read the sensor replay log `sim/sensors.hssens`, run the reference filter
(hs_nav_ref.py) over it, compare its output with the simulator truth
`sim/truth.csv` from the end of alignment through touchdown and the end of
the run, and fail if any bound of BOUNDS is exceeded. Over a campaign of at
least POOLED_MIN_RUNS runs, the pooled mean NEES must also be within the
campaign's POOLED_BOUNDS.

    python3 tools/nav/check_flight.py out/sil/seed-0001 [more run dirs] [--jobs 4]
    python3 tools/nav/check_flight.py --campaign dispersed out/sil-dispersed/*/seed-*
    python3 tools/nav/check_flight.py --drift-test out/sil-dispersed/hold30/seed-0001

--drift-test checks that the filter follows a drifting receiver: with an east
ramp of DRIFT_TEST_MPS added to every GNSS position fix, each run must pass
with the repository's nav.toml and fail with the GNSS bias random walk set
to 0 (a random constant).

Exit code 0: every run within bounds (with --drift-test: every run as
expected); 1: a bound exceeded (not as expected); 2: usage or input error.
"""

from __future__ import annotations

import argparse
import concurrent.futures
import csv
import dataclasses
import functools
import json
import math
import statistics
import struct
import sys
import tomllib
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import hs_nav_ref as ref  # noqa: E402
import navfiles  # noqa: E402

ROOT = HERE.parent.parent
SENSOR_LOG = Path("sim") / "sensors.hssens"
TRUTH = Path("sim") / "truth.csv"
SUMMARY = Path("sim") / "summary.json"

# 99.9 % quantile of chi-square with 9 degrees of freedom.
CHI2_9_999 = 27.877166455
# Bounds of docs/nav.md section 11.2, over every frame from the first NOMINAL
# record to the end of the run. NEES uses position, velocity and attitude (9 states).
BOUNDS = {
    "mean_nees_max": 18.0,  # twice the dimension
    "mean_nees_min": 2.0,  # far below 9: the covariance is grossly pessimistic
    "nees_over_999_fraction_max": 0.01,  # expected 0.001 for a consistent filter
    "rms_position_m_max": 0.25,  # CI campaigns: worst 0.098 (nominal), 0.123 (dispersed)
    "rms_velocity_mps_max": 0.05,  # CI campaigns: worst 0.014
    "rms_tilt_rad_max": 0.002,  # roll and pitch error (body x, y)
    "max_abs_yaw_rad_max": 0.15,  # yaw is unobservable: 3 x alignment.yaw_sigma_rad
    "non_nominal_frames_max": 0,  # no DEGRADED or INVALID in a flight without faults
    "late_max": 0,  # every GNSS fix and altimeter sample fits the fixed lag
    # Every sensor path is used (a filter that skips one passes the NEES and RMS bounds).
    "altimeter_accept_ratio_min": 0.95,  # accepted / (accepted + rejected)
    "altimeter_accepted_min": 100,
    "zupt_accepted_min": 10,
    "gnss_pos_accept_ratio_min": 0.95,  # accepted / fusable new fixes
    # The median d^2 of the accepted GNSS position updates: 2.366 (the chi-square
    # median, 3 degrees of freedom) if the GNSS sigma is right. A doubled sigma
    # gives about 0.6, a halved one about 7; nothing else catches the doubled one.
    "gnss_pos_nis_median_min": 1.5,
    "gnss_pos_nis_median_max": 3.5,
}
# Over all runs of a campaign: the mean of the per-run mean NEES. Samples within a
# run are strongly correlated, so the per-run means spread widely and their lower
# bound is loose; the campaign mean spreads much less. It sits below 9 by design:
# the simulator starts at exactly the assumed yaw and on the pad, whose prior is in
# the position sigma, and the nominal hover has no sensor biases; so each campaign
# has its own lower bound (docs/nav.md section 11.2). The lower bounds have little
# power: on the 23 CI flights only a gross inflation of the IMU noise fails one
# (gyro noise density x 3: nominal 2.75). No NEES bound catches a pessimistic
# position or bias tuning (pad prior, bias prior or GNSS bias walk x 3 to 4, or the
# three at once: 4.09 and 5.09); that is the safe direction (section 11.2).
POOLED_BOUNDS = {
    # hover.toml, seeds 1-10: no sensor biases.
    "nominal": {"pooled_mean_nees_min": 3.0, "pooled_mean_nees_max": 9.0},
    # hover_dispersed.toml, seeds 1-10, and 3 seeds of the 30 s pad hold.
    "dispersed": {"pooled_mean_nees_min": 3.5, "pooled_mean_nees_max": 9.0},
}
POOLED_MIN_RUNS = 10  # the pooled bound applies to campaigns of at least this many runs
# East drift of the receiver for --drift-test [m/s]: the bias moves by its 1-sigma
# (alignment.gnss_bias_sigma_m, 0.3 m) in 15 s.
DRIFT_TEST_MPS = 0.02

SENSOR_LOG_MAGIC = b"HSSNS\0\r\n"
SENSOR_LOG_VERSION = navfiles.SENSOR_LOG_VERSION
HEADER_SIZE = 64
PRIMARY_HEADER = 6
SECONDARY_HEADER = 16
CRC_SIZE = 2

_SCALARS = {"f64": ("d", 8), "f32": ("f", 4), "u64": ("Q", 8), "u32": ("I", 4), "u16": ("H", 2),
            "u8": ("B", 1), "bool": ("?", 1)}


def sensor_frame_layout() -> tuple[int, list[tuple[str, str, int]]]:
    """(APID, [(field, struct format, count)]) of SensorFrame from interface/messages.toml."""
    with open(ROOT / "interface" / "messages.toml", "rb") as f:
        doc = tomllib.load(f)
    msg = next(m for m in doc["message"] if m["name"] == "SensorFrame")
    fields = []
    for fd in msg["fields"]:
        t = fd["type"]
        n = 1
        if "[" in t:
            t, rest = t.split("[")
            n = int(rest.rstrip("]"))
        fields.append((fd["name"], _SCALARS[t][0], n))
    return int(msg["apid"]), fields


def read_sensor_log(path: Path) -> tuple[dict, list[dict]]:
    """Header fields and the SensorFrames (docs/nav.md section 10.1) as reference-filter frames:
    unit A of each sensor kind (navfiles.unit_view), what the filter reads with management off."""
    apid, fields = sensor_frame_layout()
    fmt = ">" + "".join(f"{n}{c}" if n > 1 else c for _, c, n in fields)
    payload_size = struct.calcsize(fmt)
    data = path.read_bytes()
    if len(data) < HEADER_SIZE or data[:8] != SENSOR_LOG_MAGIC:
        raise ValueError(f"{path}: not a sensor log")
    version, protocol = struct.unpack_from(">HH", data, 8)
    if version != SENSOR_LOG_VERSION:
        raise ValueError(f"{path}: sensor log version {version}")
    schema, vehicle, site, seed = struct.unpack_from(">QQQQ", data, 16)
    scenario = struct.unpack_from(">Q", data, 56)[0]
    header = {"protocol_version": protocol, "schema_hash": schema, "vehicle_hash": vehicle,
              "site_hash": site, "seed": seed, "scenario_hash": scenario}
    frames = []
    at = HEADER_SIZE
    while at + 2 <= len(data):
        (n,) = struct.unpack_from(">H", data, at)
        if n == 0 or n > 1024:
            raise ValueError(f"{path}: bad record length {n} at byte {at}")
        if at + 2 + n > len(data):
            break  # truncated last record: the recorder was stopped
        pkt = data[at + 2 : at + 2 + n]
        at += 2 + n
        (word,) = struct.unpack_from(">H", pkt, 0)
        if word & 0x07FF != apid or n != PRIMARY_HEADER + SECONDARY_HEADER + payload_size + CRC_SIZE:
            raise ValueError(f"{path}: record is not a SensorFrame")
        tick, met_us = struct.unpack_from(">QQ", pkt, PRIMARY_HEADER)
        values = struct.unpack_from(fmt, pkt, PRIMARY_HEADER + SECONDARY_HEADER)
        frame = {"tick": tick, "met_us": met_us}
        i = 0
        for name, _, count in fields:
            frame[name] = list(values[i : i + count]) if count > 1 else values[i]
            i += count
        frames.append(navfiles.unit_view(frame))
    return header, frames


def read_truth(path: Path) -> dict[int, dict]:
    """truth.csv rows by tick: CoM position, velocity, attitude and body rate."""
    out = {}
    with open(path, newline="", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            out[int(row["tick"])] = {
                "p": [float(row[k]) for k in ("pos_x_m", "pos_y_m", "pos_z_m")],
                "v": [float(row[k]) for k in ("vel_x_mps", "vel_y_mps", "vel_z_mps")],
                "q": [float(row[k]) for k in ("q_w", "q_x", "q_y", "q_z")],
                "w": [float(row[k]) for k in ("rate_x_radps", "rate_y_radps", "rate_z_radps")],
            }
    return out


def read_touchdown_tick(path: Path) -> int | None:
    """Tick of the first touchdown (summary.json `touchdowns[0].tick`), None without one."""
    with open(path, encoding="utf-8") as f:
        summary = json.load(f)
    if summary.get("touchdown") is None:
        return None
    contacts = summary.get("touchdowns")
    if not contacts:
        raise ValueError(f"{path}: a touchdown but no touchdowns (an hs-sim older than this tool)")
    return int(contacts[0]["tick"])


def add_gnss_drift(frames: list[dict], mps: float) -> None:
    """Moves every GNSS position fix east by `mps` x its measurement time [s]."""
    for f in frames:
        p = list(f["gnss_position_m"])
        p[0] += mps * (f["gnss_time_met_us"] * 1e-6)
        f["gnss_position_m"] = p


def read_com_offset(path: Path) -> list[float]:
    """CoM offset of the run's dispersion draw, body frame [m] (summary.json
    `dispersions.com_offset_m`); zero without dispersions. hs-sim always
    writes summary.json, so a missing one is an error (main() checks first):
    guessing zero would compare a CoM-offset flight against the wrong point."""
    with open(path, encoding="utf-8") as f:
        draw = json.load(f).get("dispersions")
    if not draw:
        return [0.0, 0.0, 0.0]
    return [float(e) for e in draw["com_offset_m"]]


def nominal_com_truth(t: dict, com_offset) -> dict:
    """Truth moved from the true CoM to the nominal CoM point.

    A CoM-offset dispersion moves the CoM by `com_offset` (body frame) within
    the structure, so every structure point, the sensors included, sits at
    `-com_offset` from the true CoM (docs/sim/models.md). The filter knows
    only the nominal geometry: its `p`, `v` are those of the structure point
    where the CoM nominally is, `p_true - R c` and `v_true - R (w x c)`.
    """
    if not any(com_offset):
        return t
    r = ref.rot(t["q"])
    dp = ref.matvec(r, com_offset)
    dv = ref.matvec(r, ref.cross(t["w"], com_offset))
    return {
        **t,
        "p": [t["p"][i] - dp[i] for i in range(3)],
        "v": [t["v"][i] - dv[i] for i in range(3)],
    }


def load_params(**override) -> ref.Params:
    """The reference filter's parameters from config/*.toml, with `override` (Params fields) applied."""
    def load(name: str) -> dict:
        with open(ROOT / "config" / name, "rb") as f:
            return tomllib.load(f)

    params = ref.params_from_config(load("vehicle.toml"), load("site.toml"), load("nav.toml"))
    return dataclasses.replace(params, **override)


def attitude_error(q_est, q_true) -> list:
    """delta theta with q_true = q_est (x) Exp(delta theta) (docs/nav.md section 2)."""
    dq = ref.qmul([q_est[0], -q_est[1], -q_est[2], -q_est[3]], q_true)
    if dq[0] < 0.0:
        dq = [-e for e in dq]
    n = math.sqrt(dq[1] * dq[1] + dq[2] * dq[2] + dq[3] * dq[3])
    if n < 1e-12:
        return [2.0 * e for e in dq[1:]]
    angle = 2.0 * math.atan2(n, dq[0])
    return [angle * e / n for e in dq[1:]]


def nees(err, cov_upper) -> float:
    """err^T P^-1 err over the first len(err) error states, P from the record's upper triangle."""
    m = len(err)
    p = [[0.0] * m for _ in range(m)]
    for i in range(m):
        for j in range(i, m):
            k = i * ref.N - i * (i - 1) // 2 + (j - i)
            p[i][j] = p[j][i] = cov_upper[k]
    lo = ref.cholesky(p)
    if lo is None:
        return math.inf
    w = ref.forward(lo, err)
    s = 0.0
    for e in w:
        s += e * e
    return s


def check_run(run_dir: Path, override: dict | None = None, gnss_drift_mps: float = 0.0) -> dict:
    """The bounds of BOUNDS on one run. `override`: Params fields to change;
    `gnss_drift_mps`: an east ramp added to the GNSS positions (add_gnss_drift)."""
    header, frames = read_sensor_log(run_dir / SENSOR_LOG)
    if gnss_drift_mps:
        add_gnss_drift(frames, gnss_drift_mps)
    truth = read_truth(run_dir / TRUTH)
    com_offset = read_com_offset(run_dir / SUMMARY)
    touchdown_tick = read_touchdown_tick(run_dir / SUMMARY)
    params = load_params(**(override or {}))
    trace = []
    records = ref.run(params, frames, trace)
    start = next((i for i, r in enumerate(records) if r.nav_status == ref.NOMINAL), None)
    if start is None:
        return {"run": str(run_dir), "pass": False, "failures": ["never NOMINAL"]}
    # d^2 of the accepted GNSS position updates (an update is traced once factorized,
    # and accepted if d^2 is within its gate).
    nis = [d2 for kind, d2, gate in trace if kind == "gnss_position" and d2 <= gate]
    n = 0
    sum_p = sum_v = sum_t = 0.0
    max_yaw = 0.0
    max_p = 0.0
    nees_sum = 0.0
    nees_max = 0.0
    over = 0
    non_nominal = 0
    touchdown_error = None
    for rec in records[start:]:
        t = truth.get(rec.tick)
        if t is None:
            continue
        t = nominal_com_truth(t, com_offset)
        if rec.nav_status != ref.NOMINAL:
            non_nominal += 1
        # The error state of docs/nav.md section 2: truth = estimate (+) dx.
        s = rec.state
        ep = [t["p"][i] - s[i] for i in range(3)]
        ev = [t["v"][i] - s[3 + i] for i in range(3)]
        ea = attitude_error(s[6:10], t["q"])
        e2 = nees(ep + ev + ea, rec.covariance)
        n += 1
        if touchdown_error is None and touchdown_tick is not None and rec.tick >= touchdown_tick:
            touchdown_error = math.hypot(ep[0], ep[1])
        ep2 = ep[0] ** 2 + ep[1] ** 2 + ep[2] ** 2
        sum_p += ep2
        max_p = max(max_p, math.sqrt(ep2))
        sum_v += ev[0] ** 2 + ev[1] ** 2 + ev[2] ** 2
        sum_t += ea[0] ** 2 + ea[1] ** 2
        max_yaw = max(max_yaw, abs(ea[2]))
        nees_sum += e2
        nees_max = max(nees_max, e2)
        over += e2 > CHI2_9_999
    if n == 0:
        return {"run": str(run_dir), "pass": False, "failures": ["no truth rows at frame ticks"]}
    counts = records[-1].counts
    # New GNSS fixes the filter could fuse (section 4.3): measured after
    # initialization (tau > t_init) and fused before the log ends (the epoch
    # leaves the lag buffer L frames after tau).
    t_init = records[start].met_us
    t_last_fused = frames[-1]["met_us"] - params.lag_frames * ref.FRAME_PERIOD_US
    fixes = 0
    prev = 0
    for f in frames:
        if f["gnss_fix_count"] != prev and f["gnss_valid"]:
            if t_init < f["gnss_time_met_us"] <= t_last_fused:
                fixes += 1
        prev = f["gnss_fix_count"]
    alt_used = counts[ref.ALT_ACCEPTED] + counts[ref.ALT_REJECTED]
    metrics = {
        "frames": n,
        "mean_nees": nees_sum / n,
        "max_nees": nees_max,
        "nees_over_999_fraction": over / n,
        "rms_position_m": math.sqrt(sum_p / n),
        "max_position_error_m": max_p,  # reported, not bounded
        "rms_velocity_mps": math.sqrt(sum_v / n),
        "rms_tilt_rad": math.sqrt(sum_t / n),
        "max_abs_yaw_rad": max_yaw,
        "non_nominal_frames": non_nominal,
        "late": counts[ref.GNSS_LATE] + counts[ref.ALT_LATE],
        "altimeter_accept_ratio": counts[ref.ALT_ACCEPTED] / alt_used if alt_used else 0.0,
        "altimeter_accepted": counts[ref.ALT_ACCEPTED],
        "zupt_accepted": counts[ref.ZUPT_ACCEPTED],
        "gnss_fixes": fixes,
        "gnss_pos_accept_ratio": counts[ref.GNSS_POS_ACCEPTED] / fixes if fixes else 0.0,
        "gnss_pos_nis_median": statistics.median(nis) if nis else math.nan,
        # Horizontal position error at the first record at or after touchdown: reported, not bounded.
        "touchdown_horizontal_error_m": touchdown_error,
        "counts": dict(zip(
            ["gnss_pos_acc", "gnss_pos_rej", "gnss_vel_acc", "gnss_vel_rej", "alt_acc", "alt_rej",
             "gnss_late", "alt_late", "zupt_acc", "zupt_rej", "resets"], counts)),
        "seed": header["seed"],
        "com_offset_m": com_offset,
    }
    failures = []
    for key, bound in BOUNDS.items():
        if key.endswith("_min"):
            metric = key.removesuffix("_min")
            if not metrics[metric] >= bound:
                failures.append(f"{metric} = {metrics[metric]:.4g} < {bound}")
            continue
        metric = key.removesuffix("_max")
        if not metrics[metric] <= bound:
            failures.append(f"{metric} = {metrics[metric]:.4g} > {bound}")
    return {"run": str(run_dir), "pass": not failures, "failures": failures, "metrics": metrics}


def pooled_check(results: list[dict], campaign: str = "nominal") -> dict:
    """POOLED_BOUNDS[campaign] on the mean of the per-run mean NEES (docs/nav.md section 11.2)."""
    means = [r["metrics"]["mean_nees"] for r in results if "metrics" in r]
    pooled = {"campaign": campaign, "runs": len(means), "applied": len(means) >= POOLED_MIN_RUNS,
              "mean_nees": sum(means) / len(means) if means else None, "failures": []}
    if pooled["applied"]:
        lo = POOLED_BOUNDS[campaign]["pooled_mean_nees_min"]
        hi = POOLED_BOUNDS[campaign]["pooled_mean_nees_max"]
        if not pooled["mean_nees"] >= lo:
            pooled["failures"].append(f"pooled mean NEES {pooled['mean_nees']:.3f} < {lo}")
        if not pooled["mean_nees"] <= hi:
            pooled["failures"].append(f"pooled mean NEES {pooled['mean_nees']:.3f} > {hi}")
    pooled["pass"] = not pooled["failures"]
    return pooled


def describe(res: dict) -> str:
    m = res.get("metrics", {})
    if not m:
        return f"{res['run']}: {'PASS' if res['pass'] else 'FAIL'}"
    td = m["touchdown_horizontal_error_m"]
    return (f"{res['run']}: {'PASS' if res['pass'] else 'FAIL'}"
            f"  NEES mean {m['mean_nees']:.2f} max {m['max_nees']:.1f} "
            f">99.9% {100 * m['nees_over_999_fraction']:.2f}%  RMS p {m['rms_position_m']:.3f} m "
            f"(max {m['max_position_error_m']:.3f}) v {m['rms_velocity_mps']:.4f} m/s "
            f"tilt {m['rms_tilt_rad']:.5f} rad |yaw| max {m['max_abs_yaw_rad']:.4f} rad  "
            f"GNSS pos NIS median {m['gnss_pos_nis_median']:.2f}  "
            f"touchdown horizontal error {'-' if td is None else f'{td:.3f} m'}  "
            f"accepted: alt {m['altimeter_accept_ratio']:.4f} GNSS pos {m['gnss_pos_accept_ratio']:.4f}  "
            f"counts {m['counts']}")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("runs", nargs="+", type=Path, help="SIL run directories")
    ap.add_argument("--jobs", type=int, default=1)
    ap.add_argument("--report", type=Path, help="write the results as JSON here")
    ap.add_argument("--campaign", choices=sorted(POOLED_BOUNDS), default="nominal",
                    help="the pooled bounds to apply (default: nominal)")
    ap.add_argument("--drift-test", action="store_true",
                    help=f"east GNSS drift of {DRIFT_TEST_MPS} m/s: each run must pass with the repository's "
                         "nav.toml and fail with process.gnss_bias_random_walk_m_rts = 0")
    args = ap.parse_args(argv)
    for r in args.runs:
        missing = [p for p in (SENSOR_LOG, TRUTH, SUMMARY) if not (r / p).is_file()]
        if missing:
            print(f"check_flight: {r} has no {', '.join(map(str, missing))}", file=sys.stderr)
            return 2
    with concurrent.futures.ProcessPoolExecutor(max_workers=max(1, args.jobs)) as pool:
        if args.drift_test:
            return drift_test(pool, args)
        results = list(pool.map(check_run, args.runs))
    pooled = pooled_check(results, args.campaign)
    if args.report:
        doc = {"bounds": BOUNDS, "campaign": args.campaign, "pooled_bounds": POOLED_BOUNDS[args.campaign],
               "pooled_min_runs": POOLED_MIN_RUNS, "pooled": pooled, "runs": results}
        args.report.write_text(json.dumps(doc, indent=2) + "\n", encoding="utf-8")
    ok = pooled["pass"]
    for res in results:
        print(describe(res))
        for f in res["failures"]:
            print(f"  {f}")
        ok = ok and res["pass"]
    if pooled["mean_nees"] is not None:
        state = ("PASS" if pooled["pass"] else "FAIL") if pooled["applied"] else (
            f"not applied (fewer than {POOLED_MIN_RUNS} runs)")
        print(f"pooled over {pooled['runs']} runs ({args.campaign} campaign): "
              f"mean NEES {pooled['mean_nees']:.3f}: {state}")
        for f in pooled["failures"]:
            print(f"  {f}")
    return 0 if ok else 1


def drift_test(pool, args) -> int:
    """--drift-test: the check passes with the repository's GNSS bias random walk and fails without it."""
    drift = functools.partial(check_run, gnss_drift_mps=DRIFT_TEST_MPS)
    constant = functools.partial(check_run, override={"gnss_bias_random_walk_m_rts": 0.0},
                                 gnss_drift_mps=DRIFT_TEST_MPS)
    followed = list(pool.map(drift, args.runs))
    not_followed = list(pool.map(constant, args.runs))
    ok = True
    for a, b in zip(followed, not_followed):
        expected = a["pass"] and not b["pass"]
        ok = ok and expected
        print(f"{a['run']}: {'as expected' if expected else 'NOT AS EXPECTED'}: east GNSS drift of "
              f"{DRIFT_TEST_MPS} m/s")
        print(f"  repository's random walk: {describe(a)}")
        for f in a["failures"]:
            print(f"    {f}")
        print(f"  random walk 0 (must fail): {describe(b)}")
        for f in b["failures"]:
            print(f"    {f}")
    if args.report:
        doc = {"bounds": BOUNDS, "drift_mps": DRIFT_TEST_MPS,
               "runs": [{"run": a["run"], "expected": a["pass"] and not b["pass"],
                         "repository": a, "random_walk_0": b} for a, b in zip(followed, not_followed)]}
        args.report.write_text(json.dumps(doc, indent=2) + "\n", encoding="utf-8")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
