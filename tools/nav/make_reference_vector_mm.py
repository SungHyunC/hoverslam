#!/usr/bin/env python3
"""Generates interface/nav/reference_vector_mm.json (docs/nav.md section 12.9).

The measurement-management reference vector: synthetic flights of three IMUs, three receivers
and three altimeters, run through mm_ref.ManagedNavFilter with the repository's configuration
and management.enabled = true. Five cases (CASES below) together take every branch of
section 12:

* main: the GNSS calibration; IMU C one non-finite sample (excluded, not latched); IMU B one
  frame without a sample; no IMU sample at all for one frame (omega-hat holds); IMU C 0.9 theta
  steps (inside every threshold); IMU B a 1.5 theta accelerometer step (cross-comparison);
  then IMU C a 1.1 theta gyro step (two disagreeing IMUs: their mean, DUPLEX_DISAGREE); one
  ignored frame; receiver C's first fix out of sequence; receiver B one fix out of sequence;
  receiver A one implausible fix; receiver C a 15 m jump (cross-comparison); receiver B a
  3 m/s ramp (isolated by the tie-break); altimeter B exactly at the threshold on the pad (no
  miscompare: the pair test is a strict >); altimeter A +1 m (cross-comparison); altimeter B
  +0.3 m (isolated by the tie-break, after the altimeter NIS monitor flags it); altimeter C
  three NaN samples (IMPLAUSIBLE: the set is NONE).
* latency: receiver B a 3 m calibration offset (CALIBRATION); receiver C 10 ms later than
  A (the epoch waits for it), then 100 ms later (late: never takes part, the set is SIMPLEX
  while C stays live).
* tilt: on the pad tilted beyond altimeter.max_tilt_rad (the altimeter epochs are skipped);
  IMU C three implausible samples (IMPLAUSIBLE).
* slow_ramp: receiver C a 15 m jump, then receiver B an east ramp of 0.1 m/s with the
  position thresholds lowered so that the pair miscompares within the case: the tie-break
  declines while B is not beyond the gate (DUPLEX_DISAGREE, no fused fix, the filter DEGRADED);
  then A -1.6 m and B +2.0 m: B is beyond the gate but A is not close enough, so it still
  declines.
* duplex: IMU C implausible, plausible, implausible (the implausible run resets); a common
  +-1.7 m east jitter on every receiver (the GNSS NIS monitor flags it); receiver C out for
  1 s while receiver B steps 5 m (two of three take part and miscompare: nothing fused), then
  B isolated by cross-comparison when C returns; receiver A 0.9 m east and 0.84 m north with
  a +-3 m spike pattern of zero window mean (one fix far from the filter, the window mean
  near) and receiver C a 5.5 m step: the tie-break isolates C with A's window-mean d^2 at
  3.99 against the limit 4.07, which S = R alone would exceed.

It stores each case's SensorFrames (every wire field), parameters, the management record of
every frame (SensorHealth and the fused frame given to the filter) and the filter's record
every 25th frame and at every event. Every threshold decision is at least 1e-6 (relative)
from its limit (docs/nav.md section 8.3), except the listed EXACT_BOUNDARIES, whose operands
and arithmetic are exact so every port reaches the same side.

    python3 tools/nav/make_reference_vector_mm.py            # rewrite the file
    python3 tools/nav/make_reference_vector_mm.py --check    # compare, exit 1 if stale
"""

from __future__ import annotations

import argparse
import copy
import json
import math
import sys
import tomllib
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import hs_nav_ref as ref  # noqa: E402
import mm_ref  # noqa: E402

ROOT = HERE.parent.parent
OUT = ROOT / "interface" / "nav" / "reference_vector_mm.json"

FRAME_US = 10_000
GNSS_PERIOD_US = 100_000
GNSS_LATENCY_US = 50_000
NAV_RECORD_EVERY = 25
ACCEL_WORLD = [0.15, 0.1, 0.6]  # [m/s^2] after liftoff
YAW_RATE = 0.01  # [rad/s] after liftoff, about body z
GNSS_BIAS = [[0.3, -0.2, 0.4], [-0.25, 0.2, -0.3], [0.1, 0.15, 0.6]]  # [m] per receiver
ALTIMETER_BIAS = [0.015, -0.01, 0.02]  # [m] per altimeter
ACCEL_BIAS = [[2.0e-4, -1.0e-4, 3.0e-4], [-1.0e-4, 2.0e-4, 1.0e-4], [1.0e-4, 1.0e-4, -2.0e-4]]
GYRO_BIAS = [[2.0e-5, -1.0e-5, 1.0e-5], [-1.0e-5, 1.0e-5, 2.0e-5], [1.0e-5, 2.0e-5, -1.0e-5]]
EXACT_PAD_FRAMES = 40  # main: altimeters noise-free, B exactly threshold_m above A and C
DECISION_MARGIN = 1e-6

CASES = {
    "main": {
        "frames": 1100, "liftoff_s": 4.0, "roll_rad": 0.0, "nav": {},
        "faults": {
            "imu_c_gyro_nonfinite_frame": 500,
            "imu_b_no_sample_frame": 520,
            "imu_none_frame": 530,
            "imu_c_inside_s": [4.5, 5.0],  # +0.9 theta: accel x and gyro y
            "imu_b_accel_step_s": 5.0,  # +1.5 theta accel x
            "imu_c_gyro_step_s": 6.0,  # +1.1 theta gyro x
            "ignored_frame": 650,  # met_us of the previous frame again
            "gnss_c_first_fix_future": True,  # time 10 ms after the frame's met_us
            "gnss_b_out_of_sequence_fix": 30,  # repeats the previous fix's time
            "gnss_a_implausible_fix": 50,  # position 1e300
            "gnss_c_jump_s": 7.0,  # + 15 m east
            "gnss_b_ramp_s": 9.0,  # + 3 m/s east
            "altimeter_b_exact_threshold_frames": EXACT_PAD_FRAMES,
            "altimeter_a_offset_s": 8.0,  # + 1 m
            "altimeter_b_offset_s": 9.0,  # + 0.3 m: the tie-break isolates B
            "altimeter_c_nan_s": [10.0, 10.03],
        },
    },
    "latency": {
        "frames": 600, "liftoff_s": 4.0, "roll_rad": 0.0, "nav": {},
        "faults": {
            "gnss_b_calibration_offset_m": 3.0,  # east, beyond calibration_limit_m
            "gnss_c_extra_latency_us": [[0.0, 10_000], [5.0, 100_000]],  # from measurement time [s]
        },
    },
    "tilt": {
        "frames": 250, "liftoff_s": 1e9, "roll_rad": 0.6, "nav": {},
        "faults": {"imu_c_implausible_frames": [200, 203]},  # accel x 1e300
    },
    "slow_ramp": {
        "frames": 850, "liftoff_s": 1e9, "roll_rad": 0.0,
        "nav": {"gnss_management": {"position_threshold_m": [0.3, 0.3, 1.0]}},
        "faults": {"gnss_c_jump_s": 3.0, "gnss_b_ramp_s": 3.5, "gnss_b_ramp_mps": 0.1,
                   "gnss_ab_steps_s": 7.5},  # then A -1.6 m and B +2.0 m east: both off
    },
}

CASES["duplex"] = {
    "frames": 1350, "liftoff_s": 4.0, "roll_rad": 0.0, "nav": {},
    "faults": {
        "imu_c_implausible_list": [450, 451, 453, 454],  # implausible, plausible, implausible
        "gnss_common_jitter_s": [5.0, 7.0], "gnss_common_jitter_m": 1.7,  # every receiver, +-east
        "gnss_c_dropout_s": [7.4, 8.4],  # receiver C delivers nothing
        "gnss_b_step_s": 7.5, "gnss_b_step_m": 5.0,  # east: A and B miscompare with C out
        "gnss_a_pattern_s": 9.5, "gnss_a_offset_m": 0.9, "gnss_a_north_m": 0.84, "gnss_a_spike_m": 3.0,
        "gnss_c_step_s": 10.5, "gnss_c_step_m": 5.5,
    },
}
A_SPIKES = (1.0, 0.0, -1.0, 1.0, -1.0)  # period 5, zero sum, a spike in every 3 in a row

# (case, decision name): decisions allowed on their boundary because every operand is exact.
EXACT_BOUNDARIES = {("main", "3:pair mean")}


def noise(k: int, salt: int) -> float:
    """Deterministic pseudo-noise in [-1, 1): an integer hash, no library RNG."""
    x = (k * 2654435761 + salt * 40503 + 12345) & 0xFFFFFFFF
    x ^= x >> 13
    x = (x * 1274126177) & 0xFFFFFFFF
    x ^= x >> 16
    return x / 2147483648.0 - 1.0


def attitude(yaw: float, roll: float) -> list:
    qz = [math.cos(0.5 * yaw), 0.0, 0.0, math.sin(0.5 * yaw)]
    qx = [math.cos(0.5 * roll), math.sin(0.5 * roll), 0.0, 0.0]
    return ref.qmul(qz, qx)


def truth(t: float, params: ref.Params, case: dict):
    """CoM position, velocity, attitude, acceleration and yaw rate at t [s]."""
    p0 = list(params.launch_pad_position_m)
    p0[2] += params.com_height_above_base_m
    yaw0 = params.initial_yaw_rad
    roll = case["roll_rad"]
    if t <= case["liftoff_s"]:
        return p0, [0.0, 0.0, 0.0], attitude(yaw0, roll), [0.0, 0.0, 0.0], 0.0
    s = t - case["liftoff_s"]
    p = [p0[i] + 0.5 * ACCEL_WORLD[i] * s * s for i in range(3)]
    v = [ACCEL_WORLD[i] * s for i in range(3)]
    return p, v, attitude(yaw0 + YAW_RATE * s, roll), list(ACCEL_WORLD), YAW_RATE


def between(t: float, span) -> bool:
    return span is not None and span[0] <= t < span[1]


def extra_latency_us(faults: dict, u: int, ts: float) -> int:
    if u != 2 or "gnss_c_extra_latency_us" not in faults:
        return 0
    lat = 0
    for start, us in faults["gnss_c_extra_latency_us"]:
        if ts >= start:
            lat = us
    return lat


def gnss_fix(params, mgmt, case, u: int, tm: int):
    """Receiver u's fix measured at tm [us]: (time, position, velocity)."""
    f = case["faults"]
    tp, tv, tq, _, tw = truth(tm * 1e-6, params, case)
    tr = ref.rot(tq)
    k = tm // GNSS_PERIOD_US
    arm = mgmt.gnss_antenna_body_m[u]
    ra = ref.matvec(tr, arm)
    va = ref.matvec(tr, ref.cross([0.0, 0.0, tw], arm))
    pos = [tp[i] + ra[i] + GNSS_BIAS[u][i] + 0.05 * noise(k, 100 + 10 * u + i) for i in range(3)]
    vel = [tv[i] + va[i] + 0.01 * noise(k, 200 + 10 * u + i) for i in range(3)]
    ts = tm * 1e-6
    if u == 1:
        pos[0] += f.get("gnss_b_calibration_offset_m", 0.0)
    if u == 2 and ts >= f.get("gnss_c_jump_s", 1e9):
        pos[0] += 15.0
    if u == 1 and ts >= f.get("gnss_b_ramp_s", 1e9):
        pos[0] += f.get("gnss_b_ramp_mps", 3.0) * (ts - f["gnss_b_ramp_s"])
    if ts >= f.get("gnss_ab_steps_s", 1e9):
        pos[0] += (-1.6, 2.0, 0.0)[u]
    if between(ts, f.get("gnss_common_jitter_s")):
        pos[0] += f["gnss_common_jitter_m"] * (1.0 if k % 2 else -1.0)
    if u == 1 and ts >= f.get("gnss_b_step_s", 1e9):
        pos[0] += f["gnss_b_step_m"]
    if u == 0 and ts >= f.get("gnss_a_pattern_s", 1e9):
        pos[0] += f["gnss_a_offset_m"] + f["gnss_a_spike_m"] * A_SPIKES[k % 5]
        pos[1] += f["gnss_a_north_m"]
    if u == 2 and ts >= f.get("gnss_c_step_s", 1e9):
        pos[0] += f["gnss_c_step_m"]
    if u == 0 and k == f.get("gnss_a_implausible_fix"):
        pos[0] = 1e300
    t = tm
    if u == 1 and k == f.get("gnss_b_out_of_sequence_fix"):
        t = tm - GNSS_PERIOD_US  # the previous fix's time again
    return t, pos, vel


def frames(params: ref.Params, mgmt: mm_ref.MgmtParams, case: dict) -> list[dict]:
    f_ = case["faults"]
    out = []
    gnss_latest = [None] * 3
    gnss_count = [0] * 3
    g0 = params.g0_mps2
    th_a, th_g = mgmt.accel_threshold_mps2, mgmt.gyro_threshold_radps
    for n in range(case["frames"]):
        met = n * FRAME_US
        t = met * 1e-6
        p, v, q, a, w_z = truth(t, params, case)
        r = ref.rot(q)
        rt = ref.transpose(r)
        omega = ref.matvec(rt, [0.0, 0.0, w_z])
        f_cm = ref.matvec(rt, [a[0], a[1], a[2] + g0])
        f = {"tick": n * 10, "met_us": met, "imu_specific_force_mps2": [], "imu_angular_rate_radps": [],
             "imu_valid": [True] * 3, "imu_count": [n + 1] * 3}
        if n == f_.get("ignored_frame"):
            f["met_us"] = met - FRAME_US
        for u in range(3):
            ru = mgmt.imu_mount_body_m[u]
            fu = ref.cross(omega, ref.cross(omega, ru))
            fb = [f_cm[i] + fu[i] + ACCEL_BIAS[u][i] + 1e-3 * noise(n, 10 * u + i) for i in range(3)]
            wb = [omega[i] + GYRO_BIAS[u][i] + 1e-4 * noise(n, 10 * u + 3 + i) for i in range(3)]
            if u == 2 and between(t, f_.get("imu_c_inside_s")):
                fb[0] += 0.9 * th_a
                wb[1] += 0.9 * th_g
            if u == 1 and t >= f_.get("imu_b_accel_step_s", 1e9):
                fb[0] += 1.5 * th_a
            if u == 2 and t >= f_.get("imu_c_gyro_step_s", 1e9):
                wb[0] += 1.1 * th_g
            if u == 2 and n == f_.get("imu_c_gyro_nonfinite_frame"):
                wb[0] = 1e300
            if u == 2 and n in f_.get("imu_c_implausible_list", ()):
                fb[0] = 1e300
            if u == 2 and between(n, f_.get("imu_c_implausible_frames")):
                fb[0] = 1e300
            mu = ref.transpose(ref.rot(ref.qexp(mgmt.imu_misalignment_rad[u])))
            f["imu_specific_force_mps2"] += ref.matvec(mu, fb)
            f["imu_angular_rate_radps"] += ref.matvec(mu, wb)
        if n == f_.get("imu_b_no_sample_frame"):
            f["imu_valid"][1] = False
        if n == f_.get("imu_none_frame"):
            f["imu_valid"] = [False] * 3
        # GNSS: fixes measured at multiples of 100 ms, delivered 50 ms later (plus a fault's
        # extra latency).
        for u in range(3):
            lat = GNSS_LATENCY_US
            tm = met - lat
            if tm < 0 or tm % GNSS_PERIOD_US != 0:
                # A late receiver: find the fix whose delivery is now.
                tm = None
                for cand in range(max(0, met - 400_000) // GNSS_PERIOD_US * GNSS_PERIOD_US, met + 1, GNSS_PERIOD_US):
                    if cand + GNSS_LATENCY_US + extra_latency_us(f_, u, cand * 1e-6) == met:
                        tm = cand
                if tm is None:
                    continue
            elif extra_latency_us(f_, u, tm * 1e-6) != 0:
                tm = None
                for cand in range(max(0, met - 400_000) // GNSS_PERIOD_US * GNSS_PERIOD_US, met + 1, GNSS_PERIOD_US):
                    if cand + GNSS_LATENCY_US + extra_latency_us(f_, u, cand * 1e-6) == met:
                        tm = cand
                if tm is None:
                    continue
            if u == 2 and between(tm * 1e-6, f_.get("gnss_c_dropout_s")):
                continue
            fix = gnss_fix(params, mgmt, case, u, tm)
            if u == 2 and gnss_count[u] == 0 and f_.get("gnss_c_first_fix_future"):
                fix = (met + FRAME_US, fix[1], fix[2])
            gnss_count[u] += 1
            gnss_latest[u] = fix
        f["gnss_position_m"], f["gnss_velocity_mps"] = [], []
        f["gnss_valid"] = [g is not None for g in gnss_latest]
        f["gnss_fix_count"] = list(gnss_count)
        f["gnss_time_met_us"] = [g[0] if g else 0 for g in gnss_latest]
        for g in gnss_latest:
            f["gnss_position_m"] += g[1] if g else [0.0] * 3
            f["gnss_velocity_mps"] += g[2] if g else [0.0] * 3
        # Altimeters: a sample every frame, taken at the frame time.
        f["altimeter_range_m"] = []
        for u in range(3):
            mz = ref.dot(r[2], mgmt.altimeter_mount_body_m[u])
            z = p[2] + mz + ALTIMETER_BIAS[u] + 0.005 * noise(n, 300 + u)
            if n < f_.get("altimeter_b_exact_threshold_frames", 0):
                z = 3.0 + (mgmt.altimeter_threshold_m if u == 1 else 0.0)
            if u == 0 and t >= f_.get("altimeter_a_offset_s", 1e9):
                z += 1.0
            if u == 1 and t >= f_.get("altimeter_b_offset_s", 1e9):
                z += 0.3
            if u == 2 and between(t, f_.get("altimeter_c_nan_s")):
                z = math.nan
            f["altimeter_range_m"].append(max(z, 0.0) if not math.isnan(z) else z)
        f["altimeter_valid"] = [True] * 3
        f["altimeter_count"] = [n + 1] * 3
        f["altimeter_time_met_us"] = [f["met_us"]] * 3
        f["leg_contact"] = [t <= case["liftoff_s"]] * 4 + [False] * 4
        out.append(f)
    return out


def configs() -> dict:
    docs = {}
    for name in ("vehicle", "site", "nav"):
        with open(ROOT / "config" / f"{name}.toml", "rb") as fh:
            docs[name] = tomllib.load(fh)
    return docs


def load_params(case: dict | None = None) -> tuple[ref.Params, mm_ref.MgmtParams, dict]:
    docs = configs()
    docs["nav"]["management"]["enabled"] = True
    for sec, keys in (case or {}).get("nav", {}).items():
        docs["nav"][sec].update(copy.deepcopy(keys))
    params = ref.params_from_config(docs["vehicle"], docs["site"], docs["nav"])
    return params, mm_ref.mgmt_params_from_config(docs["vehicle"], docs["nav"]), docs


def run(params, mgmt, fr, decisions: list | None = None) -> dict:
    nav = mm_ref.ManagedNavFilter(params, mgmt, decisions=decisions)
    nav_records, management, events = [], [], []
    for k, frame in enumerate(fr):
        start = len(decisions) if decisions is not None else 0
        rec, mr = nav.step(frame)
        if decisions is not None:
            for i in range(start, len(decisions)):
                decisions[i] = (k,) + tuple(decisions[i])
        management.append(mr.to_json())
        if k % NAV_RECORD_EVERY == NAV_RECORD_EVERY - 1 or mr.events:
            nav_records.append({"frame": k, "nav_status": rec.nav_status, "fused_met_us": rec.fused_met_us,
                                "counts": rec.counts, "state": rec.state, "covariance": rec.covariance})
        for name, value in mr.events:
            events.append({"frame": k, "event": name, "value": value})
    return {"nav": nav_records, "management": management, "events": events}


def check_margins(name: str, decisions: list) -> None:
    """Section 8.3: no decision within DECISION_MARGIN (relative) of its limit."""
    for k, what, value, limit in decisions:
        if (name, what) in EXACT_BOUNDARIES and value == limit:
            continue
        if not (math.isfinite(value) and math.isfinite(limit)):
            continue
        if abs(value - limit) < DECISION_MARGIN * max(abs(limit), 1e-300):
            raise SystemExit(f"{name}: frame {k}: {what} {value!r} is within {DECISION_MARGIN} of {limit!r}")


def json_safe(x):
    if isinstance(x, float) and not math.isfinite(x):
        return repr(x)  # "nan", "inf": the JSON readers convert them back (load())
    if isinstance(x, (list, tuple)):
        return [json_safe(e) for e in x]
    if isinstance(x, dict):
        return {k: json_safe(v) for k, v in x.items()}
    return x


def generate_case(name: str) -> dict:
    case = CASES[name]
    params, mgmt, _ = load_params(case)
    fr = frames(params, mgmt, case)
    decisions: list = []
    expected = run(params, mgmt, fr, decisions)
    check_margins(name, decisions)
    return {"name": name, "faults": case["faults"], "nav_overrides": case["nav"],
            "params": params.to_dict(), "management": mgmt.to_dict(), "frames": fr,
            "expected": expected}


def generate() -> dict:
    return json_safe({
        "description": "docs/nav.md section 12.9: measurement management reference vector "
                       "(make_reference_vector_mm.py)",
        "agreement": "management records exactly; filter records as docs/nav.md section 8.3",
        "cases": [generate_case(n) for n in CASES],
    })


def load(path: Path = OUT) -> dict:
    """The committed vector with "nan" / "inf" strings back as floats."""
    def back(x):
        if isinstance(x, str) and x in ("nan", "inf", "-inf"):
            return float(x)
        if isinstance(x, list):
            return [back(e) for e in x]
        if isinstance(x, dict):
            return {k: back(v) for k, v in x.items()}
        return x

    return back(json.loads(path.read_text(encoding="utf-8")))


def text(vector: dict) -> str:
    return json.dumps(vector, separators=(",", ":")) + "\n"


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--check", action="store_true", help="fail if the committed file differs")
    args = ap.parse_args()
    out = text(generate())
    if args.check:
        if OUT.read_text(encoding="utf-8") != out:
            print(f"{OUT} is stale: run python3 tools/nav/make_reference_vector_mm.py", file=sys.stderr)
            return 1
        return 0
    OUT.write_text(out, encoding="utf-8")
    print(f"wrote {OUT.relative_to(ROOT)}: {', '.join(CASES)}", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
