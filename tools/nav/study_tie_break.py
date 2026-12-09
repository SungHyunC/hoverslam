#!/usr/bin/env python3
"""The tie-break study of docs/nav.md section 12.11: wrong isolations on a slow second fault.

Receiver C is isolated by a 15 m east jump at 7 s; then receiver B ramps east at 0.1 m/s from
9 s. Fix noise is the specification's, N(0, [0.5, 0.5, 1.0]) m per fix and N(0, 0.05) m/s,
independent per receiver; the vehicle lifts off at 4 s, climbs to 10 m and hovers. A wrong
isolation is receiver A isolated (A is healthy). The study is not a CI test (about half a
minute per seed); its result is quoted in docs/nav.md section 12.11.

With --c1 it flies catalogue case C1 of docs/fdir.md instead: no jump and no ramp, every
receiver drifting east together at 0.05 m/s from 9 s, and reports when monitor bit 0 sets and
how the drift splits between the position error and b_p (fdir.md section 3.7).

    python3 tools/nav/study_tie_break.py --seeds 20 --duration 60
    python3 tools/nav/study_tie_break.py --c1 --seeds 5 --duration 70
"""

from __future__ import annotations

import argparse
import math
import random
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import hs_nav_ref as ref  # noqa: E402
import make_reference_vector_mm as gen  # noqa: E402
import mm_ref  # noqa: E402

FRAME_US = 10_000
GNSS_PERIOD_US = 100_000
GNSS_LATENCY_US = 50_000


def truth(t: float, params: ref.Params):
    """Pad until 4 s; 1 m/s^2 up for 2 s, 2 m/s for 3 s, -1 m/s^2 for 2 s; hover at 10 m."""
    p0 = list(params.launch_pad_position_m)
    p0[2] += params.com_height_above_base_m
    s = t - 4.0
    if s <= 0.0:
        h, v, a = 0.0, 0.0, 0.0
    elif s <= 2.0:
        h, v, a = 0.5 * s * s, s, 1.0
    elif s <= 5.0:
        h, v, a = 2.0 + 2.0 * (s - 2.0), 2.0, 0.0
    elif s <= 7.0:
        u = s - 5.0
        h, v, a = 8.0 + 2.0 * u - 0.5 * u * u, 2.0 - u, -1.0
    else:
        h, v, a = 10.0, 0.0, 0.0
    return [p0[0], p0[1], p0[2] + h], [0.0, 0.0, v], a


def frames(params, mgmt, seed: int, duration_s: float, ramp_mps: float, common_mps: float = 0.0):
    rng = random.Random(seed)
    yaw = params.initial_yaw_rad
    q = [math.cos(0.5 * yaw), 0.0, 0.0, math.sin(0.5 * yaw)]
    r = ref.rot(q)
    rt = ref.transpose(r)
    g0 = params.g0_mps2
    sig = mgmt.gnss_position_sigma_m
    bias = [[rng.gauss(0.0, s) for s in mgmt.gnss_position_bias_sigma_m] for _ in range(3)]
    latest, count = [None] * 3, [0] * 3
    for n in range(int(round(duration_s * 1e6 / FRAME_US))):
        met = n * FRAME_US
        t = met * 1e-6
        p, v, a = truth(t, params)
        f_cm = ref.matvec(rt, [0.0, 0.0, a + g0])
        f = {"tick": n * 10, "met_us": met, "imu_specific_force_mps2": [], "imu_angular_rate_radps": [],
             "imu_valid": [True] * 3, "imu_count": [n + 1] * 3}
        for u in range(3):
            f["imu_specific_force_mps2"] += [f_cm[i] + rng.gauss(0.0, 0.01) for i in range(3)]
            f["imu_angular_rate_radps"] += [rng.gauss(0.0, 0.001) for _ in range(3)]
        if met >= GNSS_LATENCY_US and (met - GNSS_LATENCY_US) % GNSS_PERIOD_US == 0:
            tm = met - GNSS_LATENCY_US
            tp, tv, _ = truth(tm * 1e-6, params)
            ts = tm * 1e-6
            for u in range(3):
                ra = ref.matvec(r, mgmt.gnss_antenna_body_m[u])
                pos = [tp[i] + ra[i] + bias[u][i] + rng.gauss(0.0, sig[i]) for i in range(3)]
                vel = [tv[i] + rng.gauss(0.0, mgmt.gnss_velocity_sigma_mps) for i in range(3)]
                if common_mps:
                    pos[0] += common_mps * max(0.0, ts - 9.0)
                elif u == 2 and ts >= 7.0:
                    pos[0] += 15.0
                if u == 1 and ts >= 9.0:
                    pos[0] += ramp_mps * (ts - 9.0)
                count[u] += 1
                latest[u] = (tm, pos, vel)
        f["gnss_valid"] = [x is not None for x in latest]
        f["gnss_fix_count"] = list(count)
        f["gnss_time_met_us"] = [x[0] if x else 0 for x in latest]
        f["gnss_position_m"] = [e for x in latest for e in (x[1] if x else [0.0] * 3)]
        f["gnss_velocity_mps"] = [e for x in latest for e in (x[2] if x else [0.0] * 3)]
        f["altimeter_range_m"] = [p[2] + ref.dot(r[2], mgmt.altimeter_mount_body_m[u]) + rng.gauss(0.0, 0.02)
                                  for u in range(3)]
        f["altimeter_valid"] = [True] * 3
        f["altimeter_count"] = [n + 1] * 3
        f["altimeter_time_met_us"] = [met] * 3
        yield f


def run_seed(params, mgmt, seed: int, duration_s: float, ramp_mps: float) -> dict:
    nav = mm_ref.ManagedNavFilter(params, mgmt)
    isolated, disagree_frames, first_miscompare = {}, 0, None
    for f in frames(params, mgmt, seed, duration_s, ramp_mps):
        _, mr = nav.step(f)
        for name, value in mr.events:
            if name == "SENSOR_ISOLATED" and value // 10 % 10 == mm_ref.KIND_GNSS:
                isolated[value % 10] = (f["met_us"] * 1e-6, value // 100)
        if mr.set_status[1] == mm_ref.DUPLEX_DISAGREE:
            disagree_frames += 1
            if first_miscompare is None:
                first_miscompare = f["met_us"] * 1e-6
    return {"seed": seed, "isolated": isolated, "disagree_s": disagree_frames * FRAME_US * 1e-6,
            "first_disagree_s": first_miscompare}


def run_c1(params, mgmt, seed: int, duration_s: float) -> str:
    nav = mm_ref.ManagedNavFilter(params, mgmt)
    flagged = None
    for f in frames(params, mgmt, seed, duration_s, 0.0, common_mps=0.05):
        rec, mr = nav.step(f)
        if flagged is None and mr.monitor_flags & mm_ref.GNSS_BIAS_FLAG:
            flagged = f["met_us"] * 1e-6
    t = duration_s
    tp, _, _ = truth(t, params)
    drift = 0.05 * (t - 9.0)
    err = rec.state[0] - tp[0]
    when = "never" if flagged is None else f"at {flagged:.1f} s ({flagged - 9.0:.1f} s after onset)"
    return (f"seed {seed:2d}: bit 0 {when}; at {t:.0f} s drift {drift:.2f} m, position error "
            f"{err:+.2f} m, b_p,E {rec.state[16]:+.2f} m")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--seeds", type=int, default=20)
    ap.add_argument("--duration", type=float, default=60.0, help="[s] per flight")
    ap.add_argument("--ramp", type=float, default=0.1, help="[m/s] receiver B's east ramp")
    ap.add_argument("--c1", action="store_true", help="fly catalogue case C1 (common drift) instead")
    args = ap.parse_args()
    params, mgmt, _ = gen.load_params()
    if args.c1:
        for seed in range(args.seeds):
            print(run_c1(params, mgmt, seed, args.duration), flush=True)
        return 0
    wrong = 0
    for seed in range(args.seeds):
        r = run_seed(params, mgmt, seed, args.duration, args.ramp)
        if 0 in r["isolated"]:
            wrong += 1
        iso = ", ".join(f"{'ABC'[u]} at {t:.1f} s (reason {why})" for u, (t, why) in sorted(r["isolated"].items()))
        first = "-" if r["first_disagree_s"] is None else f"{r['first_disagree_s']:.1f} s"
        print(f"seed {seed:2d}: isolated {iso}; DUPLEX_DISAGREE {r['disagree_s']:.1f} s, first at {first}",
              flush=True)
    print(f"wrong isolations (receiver A): {wrong} of {args.seeds}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
