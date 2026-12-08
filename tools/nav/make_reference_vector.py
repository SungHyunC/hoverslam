#!/usr/bin/env python3
"""Generates interface/nav/reference_vector.json (docs/nav.md section 11.1).

A synthetic 10.5 s scenario exercises every path of the navigation filter
(the event list is in docs/nav.md section 11.1): every NavStatus, alignment with
a restart, ZUPTs on the pad (also while the vehicle rocks about its base), late,
off-grid and replaced measurements, every gate rejection and altimeter skip, a
GNSS outage, a frame gap, a stale frame, a GNSS jump that forces a reset and an
IMU hold that makes the filter INVALID until a confirmed reset. Its sensor
frames are synthesized from an analytic truth at 1 kHz, with IMU, GNSS and
altimeter biases and deterministic noise (no library RNG, only IEEE
arithmetic), and run through the reference filter (hs_nav_ref.py). The vector embeds the frames, the parameters and the
expected output, so implementations need nothing else.

    python3 tools/nav/make_reference_vector.py            # rewrite the file
    python3 tools/nav/make_reference_vector.py --check    # compare, exit 1 if stale
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import tomllib
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import hs_nav_ref as ref  # noqa: E402

ROOT = HERE.parent.parent
OUT = ROOT / "interface" / "nav" / "reference_vector.json"

FRAMES = 1050  # 10.5 s at 100 Hz (before the frame gap and the stale frame)
PHYSICS_HZ = 1000
DIVIDER = 10
GNSS_PERIOD_US = 100_000
GNSS_LATENCY_US = 50_000
LIFTOFF_S = 2.0
ACCEL_WORLD = [0.4, 0.3, 1.2]  # [m/s^2] after liftoff
RATE_BODY = [0.02, -0.015, 0.01]  # [rad/s] after liftoff
# Tilt manoeuvre: extra body-x rate [rad/s] over [start, end) s; beyond 30 deg in between.
TILT_RATE = [(3.3, 4.1, 0.8), (4.1, 4.9, -0.8)]
INITIAL_RPY = [0.01, -0.004, 0.01]  # [rad] roll, pitch, yaw of the truth on the pad
# Rocking on the pad over [start, end) us, one period: the base center rests while
# the CoM swings about it, body rate ROCK_RATE_RADPS x sin(2 pi (t - start) / (end -
# start)) about a fixed horizontal body axis (section 5.4: ZUPTs at the base center).
ROCK_US = (1_210_000, 1_390_000)
ROCK_RATE_RADPS = 0.005
ROCK_AXIS_BODY = [0.8, -0.6, 0.0]
ACCEL_BIAS = [2.0e-4, -1.0e-4, 3.0e-4]
GYRO_BIAS = [2.0e-5, -1.0e-5, 1.0e-5]
GNSS_POSITION_BIAS = [0.3, -0.2, 0.4]  # [m] in every fix: the receiver's bias (section 5.1)
ALTIMETER_BIAS = 0.015  # [m] in every range: the altimeter's bias (section 5.3)

# Events, by frame number n (met = n x 10 ms) or GNSS measurement time [us].
# UNINITIALIZED; restart; a 3-frame hold over the 5th GNSS rejection; a hold -> INVALID
IMU_INVALID_FRAMES = {0, 20} | {574, 575, 576} | set(range(870, 882))
IMU_SPIKE_FRAME = 140  # +8 m/s^2 east for one frame on the pad: ZUPT rejections
IMU_SPIKE_MPS2 = [8.0, 0.0, 0.0]
ALTIMETER_DROPOUT_FRAMES = {350, 351, 352}
ALTIMETER_RANGE = {130: 150.0}  # beyond max_range_m: skipped
ALTIMETER_OUTLIER = {250: 5.0}  # [m] added: rejected by the gate
ALTIMETER_LATE_FRAME = 300  # time stamp 80 ms old: late
ALTIMETER_REPLACE_FRAME = 302  # same time as frame 301's sample: replaces it
GNSS_VELOCITY_OUTLIER = {2_300_000: [1.0, 0.0, 0.0]}  # [m/s] added: velocity rejected
GNSS_POSITION_OUTLIER = {2_800_000: [15.0, 0.0, 0.0]}  # [m] added: position rejected
GNSS_LATE = {3_000_000: 80_000}  # measurement time -> latency: older than the buffer
GNSS_OFF_BOUNDARY = {3_100_000: 5_000}  # time stamp moved off the frame grid: late
GNSS_REPLACED = 3_200_000  # delivered twice (30 and 50 ms): the first is replaced
GNSS_OUTAGE_US = (3_500_000, 4_700_000)  # fixes measured in [a, b] are not delivered
# Receiver jumps [from, to] measurement time -> offset [m] (section 7.4):
# 5 rejections with the IMU held at the 5th (no reset); a transient jump the
# filter resets to and the altimeter refuses; a permanent jump.
GNSS_JUMPS = [
    (5_300_000, 5_700_000, [15.0, 0.0, 0.0]),
    (6_500_000, 7_000_000, [15.0, 0.0, 8.0]),
    (9_500_000, 10**12, [15.0, 0.0, 8.0]),
]
ALTIMETER_FAULT = (770, 829, 8.0)  # frames [a, b]: range + 8 m with a healthy receiver
GAP_FRAMES = {510, 511}  # never sent: the fix measured at 5.1 s is late
STALE_AFTER_FRAME = 515  # followed by a copy of frame 514: ignored
COVARIANCE_EVERY = 1  # every expected record carries the covariance
BOUNDARY_MARGIN = 1e-6  # relative distance of every decision from its limit (section 8.3)

TOLERANCE = {
    "state_relative": 1e-9,
    "quaternion_absolute": 1e-9,
    "covariance_relative": 1e-9,
}


def fnv1a64(data: bytes) -> int:
    h = 0xCBF29CE484222325
    for b in data:
        h ^= b
        h = (h * 0x100000001B3) & 0xFFFFFFFFFFFFFFFF
    return h


def config_hash(path: Path) -> str:
    data = path.read_bytes().replace(b"\r\n", b"\n")
    return f"0x{fnv1a64(data):016X}"


class Noise:
    """xorshift64* uniforms; Gaussian as the sum of 12 uniforms minus 6."""

    def __init__(self, seed: int) -> None:
        self.s = seed & 0xFFFFFFFFFFFFFFFF or 1

    def uniform(self) -> float:
        s = self.s
        s ^= s >> 12
        s ^= (s << 25) & 0xFFFFFFFFFFFFFFFF
        s ^= s >> 27
        self.s = s
        return ((s * 0x2545F4914F6CDD1D) & 0xFFFFFFFFFFFFFFFF >> 11) / float(1 << 53)

    def gauss(self) -> float:
        t = 0.0
        for _ in range(12):
            t += self.uniform()
        return t - 6.0


def load_params() -> ref.Params:
    def load(name: str) -> dict:
        with open(ROOT / "config" / name, "rb") as f:
            return tomllib.load(f)

    return ref.params_from_config(load("vehicle.toml"), load("site.toml"), load("nav.toml"))


def quat_from_rpy(r: float, p: float, y: float) -> list:
    qx = [math.cos(0.5 * r), math.sin(0.5 * r), 0.0, 0.0]
    qy = [math.cos(0.5 * p), 0.0, math.sin(0.5 * p), 0.0]
    qz = [math.cos(0.5 * y), 0.0, 0.0, math.sin(0.5 * y)]
    return ref.qnormalize(ref.qmul(ref.qmul(qz, qy), qx))


def body_rate(t_s: float) -> list:
    if t_s < LIFTOFF_S:
        return [0.0, 0.0, 0.0]
    w = list(RATE_BODY)
    for a, b, r in TILT_RATE:
        if a <= t_s < b:
            w[0] += r
    return w


def rocking(t_us: int) -> tuple[list, list]:
    """Body rate [rad/s] and its derivative [rad/s^2] on the pad."""
    a, b = ROCK_US
    if not a <= t_us < b:
        return [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]
    k = 2.0 * math.pi / ((b - a) * 1e-6)
    phase = k * ((t_us - a) * 1e-6)
    s = ROCK_RATE_RADPS * math.sin(phase)
    c = ROCK_RATE_RADPS * k * math.cos(phase)
    return [s * e for e in ROCK_AXIS_BODY], [c * e for e in ROCK_AXIS_BODY]


def synthesize(params: ref.Params) -> list[dict]:
    """Sensor frames from an analytic truth (docs/icd.md section 6.2 timing)."""
    noise = Noise(0x5EED_0F_4A7)
    dt = 1.0 / PHYSICS_HZ
    g0 = params.g0_mps2
    q = quat_from_rpy(*INITIAL_RPY)
    lever = ref.matvec(ref.rot(q), [0.0, 0.0, params.com_height_above_base_m])
    p = [params.launch_pad_position_m[i] + lever[i] for i in range(3)]
    v = [0.0, 0.0, 0.0]
    sigma_f = params.accel_noise_density_mps2_rthz * math.sqrt(PHYSICS_HZ / DIVIDER)
    sigma_w = params.gyro_noise_density_radps_rthz * math.sqrt(PHYSICS_HZ / DIVIDER)

    deliveries = {}  # delivery time -> list of (measurement time, position, velocity)
    gnss = {"count": 0, "time": 0, "pos": [0.0] * 3, "vel": [0.0] * 3, "valid": False}
    frames = []
    alt = {"count": 0, "time": 0, "range": 0.0, "valid": False}
    sum_f = [0.0] * 3
    sum_w = [0.0] * 3

    def schedule(t_meas, t_stamp, latency, pos, vel):
        deliveries.setdefault(t_meas + latency, []).append((t_stamp, pos, vel))

    for tick in range(FRAMES * DIVIDER + 1):
        t_us = tick * (1_000_000 // PHYSICS_HZ)
        t_s = t_us * 1e-6
        flying = t_s >= LIFTOFF_S
        r = ref.rot(q)
        if flying:
            a = list(ACCEL_WORLD)
            w = body_rate(t_s)
        else:
            # On the pad the base center rests and the CoM is com_height above it
            # along body z: rocking moves the CoM on an arc about the base center.
            w, w_dot = rocking(t_us)
            arm = [0.0, 0.0, params.com_height_above_base_m]
            lever = ref.matvec(r, arm)
            p = [params.launch_pad_position_m[i] + lever[i] for i in range(3)]
            wxr = ref.cross(w, arm)
            v = ref.matvec(r, wxr)
            tangential = ref.cross(w_dot, arm)
            centripetal = ref.cross(w, wxr)
            a = ref.matvec(r, [tangential[i] + centripetal[i] for i in range(3)])

        # GNSS measurement epochs: truth at the antenna, delivered after the latency.
        if t_us % GNSS_PERIOD_US == 0 and t_us > 0:
            ant = ref.matvec(r, params.gnss_antenna_body_m)
            ant_v = ref.matvec(r, ref.cross(w, params.gnss_antenna_body_m))
            pos = [p[i] + ant[i] + GNSS_POSITION_BIAS[i] + params.gnss_position_sigma_m[i] * noise.gauss()
                   for i in range(3)]
            vel = [v[i] + ant_v[i] + params.gnss_velocity_sigma_mps * noise.gauss() for i in range(3)]
            for i in range(3):
                pos[i] += GNSS_POSITION_OUTLIER.get(t_us, [0.0] * 3)[i]
                vel[i] += GNSS_VELOCITY_OUTLIER.get(t_us, [0.0] * 3)[i]
                for j0, j1, jump in GNSS_JUMPS:
                    if j0 <= t_us <= j1:
                        pos[i] += jump[i]
            if GNSS_OUTAGE_US[0] <= t_us <= GNSS_OUTAGE_US[1]:
                pass
            elif t_us in GNSS_LATE:
                schedule(t_us, t_us, GNSS_LATE[t_us], pos, vel)
            elif t_us in GNSS_OFF_BOUNDARY:
                schedule(t_us, t_us + GNSS_OFF_BOUNDARY[t_us], GNSS_LATENCY_US, pos, vel)
            elif t_us == GNSS_REPLACED:
                first = [pos[i] + params.gnss_position_sigma_m[i] * noise.gauss() for i in range(3)]
                schedule(t_us, t_us, 30_000, first, vel)
                schedule(t_us, t_us, GNSS_LATENCY_US, pos, vel)
            else:
                schedule(t_us, t_us, GNSS_LATENCY_US, pos, vel)

        if tick % DIVIDER == 0:
            n = tick // DIVIDER
            if n > 0:
                f_mean = [sum_f[i] / DIVIDER + ACCEL_BIAS[i] + sigma_f * noise.gauss() for i in range(3)]
                w_mean = [sum_w[i] / DIVIDER + GYRO_BIAS[i] + sigma_w * noise.gauss() for i in range(3)]
            else:
                f_mean = ref.matvec(ref.transpose(r), [0.0, 0.0, g0])
                w_mean = [0.0, 0.0, 0.0]
            if n == IMU_SPIKE_FRAME:
                spike = ref.matvec(ref.transpose(r), IMU_SPIKE_MPS2)
                f_mean = [f_mean[i] + spike[i] for i in range(3)]
            sum_f = [0.0] * 3
            sum_w = [0.0] * 3
            imu_valid = n not in IMU_INVALID_FRAMES
            if not imu_valid:
                f_mean = [0.0, 0.0, 0.0]
                w_mean = [0.0, 0.0, 0.0]
            for t_stamp, pos, vel in deliveries.pop(t_us, []):
                gnss = {"count": gnss["count"] + 1, "time": t_stamp, "pos": pos, "vel": vel, "valid": True}
            mount = ref.matvec(r, params.altimeter_mount_body_m)
            rng = (p[2] + mount[2]) / r[2][2] + ALTIMETER_BIAS + params.altimeter_sigma_m * noise.gauss()
            rng = max(rng, 0.0) + ALTIMETER_OUTLIER.get(n, 0.0)
            if ALTIMETER_FAULT[0] <= n <= ALTIMETER_FAULT[1]:
                rng += ALTIMETER_FAULT[2]
            rng = ALTIMETER_RANGE.get(n, rng)
            if n in ALTIMETER_DROPOUT_FRAMES:
                alt = dict(alt, valid=False)
            else:
                stamp = t_us
                if n == ALTIMETER_LATE_FRAME:
                    stamp = t_us - 80_000
                elif n == ALTIMETER_REPLACE_FRAME:
                    stamp = t_us - 10_000
                alt = {"count": alt["count"] + 1, "time": stamp, "range": rng, "valid": True}
            frame = {
                "tick": tick,
                "met_us": t_us,
                "imu_valid": imu_valid,
                "imu_specific_force_mps2": f_mean,
                "imu_angular_rate_radps": w_mean,
                "gnss_position_m": gnss["pos"],
                "gnss_velocity_mps": gnss["vel"],
                "gnss_valid": gnss["valid"],
                "gnss_fix_count": gnss["count"],
                "gnss_time_met_us": gnss["time"],
                "altimeter_range_m": alt["range"],
                "altimeter_valid": alt["valid"],
                "altimeter_count": alt["count"],
                "altimeter_time_met_us": alt["time"],
            }
            if n not in GAP_FRAMES:
                frames.append(frame)
            if n == STALE_AFTER_FRAME:
                frames.append(dict(frames[-2]))
            if n == FRAMES - 1:
                break

        # Truth over the next physics step: IMU accumulates the step's values.
        f_body = ref.matvec(ref.transpose(r), [a[0], a[1], a[2] + g0])
        for i in range(3):
            sum_f[i] += f_body[i]
            sum_w[i] += w[i]
        q = ref.qnormalize(ref.qmul(q, ref.qexp([w[0] * dt, w[1] * dt, w[2] * dt])))
        p = [p[i] + v[i] * dt + 0.5 * a[i] * dt * dt for i in range(3)]
        v = [v[i] + a[i] * dt for i in range(3)]
    return frames


def check_boundaries(trace: list) -> None:
    """Section 8.3: no decision of the vector within BOUNDARY_MARGIN of its limit."""
    for name, value, limit in trace:
        if abs(value - limit) <= BOUNDARY_MARGIN * max(1.0, abs(limit)):
            raise SystemExit(f"decision '{name}' sits on its boundary: {value!r} vs {limit!r}")


def build() -> dict:
    params = load_params()
    frames = synthesize(params)
    trace = []
    records = ref.run(params, frames, trace)
    check_boundaries(trace)
    expected = []
    for i, rec in enumerate(records):
        e = {
            "tick": rec.tick,
            "met_us": rec.met_us,
            "nav_status": rec.nav_status,
            "fused_met_us": rec.fused_met_us,
            "state": rec.state,
            "counts": rec.counts,
        }
        if i % COVARIANCE_EVERY == COVARIANCE_EVERY - 1 or i == len(records) - 1:
            e["covariance"] = rec.covariance
        expected.append(e)
    return {
        "format": "hoverslam-nav-reference",
        "version": 1,
        "spec": "docs/nav.md",
        "generator": "tools/nav/make_reference_vector.py",
        "description": (
            "Synthetic 10.5 s pad alignment, ZUPT and lift-off exercising every path of "
            "docs/nav.md: see section 11.1 for the event list."
        ),
        "config_hashes": {
            "vehicle": config_hash(ROOT / "config" / "vehicle.toml"),
            "site": config_hash(ROOT / "config" / "site.toml"),
            "nav": config_hash(ROOT / "config" / "nav.toml"),
        },
        "tolerance": TOLERANCE,
        "params": params.to_dict(),
        "frames": frames,
        "expected": expected,
    }


def dumps(doc: dict) -> str:
    """JSON with one frame or record per line (diffable, exact float repr)."""
    head = {k: v for k, v in doc.items() if k not in ("frames", "expected")}
    out = json.dumps(head, indent=2)[:-2]
    for key in ("frames", "expected"):
        out += f',\n  "{key}": [\n'
        out += ",\n".join("    " + json.dumps(x, separators=(",", ":")) for x in doc[key])
        out += "\n  ]"
    return out + "\n}\n"


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--check", action="store_true", help="fail if the committed file differs")
    args = ap.parse_args()
    doc = build()
    text = dumps(doc)
    if args.check:
        if not OUT.exists() or OUT.read_text(encoding="utf-8") != text:
            print(f"{OUT.relative_to(ROOT)} is stale: run {Path(__file__).relative_to(ROOT)}")
            return 1
        print(f"{OUT.relative_to(ROOT)} is up to date")
        return 0
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(text, encoding="utf-8", newline="\n")
    print(f"wrote {OUT.relative_to(ROOT)}: {len(doc['frames'])} frames")
    return 0


if __name__ == "__main__":
    sys.exit(main())
