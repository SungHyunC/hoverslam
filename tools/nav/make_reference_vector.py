#!/usr/bin/env python3
"""Generates interface/nav/reference_vector.json (docs/nav.md section 11).

A synthetic 3 s scenario exercises every path of the navigation filter:
alignment with a restart, an IMU dropout after initialization, GNSS fixes
with the 50 ms latency and a lever arm, a GNSS outlier the gate rejects, an
altimeter that is skipped on the pad, accepted in flight and drops out for a
few samples. Its sensor frames are synthesized from an analytic truth at
1 kHz, with deterministic noise (no library RNG, only IEEE arithmetic), and
run through the reference filter (hs_nav_ref.py). The vector embeds the frames,
the parameters and the expected output, so implementations need nothing else.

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

FRAMES = 300  # 3 s at 100 Hz
PHYSICS_HZ = 1000
DIVIDER = 10
GNSS_PERIOD_US = 100_000
GNSS_LATENCY_US = 50_000
LIFTOFF_S = 1.5
ACCEL_WORLD = [0.4, 0.3, 1.2]  # [m/s^2] after liftoff
RATE_BODY = [0.02, -0.015, 0.01]  # [rad/s] after liftoff
INITIAL_RPY = [0.01, -0.004, 0.01]  # [rad] roll, pitch, yaw of the truth on the pad
ACCEL_BIAS = [2.0e-4, -1.0e-4, 3.0e-4]
GYRO_BIAS = [2.0e-5, -1.0e-5, 1.0e-5]
IMU_INVALID_FRAMES = (20, 200)  # restarts alignment; held sample after init
GNSS_OUTLIER_TIME_US = 2_500_000
GNSS_OUTLIER_M = [15.0, 0.0, 0.0]
ALTIMETER_DROPOUT_FRAMES = range(250, 253)
COVARIANCE_EVERY = 25  # frames that carry the expected covariance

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

    fixes = {}  # measurement time -> (position, velocity)
    gnss = {"count": 0, "time": 0, "pos": [0.0] * 3, "vel": [0.0] * 3, "valid": False}
    frames = []
    alt_count = 0
    sum_f = [0.0] * 3
    sum_w = [0.0] * 3
    for tick in range(FRAMES * DIVIDER + 1):
        t_us = tick * (1_000_000 // PHYSICS_HZ)
        flying = t_us >= LIFTOFF_S * 1e6
        a = list(ACCEL_WORLD) if flying else [0.0, 0.0, 0.0]
        w = list(RATE_BODY) if flying else [0.0, 0.0, 0.0]
        r = ref.rot(q)

        # GNSS measurement epochs: truth at the antenna, delivered after the latency.
        if t_us % GNSS_PERIOD_US == 0 and t_us > 0:
            ant = ref.matvec(r, params.gnss_antenna_body_m)
            ant_v = ref.matvec(r, ref.cross(w, params.gnss_antenna_body_m))
            pos = [p[i] + ant[i] + params.gnss_position_sigma_m[i] * noise.gauss() for i in range(3)]
            vel = [v[i] + ant_v[i] + params.gnss_velocity_sigma_mps * noise.gauss() for i in range(3)]
            if t_us == GNSS_OUTLIER_TIME_US:
                pos = [pos[i] + GNSS_OUTLIER_M[i] for i in range(3)]
            fixes[t_us] = (pos, vel)

        if tick % DIVIDER == 0:
            n = tick // DIVIDER
            if n > 0:
                f_mean = [sum_f[i] / DIVIDER + ACCEL_BIAS[i] + sigma_f * noise.gauss() for i in range(3)]
                w_mean = [sum_w[i] / DIVIDER + GYRO_BIAS[i] + sigma_w * noise.gauss() for i in range(3)]
            else:
                f_mean = ref.matvec(ref.transpose(r), [0.0, 0.0, g0])
                w_mean = [0.0, 0.0, 0.0]
            sum_f = [0.0] * 3
            sum_w = [0.0] * 3
            imu_valid = n not in IMU_INVALID_FRAMES
            if not imu_valid:
                f_mean = [0.0, 0.0, 0.0]
                w_mean = [0.0, 0.0, 0.0]
            due = t_us - GNSS_LATENCY_US
            if due in fixes:
                pos, vel = fixes.pop(due)
                gnss = {"count": gnss["count"] + 1, "time": due, "pos": pos, "vel": vel, "valid": True}
            alt_count += 1
            mount = ref.matvec(r, params.altimeter_mount_body_m)
            rng = (p[2] + mount[2]) / r[2][2] + params.altimeter_sigma_m * noise.gauss()
            frames.append(
                {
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
                    "altimeter_range_m": rng,
                    "altimeter_valid": n not in ALTIMETER_DROPOUT_FRAMES,
                    "altimeter_count": alt_count,
                    "altimeter_time_met_us": t_us,
                }
            )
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


def build() -> dict:
    params = load_params()
    frames = synthesize(params)
    records = ref.run(params, frames)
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
            "Synthetic 3 s pad alignment and lift-off: alignment restart at frame 20, "
            "IMU dropout at frame 200, GNSS outlier measured at 2.5 s, altimeter dropout "
            "at frames 250-252."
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
    text = dumps(build())
    if args.check:
        if not OUT.exists() or OUT.read_text(encoding="utf-8") != text:
            print(f"{OUT.relative_to(ROOT)} is stale: run {Path(__file__).relative_to(ROOT)}")
            return 1
        print(f"{OUT.relative_to(ROOT)} is up to date")
        return 0
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(text, encoding="utf-8", newline="\n")
    print(f"wrote {OUT.relative_to(ROOT)}: {FRAMES} frames")
    return 0


if __name__ == "__main__":
    sys.exit(main())
