"""Reference implementation of the hoverslam navigation filter (docs/nav.md).

Pure Python, double precision, no third-party packages. It exists to pin down
docs/nav.md: the C++ filter in fsw and the Rust filter used for replay must
reproduce its output for interface/nav/reference_vector.json within the
tolerances of docs/nav.md section 8. It is written for clarity, not speed, and
follows the specification's order of operations step by step; section numbers
in the comments refer to docs/nav.md.

Every sum over an index starts from 0.0 and adds the terms in ascending index
order with plain `+=` (never `sum()`, which compensates since Python 3.12), so
the arithmetic is the one the specification prescribes (section 8.1). Every
square root, sine, cosine and atan2 of the filter, and every division whose
divisor an input can make zero, goes through the ieee_* helpers below, so that
an extreme but finite input gives the IEEE 754 result (NaN or an infinity) as
in C++ and Rust instead of a Python exception or a NaN of Python's own.

The one concession to speed: the large matrix products skip the terms whose
factor is a structural zero of F, H, the reset Jacobian G or I - KH, and only
when both factors are finite. Every skipped term is then exactly ±0, which
does not change a sum that starts from 0.0, so each product is bit-identical
to the full sum (see matmul).
"""

from __future__ import annotations

import functools
import math
from dataclasses import dataclass, field
from itertools import chain

# NavStatus values (interface/messages.toml).
UNINITIALIZED = 0
ALIGNING = 1
NOMINAL = 2
DEGRADED = 3
INVALID = 4

# Error-state layout (section 2).
N = 19
P_ = 0  # position
V_ = 3  # velocity
TH = 6  # attitude
BA = 9  # accelerometer bias
BG = 12  # gyro bias
BP = 15  # GNSS position bias
BH = 18  # altimeter range bias
STATE_NUMBERS = 20  # the nominal state (q has 4 numbers, its error 3)
COVARIANCE_ENTRIES = N * (N + 1) // 2  # the upper triangle with the diagonal

# Counter indices (section 6.4) in the order of TelemetryState and NavRecord.
GNSS_POS_ACCEPTED = 0
GNSS_POS_REJECTED = 1
GNSS_VEL_ACCEPTED = 2
GNSS_VEL_REJECTED = 3
ALT_ACCEPTED = 4
ALT_REJECTED = 5
GNSS_LATE = 6
ALT_LATE = 7
ZUPT_ACCEPTED = 8
ZUPT_REJECTED = 9
NAV_RESETS = 10
COUNTS = 11

EXP_SMALL_ANGLE_RAD = 1e-6
FRAME_PERIOD_US = 10_000  # fsw_rate_divider / physics_rate_hz (docs/icd.md section 3)


# --------------------------------------------------------------------------
# IEEE 754 binary64 results where Python raises or makes a NaN of its own
# instead (section 8.1). For every other argument they return exactly what
# math and `/` return. An invalid operation gives INVALID_NAN, the NaN the
# hardware gives it (here the result of inf - inf), as C++ and Rust get it, and
# a NaN argument passes through, so that the outputs stay bit-identical on one
# platform.
# --------------------------------------------------------------------------

INVALID_NAN = math.inf - math.inf


def ieee_sqrt(x: float) -> float:
    """sqrt(x); INVALID_NAN for x < 0 (math.sqrt raises ValueError)."""
    return INVALID_NAN if x < 0.0 else math.sqrt(x)


def ieee_sin(x: float) -> float:
    """sin(x); INVALID_NAN for an infinity (math.sin raises ValueError)."""
    return INVALID_NAN if math.isinf(x) else math.sin(x)


def ieee_cos(x: float) -> float:
    """cos(x); INVALID_NAN for an infinity (math.cos raises ValueError)."""
    return INVALID_NAN if math.isinf(x) else math.cos(x)


def ieee_atan2(y: float, x: float) -> float:
    """atan2(y, x); for a NaN argument that NaN, x's first, as glibc returns it (math.atan2 makes a NaN of its own)."""
    if math.isnan(x):
        return x
    if math.isnan(y):
        return y
    return math.atan2(y, x)


def ieee_div(a: float, b: float) -> float:
    """a / b; for b = ±0 a signed infinity, or INVALID_NAN for 0 / 0 (Python raises ZeroDivisionError)."""
    if b != 0.0:
        return a / b
    if math.isnan(a):
        return a
    if a == 0.0:
        return INVALID_NAN
    return math.copysign(math.inf, a) * math.copysign(1.0, b)


# --------------------------------------------------------------------------
# Small dense linear algebra on lists of lists.
# --------------------------------------------------------------------------


def zeros(r: int, c: int) -> list[list[float]]:
    return [[0.0] * c for _ in range(r)]


def eye(n: int) -> list[list[float]]:
    m = zeros(n, n)
    for i in range(n):
        m[i][i] = 1.0
    return m


def dot(a, b) -> float:
    s = 0.0
    for x, y in zip(a, b):
        s += x * y
    return s


def transpose(a):
    return [list(col) for col in zip(*a)]


# The tests turn this off to compare the skip with the full sums.
SKIP_STRUCTURAL_ZEROS = True


def _finite_matrix(m) -> bool:
    return all(map(math.isfinite, chain.from_iterable(m)))


def matmul(a, b, a_rows=None, b_cols=None):
    """a b with (ab)_ij = Σ_k a_ik b_kj, each sum from 0.0 in ascending k (section 8.1).

    `a_rows[i]` lists, ascending, the k where a_ik is not a structural zero of
    `a` (a zero its construction puts there, never one the data give);
    `b_cols[j]` lists the k where b_kj is not one. Give at most one of them.
    The other terms are skipped, but only if `a` and `b` are both finite.
    Then each skipped term is ±0, and adding ±0 to a sum that starts from 0.0
    changes nothing (it never makes the sum −0), so the result is the full
    sum bit for bit. With an infinity or a NaN in either factor a skipped term
    could be 0·inf or 0·NaN, which is NaN, so the full sums are used.
    """
    if a_rows is not None and b_cols is not None:
        raise ValueError("matmul: give the structure of one factor, not both")
    structured = a_rows is not None or b_cols is not None
    if structured and SKIP_STRUCTURAL_ZEROS and _finite_matrix(a) and _finite_matrix(b):
        if a_rows is not None:
            return _matmul_rows(a, a_rows, b)
        # a b = (bᵀ aᵀ)ᵀ: the same products (x·y = y·x exactly), added in the same order.
        return transpose(_matmul_rows(transpose(b), b_cols, transpose(a)))
    bt = transpose(b)
    return [[dot(row, col) for col in bt] for row in a]


def _matmul_rows(a, a_rows, b):
    """a b adding, for row i, only the terms of the k in a_rows[i].

    Row i of the product is built as Σ_k a_ik·(row k of b), k ascending, so
    each element still receives its terms one at a time from 0.0 in
    ascending k (section 8.1).
    """
    out = []
    for row, ks in zip(a, a_rows):
        acc = [0.0] * len(b[0])
        for k in ks:
            x = row[k]
            acc = [s + x * y for s, y in zip(acc, b[k])]
        out.append(acc)
    return out


def matvec(a, x):
    return [dot(row, x) for row in a]


def symmetrize(p):
    """A new matrix with entries 0.5 * (P_ij + P_ji) of the input (section 8.1)."""
    n = len(p)
    return [[0.5 * (p[i][j] + p[j][i]) for j in range(n)] for i in range(n)]


def skew(v):
    x, y, z = v
    return [[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]]


def cross(a, b):
    return [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]


def norm3(v) -> float:
    s = 0.0
    for e in v:
        s += e * e
    return ieee_sqrt(s)


def set_block(m, r, c, b):
    for i, row in enumerate(b):
        for j, v in enumerate(row):
            m[r + i][c + j] = v


def cholesky(s):
    """Lower-triangular L with L L^T = s, or None if a pivot is not > 0."""
    n = len(s)
    lo = zeros(n, n)
    for j in range(n):
        d = s[j][j]
        for k in range(j):
            d -= lo[j][k] * lo[j][k]
        if not d > 0.0:  # also catches NaN
            return None
        lo[j][j] = ieee_sqrt(d)
        for i in range(j + 1, n):
            t = s[i][j]
            for k in range(j):
                t -= lo[i][k] * lo[j][k]
            lo[i][j] = t / lo[j][j]
    return lo


def forward(lo, b):
    """Solves L w = b."""
    n = len(b)
    w = [0.0] * n
    for i in range(n):
        t = b[i]
        for k in range(i):
            t -= lo[i][k] * w[k]
        w[i] = t / lo[i][i]
    return w


def backward(lo, w):
    """Solves L^T x = w."""
    n = len(w)
    x = [0.0] * n
    for i in range(n - 1, -1, -1):
        t = w[i]
        for k in range(i + 1, n):
            t -= lo[k][i] * x[k]
        x[i] = t / lo[i][i]
    return x


# --------------------------------------------------------------------------
# Quaternions (section 1): scalar first, Hamilton, body -> world.
# --------------------------------------------------------------------------


def qmul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return [
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ]


def qnormalize(q):
    n = ieee_sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3])
    return [q[0] / n, q[1] / n, q[2] / n, q[3] / n]


def qexp(phi):
    """Exp map of a rotation vector (section 3.2)."""
    t = ieee_sqrt(phi[0] * phi[0] + phi[1] * phi[1] + phi[2] * phi[2])
    if t < EXP_SMALL_ANGLE_RAD:
        return qnormalize([1.0, 0.5 * phi[0], 0.5 * phi[1], 0.5 * phi[2]])
    s = ieee_sin(0.5 * t) / t  # t >= 1e-6 or NaN here
    return [ieee_cos(0.5 * t), s * phi[0], s * phi[1], s * phi[2]]


def rot(q):
    """Rotation matrix body -> world of a unit quaternion."""
    w, x, y, z = q
    return [
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
        [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
        [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)],
    ]


# --------------------------------------------------------------------------
# Parameters (section 9).
# --------------------------------------------------------------------------


@dataclass
class Params:
    # config/vehicle.toml
    g0_mps2: float
    com_height_above_base_m: float
    gyro_noise_density_radps_rthz: float
    gyro_bias_instability_radps: float
    accel_noise_density_mps2_rthz: float
    accel_bias_instability_mps2: float
    gnss_position_sigma_m: list
    gnss_velocity_sigma_mps: float
    gnss_antenna_body_m: list
    altimeter_max_range_m: float
    altimeter_sigma_m: float
    altimeter_mount_body_m: list
    # config/site.toml: the launch pad
    launch_pad_position_m: list
    # config/nav.toml
    alignment_frames: int
    initial_yaw_rad: float
    position_sigma_m: list
    velocity_sigma_mps: float
    tilt_sigma_rad: float
    yaw_sigma_rad: float
    gnss_bias_sigma_m: list
    altimeter_bias_sigma_m: float
    accel_bias_random_walk_mps2_rts: float
    gyro_bias_random_walk_radps_rts: float
    gnss_bias_random_walk_m_rts: float
    altimeter_bias_random_walk_m_rts: float
    lag_frames: int
    max_gnss_latency_s: float
    gnss_outage_degraded_s: float
    gnss_position_chi2: float
    gnss_velocity_chi2: float
    altimeter_chi2: float
    zupt_chi2: float
    altimeter_min_range_m: float
    altimeter_max_tilt_rad: float
    zupt_window_frames: int
    zupt_max_specific_force_error_mps2: float
    zupt_max_rate_radps: float
    zupt_max_base_height_m: float
    zupt_max_speed_mps: float
    zupt_sigma_mps: float
    gnss_reject_limit: int
    altimeter_reject_limit: int
    confirm_fixes: int
    max_imu_hold_frames: int
    reset_attitude_sigma_rad: float

    @staticmethod
    def from_dict(d: dict) -> "Params":
        return Params(**d)

    def to_dict(self) -> dict:
        return dict(self.__dict__)


# The keys of config/nav.toml (section 9.1): section -> key -> "int" | "float" | "float3".
NAV_KEYS = {
    "nav": {"schema_version": "int"},
    "alignment": {
        "frames": "int", "initial_yaw_rad": "float", "position_sigma_m": "float3",
        "velocity_sigma_mps": "float", "tilt_sigma_rad": "float", "yaw_sigma_rad": "float",
        "gnss_bias_sigma_m": "float3", "altimeter_bias_sigma_m": "float",
    },
    "process": {
        "accel_bias_random_walk_mps2_rts": "float", "gyro_bias_random_walk_radps_rts": "float",
        "gnss_bias_random_walk_m_rts": "float", "altimeter_bias_random_walk_m_rts": "float",
    },
    "fusion": {"lag_frames": "int", "max_gnss_latency_s": "float", "gnss_outage_degraded_s": "float"},
    "gating": {
        "gnss_position_chi2": "float", "gnss_velocity_chi2": "float",
        "altimeter_chi2": "float", "zupt_chi2": "float",
    },
    "altimeter": {"min_range_m": "float", "max_tilt_rad": "float"},
    "zupt": {
        "window_frames": "int", "max_specific_force_error_mps2": "float",
        "max_rate_radps": "float", "max_base_height_m": "float", "max_speed_mps": "float",
        "sigma_mps": "float",
    },
    "recovery": {
        "gnss_reject_limit": "int", "altimeter_reject_limit": "int", "confirm_fixes": "int",
        "max_imu_hold_frames": "int",
        "reset_attitude_sigma_rad": "float",
    },
    # Measurement management and monitors (section 12).
    "management": {"enabled": "bool"},
    "imu_management": {
        "window_frames": "int", "accel_threshold_mps2": "float", "gyro_threshold_radps": "float",
        "isolate_frames": "int", "implausible_isolate_frames": "int",
        "set_change_misalignment_rad": "float",
    },
    "gnss_management": {
        "window_fixes": "int", "position_threshold_m": "float3", "velocity_threshold_mps": "float",
        "isolate_fixes": "int", "implausible_isolate_fixes": "int", "calibration_fixes": "int",
        "calibration_limit_m": "float3", "set_change_sigma_m": "float3",
        "tie_break_separation": "float",
    },
    "altimeter_management": {
        "window_samples": "int", "threshold_m": "float", "isolate_samples": "int",
        "implausible_isolate_samples": "int", "set_change_sigma_m": "float",
        "tie_break_separation": "float",
    },
    "monitor": {
        "gnss_bias_limit_sigmas": "float", "altimeter_bias_limit_sigmas": "float",
        "nis_window": "int", "gnss_nis_limit": "float", "altimeter_nis_limit": "float",
    },
}
NAV_SCHEMA_VERSION = 3
MAX_MANAGEMENT_COUNT = 1000  # section 9.2: windows and persistence counts, at most
MAX_LAG_FRAMES = 64
MAX_DURATION_S = 3600.0  # section 9.2: max_gnss_latency_s and gnss_outage_degraded_s, at most


def seconds_to_us(s: float) -> int:
    """round(s * 1e6), halves away from zero (section 9.2)."""
    x = abs(s * 1e6)
    whole = math.floor(x)
    n = int(whole) + (1 if x - whole >= 0.5 else 0)  # x - floor(x) is exact
    return n if s >= 0 else -n


def validate_nav(nav: dict, frame_period_us: int = FRAME_PERIOD_US) -> None:
    """The checks of section 9.2 on a parsed nav.toml; raises ValueError."""

    def fail(msg: str):
        raise ValueError(msg)

    for sec, keys in NAV_KEYS.items():
        if sec not in nav or not isinstance(nav[sec], dict):
            fail(f"[{sec}] is missing")
        for k, kind in keys.items():
            if k not in nav[sec]:
                fail(f"'{sec}.{k}' is missing")
            v = nav[sec][k]
            if kind == "bool":
                if not isinstance(v, bool):
                    fail(f"'{sec}.{k}' must be a boolean")
                continue
            vals = v if kind == "float3" else [v]
            if kind == "float3" and not (isinstance(v, list) and len(v) == 3):
                fail(f"'{sec}.{k}' must be an array of 3 numbers")
            for e in vals:
                if isinstance(e, bool) or not isinstance(e, (int, float)):
                    fail(f"'{sec}.{k}' must be a number")
                if kind == "int" and not isinstance(e, int):
                    fail(f"'{sec}.{k}' must be an integer")
        for k in nav[sec]:
            if k not in keys:
                fail(f"unknown key '{sec}.{k}'")
    for sec in nav:
        if sec not in NAV_KEYS:
            fail(f"unknown key '{sec}'")

    def pos(sec, k, v=None):
        v = nav[sec][k] if v is None else v
        if not (math.isfinite(v) and v > 0):
            fail(f"{sec}.{k} must be finite and > 0")

    def nonneg(sec, k):
        if not (math.isfinite(nav[sec][k]) and nav[sec][k] >= 0):
            fail(f"{sec}.{k} must be finite and >= 0")

    if nav["nav"]["schema_version"] != NAV_SCHEMA_VERSION:
        fail("unsupported nav schema_version")
    a = nav["alignment"]
    if not 1 <= a["frames"] <= 10_000:
        fail("alignment.frames must be in [1, 10000]")
    if not (math.isfinite(a["initial_yaw_rad"]) and abs(a["initial_yaw_rad"]) <= math.pi):
        fail("alignment.initial_yaw_rad must be in [-pi, pi]")
    for k in ("position_sigma_m", "gnss_bias_sigma_m"):
        for v in a[k]:
            pos("alignment", k, v)
    for k in ("velocity_sigma_mps", "tilt_sigma_rad", "yaw_sigma_rad", "altimeter_bias_sigma_m"):
        pos("alignment", k)
    for k in ("accel_bias_random_walk_mps2_rts", "gyro_bias_random_walk_radps_rts"):
        pos("process", k)
    for k in ("gnss_bias_random_walk_m_rts", "altimeter_bias_random_walk_m_rts"):
        nonneg("process", k)  # 0: a random constant
    f = nav["fusion"]
    if not 1 <= f["lag_frames"] <= MAX_LAG_FRAMES:
        fail(f"fusion.lag_frames must be in [1, {MAX_LAG_FRAMES}]")
    if not (math.isfinite(f["max_gnss_latency_s"]) and 0 <= f["max_gnss_latency_s"] <= MAX_DURATION_S):
        fail(f"fusion.max_gnss_latency_s must be in [0, {MAX_DURATION_S:g}]")
    if (f["lag_frames"] - 1) * frame_period_us < seconds_to_us(f["max_gnss_latency_s"]):
        fail("fusion.lag_frames does not cover fusion.max_gnss_latency_s")
    pos("fusion", "gnss_outage_degraded_s")
    if f["gnss_outage_degraded_s"] > MAX_DURATION_S:
        fail(f"fusion.gnss_outage_degraded_s must be at most {MAX_DURATION_S:g}")
    for k in NAV_KEYS["gating"]:
        pos("gating", k)
    al = nav["altimeter"]
    if not (math.isfinite(al["min_range_m"]) and al["min_range_m"] >= 0):
        fail("altimeter.min_range_m must be finite and >= 0")
    if not (math.isfinite(al["max_tilt_rad"]) and 0 < al["max_tilt_rad"] < 0.5 * math.pi):
        fail("altimeter.max_tilt_rad must be in (0, pi/2)")
    z = nav["zupt"]
    if z["window_frames"] < 1:
        fail("zupt.window_frames must be >= 1")
    for k in ("max_specific_force_error_mps2", "max_rate_radps", "max_base_height_m",
              "max_speed_mps", "sigma_mps"):
        pos("zupt", k)
    r = nav["recovery"]
    for k in ("gnss_reject_limit", "altimeter_reject_limit", "confirm_fixes", "max_imu_hold_frames"):
        if r[k] < 1:
            fail(f"recovery.{k} must be >= 1")
    pos("recovery", "reset_attitude_sigma_rad")
    # Section 12: windows and persistence counts in [1, 1000], thresholds, limits and
    # sigma multiples > 0, set-change sigmas >= 0, tie-break separations in (0, 1].
    for sec, keys in NAV_KEYS.items():
        if sec not in ("imu_management", "gnss_management", "altimeter_management", "monitor"):
            continue
        for k, kind in keys.items():
            v = nav[sec][k]
            if kind == "int":
                if not 1 <= v <= MAX_MANAGEMENT_COUNT:
                    fail(f"{sec}.{k} must be in [1, {MAX_MANAGEMENT_COUNT}]")
            elif k == "tie_break_separation":
                if not (math.isfinite(v) and 0.0 < v <= 1.0):
                    fail(f"{sec}.{k} must be in (0, 1]")
            elif k in ("set_change_sigma_m", "set_change_misalignment_rad"):
                for e in (v if kind == "float3" else [v]):
                    if not (math.isfinite(e) and e >= 0):
                        fail(f"{sec}.{k} must be finite and >= 0")
            else:
                for e in (v if kind == "float3" else [v]):
                    pos(sec, k, e)


# The config/vehicle.toml schema this reference reads (fsw's and hs-sim's).
VEHICLE_SCHEMA_VERSION = 4


def params_from_config(vehicle: dict, site: dict, nav: dict) -> Params:
    """Builds Params from parsed config/vehicle.toml, site.toml and nav.toml."""
    # Only the sensor and geometry keys are read, but another schema is refused, not guessed at.
    schema = vehicle.get("vehicle", {}).get("schema_version")
    if schema != VEHICLE_SCHEMA_VERSION:
        raise ValueError(f"unsupported vehicle schema_version {schema} (this build reads {VEHICLE_SCHEMA_VERSION})")
    validate_nav(nav)
    imu = vehicle["sensors"]["imu"]
    gnss = vehicle["sensors"]["gnss"]
    alt = vehicle["sensors"]["altimeter"]
    launch = next(p for p in site["pad"] if p["id"] == site["site"]["launch_pad_id"])
    a = nav["alignment"]
    z = nav["zupt"]
    rc = nav["recovery"]
    return Params(
        g0_mps2=float(vehicle["environment"]["g0_mps2"]),
        com_height_above_base_m=float(vehicle["geometry"]["com_height_above_base_m"]),
        gyro_noise_density_radps_rthz=float(imu["gyro_noise_density_radps_rthz"]),
        gyro_bias_instability_radps=float(imu["gyro_bias_instability_radps"]),
        accel_noise_density_mps2_rthz=float(imu["accel_noise_density_mps2_rthz"]),
        accel_bias_instability_mps2=float(imu["accel_bias_instability_mps2"]),
        gnss_position_sigma_m=[float(x) for x in gnss["position_sigma_m"]],
        gnss_velocity_sigma_mps=float(gnss["velocity_sigma_mps"]),
        gnss_antenna_body_m=[float(x) for x in gnss["antenna_body_m"][0]],
        altimeter_max_range_m=float(alt["max_range_m"]),
        altimeter_sigma_m=float(alt["sigma_m"]),
        altimeter_mount_body_m=[float(x) for x in alt["mount_body_m"][0]],
        launch_pad_position_m=[float(x) for x in launch["position_m"]],
        alignment_frames=int(a["frames"]),
        initial_yaw_rad=float(a["initial_yaw_rad"]),
        position_sigma_m=[float(x) for x in a["position_sigma_m"]],
        velocity_sigma_mps=float(a["velocity_sigma_mps"]),
        tilt_sigma_rad=float(a["tilt_sigma_rad"]),
        yaw_sigma_rad=float(a["yaw_sigma_rad"]),
        gnss_bias_sigma_m=[float(x) for x in a["gnss_bias_sigma_m"]],
        altimeter_bias_sigma_m=float(a["altimeter_bias_sigma_m"]),
        accel_bias_random_walk_mps2_rts=float(nav["process"]["accel_bias_random_walk_mps2_rts"]),
        gyro_bias_random_walk_radps_rts=float(nav["process"]["gyro_bias_random_walk_radps_rts"]),
        gnss_bias_random_walk_m_rts=float(nav["process"]["gnss_bias_random_walk_m_rts"]),
        altimeter_bias_random_walk_m_rts=float(nav["process"]["altimeter_bias_random_walk_m_rts"]),
        lag_frames=int(nav["fusion"]["lag_frames"]),
        max_gnss_latency_s=float(nav["fusion"]["max_gnss_latency_s"]),
        gnss_outage_degraded_s=float(nav["fusion"]["gnss_outage_degraded_s"]),
        gnss_position_chi2=float(nav["gating"]["gnss_position_chi2"]),
        gnss_velocity_chi2=float(nav["gating"]["gnss_velocity_chi2"]),
        altimeter_chi2=float(nav["gating"]["altimeter_chi2"]),
        zupt_chi2=float(nav["gating"]["zupt_chi2"]),
        altimeter_min_range_m=float(nav["altimeter"]["min_range_m"]),
        altimeter_max_tilt_rad=float(nav["altimeter"]["max_tilt_rad"]),
        zupt_window_frames=int(z["window_frames"]),
        zupt_max_specific_force_error_mps2=float(z["max_specific_force_error_mps2"]),
        zupt_max_rate_radps=float(z["max_rate_radps"]),
        zupt_max_base_height_m=float(z["max_base_height_m"]),
        zupt_max_speed_mps=float(z["max_speed_mps"]),
        zupt_sigma_mps=float(z["sigma_mps"]),
        gnss_reject_limit=int(rc["gnss_reject_limit"]),
        altimeter_reject_limit=int(rc["altimeter_reject_limit"]),
        confirm_fixes=int(rc["confirm_fixes"]),
        max_imu_hold_frames=int(rc["max_imu_hold_frames"]),
        reset_attitude_sigma_rad=float(rc["reset_attitude_sigma_rad"]),
    )


# --------------------------------------------------------------------------
# Nominal state (section 2).
# --------------------------------------------------------------------------


@dataclass
class State:
    p: list
    v: list
    q: list
    ba: list
    bg: list
    bp: list  # GNSS position bias, world E N U [m]
    bh: float  # altimeter range bias [m]

    def copy(self) -> "State":
        return State(list(self.p), list(self.v), list(self.q), list(self.ba), list(self.bg),
                     list(self.bp), self.bh)

    def vector(self) -> list:
        return self.p + self.v + self.q + self.ba + self.bg + self.bp + [self.bh]


def inject(x: State, dx) -> State:
    """Error injection (section 6.3)."""
    return State(
        p=[x.p[i] + dx[P_ + i] for i in range(3)],
        v=[x.v[i] + dx[V_ + i] for i in range(3)],
        q=qnormalize(qmul(x.q, qexp(dx[TH : TH + 3]))),
        ba=[x.ba[i] + dx[BA + i] for i in range(3)],
        bg=[x.bg[i] + dx[BG + i] for i in range(3)],
        bp=[x.bp[i] + dx[BP + i] for i in range(3)],
        bh=x.bh + dx[BH],
    )


# --------------------------------------------------------------------------
# Propagation (section 3).
# --------------------------------------------------------------------------


def propagate_state(x: State, f_meas, w_meas, dt: float, g0: float):
    """Mechanization (section 3.1). Returns (new state, R_bar, f, dq)."""
    f = [f_meas[i] - x.ba[i] for i in range(3)]
    w = [w_meas[i] - x.bg[i] for i in range(3)]
    dq = qexp([w[0] * dt, w[1] * dt, w[2] * dt])
    q1 = qnormalize(qmul(x.q, dq))
    r0 = rot(x.q)
    r1 = rot(q1)
    rb = [[0.5 * (r0[i][j] + r1[i][j]) for j in range(3)] for i in range(3)]
    a = matvec(rb, f)
    a[2] -= g0
    p1 = [x.p[i] + x.v[i] * dt + 0.5 * a[i] * dt * dt for i in range(3)]
    v1 = [x.v[i] + a[i] * dt for i in range(3)]
    return State(p1, v1, q1, list(x.ba), list(x.bg), list(x.bp), x.bh), rb, f, dq


# The columns of each row of F that are not structural zeros, ascending
# (transition_matrix writes no other element of the identity it starts from).
F_ROWS = tuple(
    [(P_ + i, V_ + i) for i in range(3)]
    + [(V_ + i, TH, TH + 1, TH + 2, BA, BA + 1, BA + 2) for i in range(3)]
    + [(TH, TH + 1, TH + 2, BG + i) for i in range(3)]
    + [(i,) for i in range(BA, N)]
)


def transition_matrix(rb, f, dq, dt: float):
    """Error-state transition F (section 3.3)."""
    fm = eye(N)
    for i in range(3):
        fm[P_ + i][V_ + i] = dt
    rf = matmul(rb, skew(f))
    set_block(fm, V_, TH, [[-rf[i][j] * dt for j in range(3)] for i in range(3)])
    set_block(fm, V_, BA, [[-rb[i][j] * dt for j in range(3)] for i in range(3)])
    set_block(fm, TH, TH, transpose(rot(dq)))
    for i in range(3):
        fm[TH + i][BG + i] = -dt
    return fm


def process_noise(p: Params, dt: float):
    """Discrete process noise Q (section 3.4)."""
    qd = [0.0] * N
    for i in range(3):
        qd[V_ + i] = p.accel_noise_density_mps2_rthz * p.accel_noise_density_mps2_rthz * dt
        qd[TH + i] = p.gyro_noise_density_radps_rthz * p.gyro_noise_density_radps_rthz * dt
        qd[BA + i] = p.accel_bias_random_walk_mps2_rts * p.accel_bias_random_walk_mps2_rts * dt
        qd[BG + i] = p.gyro_bias_random_walk_radps_rts * p.gyro_bias_random_walk_radps_rts * dt
        qd[BP + i] = p.gnss_bias_random_walk_m_rts * p.gnss_bias_random_walk_m_rts * dt
    qd[BH] = p.altimeter_bias_random_walk_m_rts * p.altimeter_bias_random_walk_m_rts * dt
    return qd


def propagate(p: Params, x: State, cov, f_meas, w_meas, dt: float):
    """One propagation step of state and covariance (section 3)."""
    x1, rb, f, dq = propagate_state(x, f_meas, w_meas, dt, p.g0_mps2)
    fm = transition_matrix(rb, f, dq, dt)
    c1 = matmul(matmul(fm, cov, a_rows=F_ROWS), transpose(fm), b_cols=F_ROWS)
    qd = process_noise(p, dt)
    for i in range(N):
        c1[i][i] += qd[i]
    return x1, symmetrize(c1)


def interval_s(t1_us: int, t0_us: int) -> float:
    """Delta t of section 1: integer subtraction, then x 1e-6."""
    return float(t1_us - t0_us) * 1e-6


# --------------------------------------------------------------------------
# Measurement models (section 5).
# --------------------------------------------------------------------------


# The columns of each row of an H that are not structural zeros, ascending
# (the h_* functions start from zeros and write only these).
H_GNSS_POSITION_ROWS = tuple((P_ + i, TH, TH + 1, TH + 2, BP + i) for i in range(3))
H_POINT_VELOCITY_ROWS = tuple((V_ + i, TH, TH + 1, TH + 2, BG, BG + 1, BG + 2) for i in range(3))
H_ALTIMETER_ROWS = ((P_ + 2, TH, TH + 1, TH + 2, BH),)


def h_gnss_position(p: Params, x: State):
    """The antenna position plus the receiver's bias (section 5.1)."""
    r = rot(x.q)
    ra = p.gnss_antenna_body_m
    rr = matvec(r, ra)
    h = [(x.p[i] + rr[i]) + x.bp[i] for i in range(3)]
    hm = zeros(3, N)
    for i in range(3):
        hm[i][P_ + i] = 1.0
        hm[i][BP + i] = 1.0
    set_block(hm, 0, TH, [[-e for e in row] for row in matmul(r, skew(ra))])
    return h, hm


def h_point_velocity(x: State, w_meas, arm):
    """Velocity of the body point `arm` (body frame, from the CoM): h = v + R (w x arm).

    `w_meas` is the fused epoch's angular rate (after the hold rule); the
    estimated gyro bias is removed here (sections 5.2 and 5.4).
    """
    r = rot(x.q)
    w = [w_meas[i] - x.bg[i] for i in range(3)]
    wxr = cross(w, arm)
    rw = matvec(r, wxr)
    h = [x.v[i] + rw[i] for i in range(3)]
    hm = zeros(3, N)
    for i in range(3):
        hm[i][V_ + i] = 1.0
    set_block(hm, 0, TH, [[-e for e in row] for row in matmul(r, skew(wxr))])
    set_block(hm, 0, BG, matmul(r, skew(arm)))
    return h, hm


def h_gnss_velocity(p: Params, x: State, w_meas):
    """The antenna velocity (section 5.2)."""
    return h_point_velocity(x, w_meas, p.gnss_antenna_body_m)


def h_altimeter(p: Params, x: State):
    """Slant range plus the altimeter's bias, and its Jacobian (section 5.3). Returns (h, H, c)."""
    r = rot(x.q)
    rm = p.altimeter_mount_body_m
    c = r[2][2]
    rho = list(r[2])  # R^T e_z: the third row of R
    s = ieee_div(x.p[2] + dot(r[2], rm), c)  # the slant range; c = 0 at 90 deg tilt
    hm = zeros(1, N)
    hm[0][P_ + 2] = ieee_div(1.0, c)
    jt = cross(rho, [-rm[0], -rm[1], s - rm[2]])
    for j in range(3):
        hm[0][TH + j] = ieee_div(jt[j], c)
    hm[0][BH] = 1.0
    return s + x.bh, hm, c


def base_arm(p: Params) -> list:
    """r_b: the base center relative to the CoM, body frame (section 5.4)."""
    return [0.0, 0.0, -p.com_height_above_base_m]


def h_zupt(p: Params, x: State, w_meas):
    """Zero-velocity pseudo-measurement: the velocity of the base center (section 5.4)."""
    return h_point_velocity(x, w_meas, base_arm(p))


def base_height_m(p: Params, x: State) -> float:
    """Height of the base center above z = 0 (section 5.4)."""
    return x.p[2] - rot(x.q)[2][2] * p.com_height_above_base_m


# --------------------------------------------------------------------------
# Update (section 6).
# --------------------------------------------------------------------------


# The columns of each row of the reset Jacobian G (section 6.3) that are not
# structural zeros: the identity, and the attitude block.
G_ROWS = tuple((TH, TH + 1, TH + 2) if TH <= i < TH + 3 else (i,) for i in range(N))


@functools.lru_cache(maxsize=None)
def _gain_structure(h_rows):
    """From the rows of H (an H_*_ROWS): the rows of each column of H, and the rows of A = I - KH.

    Column j of K H has only structural zeros when no row of H has j, so A
    keeps the identity there (section 6.2, step 3).
    """
    support = set(chain.from_iterable(h_rows))
    h_cols = tuple(tuple(l for l, row in enumerate(h_rows) if j in row) for j in range(N))
    a_rows = tuple(tuple(sorted(support | {i})) for i in range(N))
    return h_cols, a_rows


def update(x: State, cov, z, h, hm, rdiag, gate: float, trace=None, kind: str = "gate", h_rows=None):
    """Gated Joseph-form update. Returns (state, cov, accepted).

    `trace`, if a list, receives (kind, d2, gate) once the factorization
    succeeded: for the boundary check of the reference vector generator
    (section 8.3) and the flight check's innovation statistic (section 11.2).
    `h_rows`, if given, is the structure of `hm` (the H_*_ROWS of its
    measurement model): the products with H and A = I - KH then skip their
    structural zeros (matmul).
    """
    h_cols, a_rows = (None, None) if h_rows is None else _gain_structure(h_rows)
    m = len(z)
    y = [z[i] - h[i] for i in range(m)]
    pht = matmul(cov, transpose(hm), b_cols=h_rows)  # N x m; column l of Hᵀ is row l of H
    s = matmul(hm, pht, a_rows=h_rows)
    for i in range(m):
        s[i][i] += rdiag[i]
    lo = cholesky(s)
    if lo is None:
        return x, cov, False
    w = forward(lo, y)
    d2 = 0.0
    for e in w:
        d2 += e * e
    if trace is not None:
        trace.append((kind, d2, gate))
    if not d2 <= gate:  # also rejects NaN
        return x, cov, False
    k = [backward(lo, forward(lo, row)) for row in pht]  # K = P H^T S^-1, row by row
    dx = matvec(k, y)
    a = matmul(k, hm, b_cols=h_cols)
    for i in range(N):
        for j in range(N):
            a[i][j] = (1.0 if i == j else 0.0) - a[i][j]
    krk = [[0.0] * N for _ in range(N)]
    for i in range(N):
        for j in range(N):
            t = 0.0
            for l in range(m):
                t += k[i][l] * rdiag[l] * k[j][l]
            krk[i][j] = t
    c1 = matmul(matmul(a, cov, a_rows=a_rows), transpose(a), b_cols=a_rows)
    for i in range(N):
        for j in range(N):
            c1[i][j] += krk[i][j]
    c1 = symmetrize(c1)
    x1 = inject(x, dx)
    g = eye(N)
    hs = skew([0.5 * dx[TH], 0.5 * dx[TH + 1], 0.5 * dx[TH + 2]])
    for i in range(3):
        for j in range(3):
            g[TH + i][TH + j] -= hs[i][j]
    c2 = symmetrize(matmul(matmul(g, c1, a_rows=G_ROWS), transpose(g), b_cols=G_ROWS))
    return x1, c2, True


# --------------------------------------------------------------------------
# The filter (sections 4 and 7).
# --------------------------------------------------------------------------


def _finite(v) -> bool:
    return all(math.isfinite(e) for e in v)


@dataclass
class Epoch:
    met_us: int
    imu_f: list
    imu_w: list
    held: bool  # the frame had no usable IMU sample (section 3.1)
    zupt: bool  # the stationary test held at this frame (section 5.4)
    gnss: dict | None = None  # {"time", "position", "velocity"}
    altimeter: float | None = None


@dataclass
class NavRecord:
    tick: int
    met_us: int
    nav_status: int
    fused_met_us: int
    state: list  # 20: p, v, q, ba, bg, bp, bh
    covariance: list  # 190: upper triangle by rows
    counts: list  # 11, section 6.4


def upper_triangle(cov) -> list:
    return [cov[i][j] for i in range(N) for j in range(i, N)]


@dataclass
class NavFilter:
    params: Params
    status: int = UNINITIALIZED
    align_sum: list = field(default_factory=lambda: [0.0, 0.0, 0.0])
    align_n: int = 0
    x: State | None = None
    cov: list | None = None
    fused_met_us: int = 0
    init_met_us: int = 0
    last_pos_time_us: int = 0
    last_imu: tuple | None = None
    buffer: list = field(default_factory=list)
    counts: list = field(default_factory=lambda: [0] * COUNTS)
    prev_gnss_count: int = 0
    prev_alt_count: int = 0
    prev_met_us: int | None = None  # met_us of the last processed frame
    last_record: NavRecord | None = None
    still_run: int = 0  # consecutive stationary frames (section 5.4)
    imu_hold: int = 0  # consecutive frames without a usable IMU sample (section 3.1)
    # Divergence and recovery (section 7.4).
    invalid: bool = False
    confirm: int | None = None
    reject_run: int = 0  # consecutive GNSS position rejections
    alt_reject_run: int = 0  # consecutive altimeter rejections while valid
    # Decisions (name, value, limit) for the boundary check of the generator; None: off.
    trace: list | None = None

    def _decide(self, name: str, value: float, limit: float) -> None:
        if self.trace is not None:
            self.trace.append((name, value, limit))

    # -- section 7: alignment and initialization --

    def _align(self, frame, imu_ok: bool) -> None:
        if imu_ok:
            f = frame["imu_specific_force_mps2"]
            for i in range(3):
                self.align_sum[i] += f[i]
            self.align_n += 1
            self.status = ALIGNING
        else:
            self.align_sum = [0.0, 0.0, 0.0]
            self.align_n = 0
        if self.align_n == self.params.alignment_frames:
            self._initialize(frame)

    def _initialize(self, frame) -> None:
        p = self.params
        n = float(self.align_n)
        m = [self.align_sum[i] / n for i in range(3)]
        norm = ieee_sqrt(m[0] * m[0] + m[1] * m[1] + m[2] * m[2])
        u = [ieee_div(m[i], norm) for i in range(3)]  # norm = 0 if the mean specific force is 0
        roll = ieee_atan2(u[1], u[2])
        pitch = ieee_atan2(-u[0], ieee_sqrt(u[1] * u[1] + u[2] * u[2]))
        yaw = p.initial_yaw_rad
        qx = [ieee_cos(0.5 * roll), ieee_sin(0.5 * roll), 0.0, 0.0]
        qy = [ieee_cos(0.5 * pitch), 0.0, ieee_sin(0.5 * pitch), 0.0]
        qz = [ieee_cos(0.5 * yaw), 0.0, 0.0, ieee_sin(0.5 * yaw)]
        q = qnormalize(qmul(qmul(qz, qy), qx))
        lever = matvec(rot(q), [0.0, 0.0, p.com_height_above_base_m])
        pos = [p.launch_pad_position_m[i] + lever[i] for i in range(3)]
        self.x = State(pos, [0.0, 0.0, 0.0], q, [0.0, 0.0, 0.0], [0.0, 0.0, 0.0],
                       [0.0, 0.0, 0.0], 0.0)
        d = (
            [s * s for s in p.position_sigma_m]
            + [p.velocity_sigma_mps * p.velocity_sigma_mps] * 3
            + [p.tilt_sigma_rad * p.tilt_sigma_rad] * 2
            + [p.yaw_sigma_rad * p.yaw_sigma_rad]
            + [p.accel_bias_instability_mps2 * p.accel_bias_instability_mps2] * 3
            + [p.gyro_bias_instability_radps * p.gyro_bias_instability_radps] * 3
            + [s * s for s in p.gnss_bias_sigma_m]
            + [p.altimeter_bias_sigma_m * p.altimeter_bias_sigma_m]
        )
        self.cov = zeros(N, N)
        for i in range(N):
            self.cov[i][i] = d[i]
        self.fused_met_us = frame["met_us"]
        self.init_met_us = frame["met_us"]
        self.last_pos_time_us = frame["met_us"]
        self.last_imu = (list(frame["imu_specific_force_mps2"]), list(frame["imu_angular_rate_radps"]))
        self.status = NOMINAL

    # -- section 4.3: attaching measurements --

    def _epoch_at(self, t: int):
        for e in self.buffer:
            if e.met_us == t:
                return e
        return None

    def _attach(self, frame) -> None:
        p = self.params
        if frame["gnss_fix_count"] != self.prev_gnss_count and frame["gnss_valid"]:
            t = frame["gnss_time_met_us"]
            pos = frame["gnss_position_m"]
            vel = frame["gnss_velocity_mps"]
            if t > self.init_met_us and _finite(pos) and _finite(vel):
                target = self._epoch_at(t)
                if target is None:
                    self.counts[GNSS_LATE] += 1
                else:
                    if target.gnss is not None:
                        self.counts[GNSS_LATE] += 1  # the replaced fix
                    target.gnss = {"time": t, "position": list(pos), "velocity": list(vel)}
        if frame["altimeter_count"] != self.prev_alt_count and frame["altimeter_valid"]:
            t = frame["altimeter_time_met_us"]
            z = frame["altimeter_range_m"]
            if (
                t > self.init_met_us
                and math.isfinite(z)
                and p.altimeter_min_range_m <= z <= p.altimeter_max_range_m
            ):
                target = self._epoch_at(t)
                if target is None:
                    self.counts[ALT_LATE] += 1
                else:
                    if target.altimeter is not None:
                        self.counts[ALT_LATE] += 1  # the replaced sample
                    target.altimeter = z

    # -- section 7.4: divergence --

    def _invalidate(self) -> None:
        """The filter becomes invalid and waits for a GNSS reset (section 7.4)."""
        self.invalid = True
        self.confirm = None
        self.alt_reject_run = 0

    # -- section 7.4: GNSS reset --

    def _gnss_reset(self, e: Epoch) -> None:
        p = self.params
        x = self.x
        r = rot(x.q)
        ra = p.gnss_antenna_body_m
        rr = matvec(r, ra)
        w = [e.imu_w[i] - x.bg[i] for i in range(3)]
        rw = matvec(r, cross(w, ra))
        zp = e.gnss["position"]
        zv = e.gnss["velocity"]
        x.p = [(zp[i] - rr[i]) - x.bp[i] for i in range(3)]
        x.v = [zv[i] - rw[i] for i in range(3)]
        cov = self.cov
        for i in range(6):
            for j in range(N):
                cov[i][j] = 0.0
                cov[j][i] = 0.0
        # The new position error is -δb_p minus the fix's noise: the position takes the
        # bias's covariance, negated against every other state, plus the fix's variance.
        for i in range(3):
            for j in range(TH, N):
                cov[P_ + i][j] = -cov[BP + i][j]
                cov[j][P_ + i] = cov[P_ + i][j]
        for i in range(3):
            for j in range(3):
                cov[P_ + i][P_ + j] = cov[BP + i][BP + j]
            cov[P_ + i][P_ + i] = cov[BP + i][BP + i] + p.gnss_position_sigma_m[i] * p.gnss_position_sigma_m[i]
        for i in range(3):
            cov[V_ + i][V_ + i] = p.gnss_velocity_sigma_mps * p.gnss_velocity_sigma_mps
        floor = p.reset_attitude_sigma_rad * p.reset_attitude_sigma_rad
        for i in range(3):
            if cov[TH + i][TH + i] < floor:
                cov[TH + i][TH + i] = floor
        self.counts[NAV_RESETS] += 1
        self.last_pos_time_us = e.gnss["time"]
        self.invalid = True
        self.confirm = 0
        self.reject_run = 0
        self.alt_reject_run = 0

    # -- section 4.4: fusing the oldest epoch --

    def _can_reset(self, e: Epoch) -> bool:
        """A GNSS reset needs a usable IMU at e and at every newer epoch (section 7.4)."""
        return not e.held and all(not b.held for b in self.buffer)

    def _fuse_gnss(self, e: Epoch) -> None:
        p = self.params
        if self.invalid and self.confirm is None:
            # Waiting for a reset.
            if self._can_reset(e):
                self._gnss_reset(e)
            return
        h, hm = h_gnss_position(p, self.x)
        r = [s * s for s in p.gnss_position_sigma_m]
        self.x, self.cov, ok = update(
            self.x, self.cov, e.gnss["position"], h, hm, r, p.gnss_position_chi2, self.trace,
            "gnss_position", H_GNSS_POSITION_ROWS,
        )
        if ok:
            self.counts[GNSS_POS_ACCEPTED] += 1
            self.last_pos_time_us = e.gnss["time"]
            self.reject_run = 0
            if self.confirm is not None:
                self.confirm += 1
                if self.confirm >= p.confirm_fixes:
                    self.confirm = None
                    self.invalid = False
        else:
            self.counts[GNSS_POS_REJECTED] += 1
            self.reject_run += 1
            if self.confirm is not None:
                # The reset was not confirmed: wait for the next reset.
                self.confirm = None
                self.reject_run = 0
                return
            if self.reject_run >= p.gnss_reject_limit:
                if self._can_reset(e):
                    self._gnss_reset(e)
                else:
                    self._invalidate()  # a held IMU: the next usable fix resets
                return
        h, hm = h_gnss_velocity(p, self.x, e.imu_w)
        r = [p.gnss_velocity_sigma_mps * p.gnss_velocity_sigma_mps] * 3
        self.x, self.cov, ok = update(
            self.x, self.cov, e.gnss["velocity"], h, hm, r, p.gnss_velocity_chi2, self.trace,
            "gnss_velocity", H_POINT_VELOCITY_ROWS,
        )
        self.counts[GNSS_VEL_ACCEPTED if ok else GNSS_VEL_REJECTED] += 1

    def _fuse_oldest(self) -> None:
        p = self.params
        e = self.buffer.pop(0)
        dt = interval_s(e.met_us, self.fused_met_us)
        self.x, self.cov = propagate(p, self.x, self.cov, e.imu_f, e.imu_w, dt)
        self.fused_met_us = e.met_us
        if e.gnss is not None:
            self._fuse_gnss(e)
        if e.altimeter is not None:
            h, hm, c = h_altimeter(p, self.x)
            self._decide("altimeter tilt", c, ieee_cos(p.altimeter_max_tilt_rad))
            # No h > 0 condition: an in-range return with h <= 0 is a gross
            # disagreement for the gate and the recovery logic (section 5.3).
            if c >= ieee_cos(p.altimeter_max_tilt_rad):
                r = [p.altimeter_sigma_m * p.altimeter_sigma_m]
                self.x, self.cov, ok = update(
                    self.x, self.cov, [e.altimeter], [h], hm, r, p.altimeter_chi2, self.trace,
                    "altimeter", H_ALTIMETER_ROWS,
                )
                self.counts[ALT_ACCEPTED if ok else ALT_REJECTED] += 1
                if ok:
                    self.alt_reject_run = 0
                elif self.confirm is not None:
                    # The altimeter disagrees with the reset: not confirmed.
                    self.confirm = None
                elif not self.invalid:
                    self.alt_reject_run += 1
                    if self.alt_reject_run >= p.altimeter_reject_limit:
                        self._invalidate()  # no reset: the next fix decides
        if e.zupt:
            self._decide("zupt height", base_height_m(p, self.x), p.zupt_max_base_height_m)
            self._decide("zupt speed", norm3(self.x.v), p.zupt_max_speed_mps)
        if (
            e.zupt
            and base_height_m(p, self.x) <= p.zupt_max_base_height_m
            and norm3(self.x.v) <= p.zupt_max_speed_mps
        ):
            h, hm = h_zupt(p, self.x, e.imu_w)
            r = [p.zupt_sigma_mps * p.zupt_sigma_mps] * 3
            self.x, self.cov, ok = update(
                self.x, self.cov, [0.0, 0.0, 0.0], h, hm, r, p.zupt_chi2, self.trace, "zupt",
                H_POINT_VELOCITY_ROWS,
            )
            self.counts[ZUPT_ACCEPTED if ok else ZUPT_REJECTED] += 1

    # -- one SensorFrame (section 4.2) --

    def _stationary(self, f, w) -> bool:
        p = self.params
        self._decide("still f", abs(norm3(f) - p.g0_mps2), p.zupt_max_specific_force_error_mps2)
        self._decide("still w", norm3(w), p.zupt_max_rate_radps)
        return (
            abs(norm3(f) - p.g0_mps2) <= p.zupt_max_specific_force_error_mps2
            and norm3(w) <= p.zupt_max_rate_radps
        )

    def step(self, frame) -> NavRecord:
        if self.prev_met_us is not None and frame["met_us"] <= self.prev_met_us:
            # Not after the previous processed frame: ignored (section 4.2).
            r = self.last_record
            return NavRecord(
                frame["tick"], frame["met_us"], r.nav_status, r.fused_met_us, list(r.state),
                list(r.covariance), list(r.counts),
            )
        f = frame["imu_specific_force_mps2"]
        w = frame["imu_angular_rate_radps"]
        imu_ok = bool(frame["imu_valid"]) and _finite(f) and _finite(w)
        if imu_ok and self._stationary(f, w):
            self.still_run += 1
        else:
            self.still_run = 0
        self.imu_hold = 0 if imu_ok else self.imu_hold + 1
        if self.x is None:
            self._align(frame, imu_ok)
        else:
            if imu_ok:
                self.last_imu = (list(f), list(w))
            imu_f, imu_w = self.last_imu
            self.buffer.append(
                Epoch(
                    frame["met_us"], list(imu_f), list(imu_w), held=not imu_ok,
                    zupt=self.still_run >= self.params.zupt_window_frames,
                )
            )
            self._attach(frame)
            while len(self.buffer) > self.params.lag_frames:
                self._fuse_oldest()
            if self.imu_hold >= self.params.max_imu_hold_frames:
                self._invalidate()
            # Integer microseconds: the comparison is exact (section 7.3).
            outage_us = frame["met_us"] - self.last_pos_time_us
            if self.invalid:
                self.status = INVALID
            elif outage_us > seconds_to_us(self.params.gnss_outage_degraded_s):
                self.status = DEGRADED
            else:
                self.status = NOMINAL
        self.prev_gnss_count = frame["gnss_fix_count"]
        self.prev_alt_count = frame["altimeter_count"]
        self.prev_met_us = frame["met_us"]
        self.last_record = self._record(frame)
        return self.last_record

    def output(self):
        """The current estimate: the fused epoch propagated through the buffer."""
        x, cov = self.x, self.cov
        t = self.fused_met_us
        for e in self.buffer:
            x, cov = propagate(self.params, x, cov, e.imu_f, e.imu_w, interval_s(e.met_us, t))
            t = e.met_us
        return x, cov

    def _record(self, frame) -> NavRecord:
        if self.x is None:
            return NavRecord(
                frame["tick"], frame["met_us"], self.status, 0, [0.0] * STATE_NUMBERS,
                [0.0] * COVARIANCE_ENTRIES,
                list(self.counts),
            )
        x, cov = self.output()
        return NavRecord(
            frame["tick"], frame["met_us"], self.status, self.fused_met_us, x.vector(),
            upper_triangle(cov), list(self.counts),
        )


def run(params: Params, frames, trace: list | None = None) -> list[NavRecord]:
    nav = NavFilter(params, trace=trace)
    return [nav.step(f) for f in frames]
