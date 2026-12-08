"""Reference implementation of the hoverslam navigation filter (docs/nav.md).

Pure Python, double precision, no third-party packages. It exists to pin down
docs/nav.md: the C++ filter in fsw and the Rust filter used for replay must
reproduce its output for interface/nav/reference_vector.json within the
tolerances of docs/nav.md section 8. It is written for clarity, not speed, and
follows the specification's order of operations step by step; section numbers
in the comments refer to docs/nav.md.

Every sum over an index is accumulated in ascending index order with plain
`+=` (never `sum()`, which compensates since Python 3.12), so the arithmetic is
the one the specification prescribes.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

# NavStatus values (interface/messages.toml).
UNINITIALIZED = 0
ALIGNING = 1
NOMINAL = 2
DEGRADED = 3

# Error-state layout (section 2).
N = 15
P_ = 0  # position
V_ = 3  # velocity
TH = 6  # attitude
BA = 9  # accelerometer bias
BG = 12  # gyro bias

# Counter indices (section 6.4) in the order of TelemetryState and NavRecord.
GNSS_POS_ACCEPTED = 0
GNSS_POS_REJECTED = 1
GNSS_VEL_ACCEPTED = 2
GNSS_VEL_REJECTED = 3
ALT_ACCEPTED = 4
ALT_REJECTED = 5

EXP_SMALL_ANGLE_RAD = 1e-6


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


def matmul(a, b):
    bt = transpose(b)
    return [[dot(row, col) for col in bt] for row in a]


def matvec(a, x):
    return [dot(row, x) for row in a]


def symmetrize(p):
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
        lo[j][j] = math.sqrt(d)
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
    n = math.sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3])
    return [q[0] / n, q[1] / n, q[2] / n, q[3] / n]


def qexp(phi):
    """Exp map of a rotation vector (section 3.2)."""
    t = math.sqrt(phi[0] * phi[0] + phi[1] * phi[1] + phi[2] * phi[2])
    if t < EXP_SMALL_ANGLE_RAD:
        return qnormalize([1.0, 0.5 * phi[0], 0.5 * phi[1], 0.5 * phi[2]])
    s = math.sin(0.5 * t) / t
    return [math.cos(0.5 * t), s * phi[0], s * phi[1], s * phi[2]]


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
    accel_bias_random_walk_mps2_rts: float
    gyro_bias_random_walk_radps_rts: float
    lag_frames: int
    gnss_outage_degraded_s: float
    gnss_position_chi2: float
    gnss_velocity_chi2: float
    altimeter_chi2: float
    altimeter_min_range_m: float
    altimeter_max_tilt_rad: float

    @staticmethod
    def from_dict(d: dict) -> "Params":
        return Params(**d)

    def to_dict(self) -> dict:
        return dict(self.__dict__)


def params_from_config(vehicle: dict, site: dict, nav: dict) -> Params:
    """Builds Params from parsed config/vehicle.toml, site.toml and nav.toml."""
    imu = vehicle["sensors"]["imu"]
    gnss = vehicle["sensors"]["gnss"]
    alt = vehicle["sensors"]["altimeter"]
    launch = next(p for p in site["pad"] if p["id"] == site["site"]["launch_pad_id"])
    a = nav["alignment"]
    return Params(
        g0_mps2=float(vehicle["environment"]["g0_mps2"]),
        com_height_above_base_m=float(vehicle["geometry"]["com_height_above_base_m"]),
        gyro_noise_density_radps_rthz=float(imu["gyro_noise_density_radps_rthz"]),
        gyro_bias_instability_radps=float(imu["gyro_bias_instability_radps"]),
        accel_noise_density_mps2_rthz=float(imu["accel_noise_density_mps2_rthz"]),
        accel_bias_instability_mps2=float(imu["accel_bias_instability_mps2"]),
        gnss_position_sigma_m=[float(x) for x in gnss["position_sigma_m"]],
        gnss_velocity_sigma_mps=float(gnss["velocity_sigma_mps"]),
        gnss_antenna_body_m=[float(x) for x in gnss["antenna_body_m"]],
        altimeter_max_range_m=float(alt["max_range_m"]),
        altimeter_sigma_m=float(alt["sigma_m"]),
        altimeter_mount_body_m=[float(x) for x in alt["mount_body_m"]],
        launch_pad_position_m=[float(x) for x in launch["position_m"]],
        alignment_frames=int(a["frames"]),
        initial_yaw_rad=float(a["initial_yaw_rad"]),
        position_sigma_m=[float(x) for x in a["position_sigma_m"]],
        velocity_sigma_mps=float(a["velocity_sigma_mps"]),
        tilt_sigma_rad=float(a["tilt_sigma_rad"]),
        yaw_sigma_rad=float(a["yaw_sigma_rad"]),
        accel_bias_random_walk_mps2_rts=float(nav["process"]["accel_bias_random_walk_mps2_rts"]),
        gyro_bias_random_walk_radps_rts=float(nav["process"]["gyro_bias_random_walk_radps_rts"]),
        lag_frames=int(nav["fusion"]["lag_frames"]),
        gnss_outage_degraded_s=float(nav["fusion"]["gnss_outage_degraded_s"]),
        gnss_position_chi2=float(nav["gating"]["gnss_position_chi2"]),
        gnss_velocity_chi2=float(nav["gating"]["gnss_velocity_chi2"]),
        altimeter_chi2=float(nav["gating"]["altimeter_chi2"]),
        altimeter_min_range_m=float(nav["altimeter"]["min_range_m"]),
        altimeter_max_tilt_rad=float(nav["altimeter"]["max_tilt_rad"]),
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

    def copy(self) -> "State":
        return State(list(self.p), list(self.v), list(self.q), list(self.ba), list(self.bg))

    def vector(self) -> list:
        return self.p + self.v + self.q + self.ba + self.bg


def inject(x: State, dx) -> State:
    """Error injection (section 6.3)."""
    return State(
        p=[x.p[i] + dx[P_ + i] for i in range(3)],
        v=[x.v[i] + dx[V_ + i] for i in range(3)],
        q=qnormalize(qmul(x.q, qexp(dx[TH : TH + 3]))),
        ba=[x.ba[i] + dx[BA + i] for i in range(3)],
        bg=[x.bg[i] + dx[BG + i] for i in range(3)],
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
    return State(p1, v1, q1, list(x.ba), list(x.bg)), rb, f, dq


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
    return qd


def propagate(p: Params, x: State, cov, f_meas, w_meas, dt: float):
    """One propagation step of state and covariance (section 3)."""
    x1, rb, f, dq = propagate_state(x, f_meas, w_meas, dt, p.g0_mps2)
    fm = transition_matrix(rb, f, dq, dt)
    c1 = matmul(matmul(fm, cov), transpose(fm))
    qd = process_noise(p, dt)
    for i in range(N):
        c1[i][i] += qd[i]
    return x1, symmetrize(c1)


# --------------------------------------------------------------------------
# Measurement models (section 5).
# --------------------------------------------------------------------------


def h_gnss_position(p: Params, x: State):
    r = rot(x.q)
    ra = p.gnss_antenna_body_m
    rr = matvec(r, ra)
    h = [x.p[i] + rr[i] for i in range(3)]
    hm = zeros(3, N)
    for i in range(3):
        hm[i][P_ + i] = 1.0
    set_block(hm, 0, TH, [[-e for e in row] for row in matmul(r, skew(ra))])
    return h, hm


def h_gnss_velocity(p: Params, x: State, w_meas):
    r = rot(x.q)
    ra = p.gnss_antenna_body_m
    w = [w_meas[i] - x.bg[i] for i in range(3)]
    wxr = cross(w, ra)
    rw = matvec(r, wxr)
    h = [x.v[i] + rw[i] for i in range(3)]
    hm = zeros(3, N)
    for i in range(3):
        hm[i][V_ + i] = 1.0
    set_block(hm, 0, TH, [[-e for e in row] for row in matmul(r, skew(wxr))])
    set_block(hm, 0, BG, matmul(r, skew(ra)))
    return h, hm


def h_altimeter(p: Params, x: State):
    """Slant range and its Jacobian (section 5.3). Returns (h, H, c)."""
    r = rot(x.q)
    rm = p.altimeter_mount_body_m
    c = r[2][2]
    rho = list(r[2])  # R^T e_z: the third row of R
    h = (x.p[2] + dot(r[2], rm)) / c
    hm = zeros(1, N)
    hm[0][P_ + 2] = 1.0 / c
    jt = cross(rho, [-rm[0], -rm[1], h - rm[2]])
    for j in range(3):
        hm[0][TH + j] = jt[j] / c
    return h, hm, c


# --------------------------------------------------------------------------
# Update (section 6).
# --------------------------------------------------------------------------


def update(x: State, cov, z, h, hm, rdiag, gate: float):
    """Gated Joseph-form update. Returns (state, cov, accepted)."""
    m = len(z)
    y = [z[i] - h[i] for i in range(m)]
    pht = matmul(cov, transpose(hm))  # N x m
    s = matmul(hm, pht)
    for i in range(m):
        s[i][i] += rdiag[i]
    lo = cholesky(s)
    if lo is None:
        return x, cov, False
    w = forward(lo, y)
    d2 = 0.0
    for e in w:
        d2 += e * e
    if not d2 <= gate:  # also rejects NaN
        return x, cov, False
    k = [backward(lo, forward(lo, row)) for row in pht]  # K = P H^T S^-1, row by row
    dx = matvec(k, y)
    a = matmul(k, hm)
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
    c1 = matmul(matmul(a, cov), transpose(a))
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
    c2 = symmetrize(matmul(matmul(g, c1), transpose(g)))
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
    gnss: dict | None = None  # {"time", "position", "velocity"}
    altimeter: float | None = None


@dataclass
class NavRecord:
    tick: int
    met_us: int
    nav_status: int
    fused_met_us: int
    state: list  # 16: p, v, q, ba, bg
    covariance: list  # 120: upper triangle by rows
    counts: list  # 6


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
    counts: list = field(default_factory=lambda: [0] * 6)
    prev_gnss_count: int = 0
    prev_alt_count: int = 0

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
        norm = math.sqrt(m[0] * m[0] + m[1] * m[1] + m[2] * m[2])
        u = [m[i] / norm for i in range(3)]
        roll = math.atan2(u[1], u[2])
        pitch = math.atan2(-u[0], math.sqrt(u[1] * u[1] + u[2] * u[2]))
        yaw = p.initial_yaw_rad
        qx = [math.cos(0.5 * roll), math.sin(0.5 * roll), 0.0, 0.0]
        qy = [math.cos(0.5 * pitch), 0.0, math.sin(0.5 * pitch), 0.0]
        qz = [math.cos(0.5 * yaw), 0.0, 0.0, math.sin(0.5 * yaw)]
        q = qnormalize(qmul(qmul(qz, qy), qx))
        lever = matvec(rot(q), [0.0, 0.0, p.com_height_above_base_m])
        pos = [p.launch_pad_position_m[i] + lever[i] for i in range(3)]
        self.x = State(pos, [0.0, 0.0, 0.0], q, [0.0, 0.0, 0.0], [0.0, 0.0, 0.0])
        d = (
            [s * s for s in p.position_sigma_m]
            + [p.velocity_sigma_mps * p.velocity_sigma_mps] * 3
            + [p.tilt_sigma_rad * p.tilt_sigma_rad] * 2
            + [p.yaw_sigma_rad * p.yaw_sigma_rad]
            + [p.accel_bias_instability_mps2 * p.accel_bias_instability_mps2] * 3
            + [p.gyro_bias_instability_radps * p.gyro_bias_instability_radps] * 3
        )
        self.cov = zeros(N, N)
        for i in range(N):
            self.cov[i][i] = d[i]
        self.fused_met_us = frame["met_us"]
        self.init_met_us = frame["met_us"]
        self.last_pos_time_us = frame["met_us"]
        self.last_imu = (list(frame["imu_specific_force_mps2"]), list(frame["imu_angular_rate_radps"]))
        self.status = NOMINAL

    # -- section 4: buffering and measurement attachment --

    def _attach(self, frame) -> None:
        p = self.params
        if frame["gnss_fix_count"] != self.prev_gnss_count and frame["gnss_valid"]:
            t = frame["gnss_time_met_us"]
            pos = frame["gnss_position_m"]
            vel = frame["gnss_velocity_mps"]
            if t > self.init_met_us and _finite(pos) and _finite(vel):
                target = None
                for e in self.buffer:
                    if e.met_us <= t:
                        target = e
                if target is None:
                    self.counts[GNSS_POS_REJECTED] += 1  # late
                    self.counts[GNSS_VEL_REJECTED] += 1
                else:
                    if target.gnss is not None:
                        self.counts[GNSS_POS_REJECTED] += 1  # replaced
                        self.counts[GNSS_VEL_REJECTED] += 1
                    target.gnss = {"time": t, "position": list(pos), "velocity": list(vel)}
        if frame["altimeter_count"] != self.prev_alt_count and frame["altimeter_valid"]:
            t = frame["altimeter_time_met_us"]
            z = frame["altimeter_range_m"]
            if (
                t > self.init_met_us
                and math.isfinite(z)
                and p.altimeter_min_range_m <= z <= p.altimeter_max_range_m
            ):
                target = None
                for e in self.buffer:
                    if e.met_us <= t:
                        target = e
                if target is None:
                    self.counts[ALT_REJECTED] += 1  # late
                else:
                    if target.altimeter is not None:
                        self.counts[ALT_REJECTED] += 1  # replaced
                    target.altimeter = z

    # -- section 4.3: fusing the oldest epoch --

    def _fuse_oldest(self) -> None:
        p = self.params
        e = self.buffer.pop(0)
        dt = (e.met_us - self.fused_met_us) * 1e-6
        self.x, self.cov = propagate(p, self.x, self.cov, e.imu_f, e.imu_w, dt)
        self.fused_met_us = e.met_us
        if e.gnss is not None:
            h, hm = h_gnss_position(p, self.x)
            r = [s * s for s in p.gnss_position_sigma_m]
            self.x, self.cov, ok = update(
                self.x, self.cov, e.gnss["position"], h, hm, r, p.gnss_position_chi2
            )
            if ok:
                self.counts[GNSS_POS_ACCEPTED] += 1
                self.last_pos_time_us = e.gnss["time"]
            else:
                self.counts[GNSS_POS_REJECTED] += 1
            h, hm = h_gnss_velocity(p, self.x, e.imu_w)
            r = [p.gnss_velocity_sigma_mps * p.gnss_velocity_sigma_mps] * 3
            self.x, self.cov, ok = update(
                self.x, self.cov, e.gnss["velocity"], h, hm, r, p.gnss_velocity_chi2
            )
            self.counts[GNSS_VEL_ACCEPTED if ok else GNSS_VEL_REJECTED] += 1
        if e.altimeter is not None:
            h, hm, c = h_altimeter(p, self.x)
            if c >= math.cos(p.altimeter_max_tilt_rad) and h > 0.0:
                r = [p.altimeter_sigma_m * p.altimeter_sigma_m]
                self.x, self.cov, ok = update(
                    self.x, self.cov, [e.altimeter], [h], hm, r, p.altimeter_chi2
                )
                self.counts[ALT_ACCEPTED if ok else ALT_REJECTED] += 1

    # -- one SensorFrame --

    def step(self, frame) -> NavRecord:
        f = frame["imu_specific_force_mps2"]
        w = frame["imu_angular_rate_radps"]
        imu_ok = bool(frame["imu_valid"]) and _finite(f) and _finite(w)
        if self.x is None:
            self._align(frame, imu_ok)
        else:
            if imu_ok:
                self.last_imu = (list(f), list(w))
            imu_f, imu_w = self.last_imu
            self.buffer.append(Epoch(frame["met_us"], list(imu_f), list(imu_w)))
            self._attach(frame)
            while len(self.buffer) > self.params.lag_frames:
                self._fuse_oldest()
            outage_s = (frame["met_us"] - self.last_pos_time_us) * 1e-6
            self.status = DEGRADED if outage_s > self.params.gnss_outage_degraded_s else NOMINAL
        self.prev_gnss_count = frame["gnss_fix_count"]
        self.prev_alt_count = frame["altimeter_count"]
        return self._record(frame)

    def output(self):
        """The current estimate: the fused epoch propagated through the buffer."""
        x, cov = self.x, self.cov
        t = self.fused_met_us
        for e in self.buffer:
            x, cov = propagate(self.params, x, cov, e.imu_f, e.imu_w, (e.met_us - t) * 1e-6)
            t = e.met_us
        return x, cov

    def _record(self, frame) -> NavRecord:
        if self.x is None:
            return NavRecord(
                frame["tick"], frame["met_us"], self.status, 0, [0.0] * 16, [0.0] * 120,
                list(self.counts),
            )
        x, cov = self.output()
        return NavRecord(
            frame["tick"], frame["met_us"], self.status, self.fused_met_us, x.vector(),
            upper_triangle(cov), list(self.counts),
        )


def run(params: Params, frames) -> list[NavRecord]:
    nav = NavFilter(params)
    return [nav.step(f) for f in frames]
