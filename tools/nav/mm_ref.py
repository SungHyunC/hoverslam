"""Measurement management of the redundant sensors: the reference of docs/nav.md section 12.

The stage-2 filter (hs_nav_ref.NavFilter) reads one sensor of each kind. Since protocol 4 the
SensorFrame carries three units (A, B, C) of the IMU, the GNSS receiver and the altimeter.
ManagedNavFilter sits in front of the filter: per frame it checks each unit's sample
(section 12.2), assembles the GNSS and altimeter epochs by measurement time (12.10), compares
the units (12.3 to 12.6, the tie-break 12.11), isolates a failed one, fuses the rest into one
single-unit frame referred to unit A's mount, antenna and altimeter, and feeds that frame to
the unchanged filter. When the set of units of a kind changes it widens the filter's bias sigma of that kind
(12.7). After the filter step it evaluates the monitors (12.8).

With nav.toml management.enabled = false the filter reads unit A only and the result is the
stage-2 filter's, bit for bit: ManagedNavFilter then just passes navfiles.unit_view(frame).

This Python reference and fsw (fsw/src/nav/management.cpp) implement management;
crates/hs-nav refuses management.enabled = true until its port lands (docs/fdir.md section
9). Every operation
is spelled out in docs/nav.md section 12, and section 12.12 lists every carried state with its
initial value, so that the ports can be bit-identical.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import hs_nav_ref as ref
import navfiles

UNITS = 3

# interface/messages.toml enums (docs/icd.md).
NOT_MANAGED, OK, NO_SAMPLE, IMPLAUSIBLE, SUSPECT, ISOLATED = range(6)  # UnitHealth
(REASON_NONE, CROSS_COMPARE, REASON_IMPLAUSIBLE, TIE_BREAK, CALIBRATION) = range(5)  # IsolationReason
SET_NOT_MANAGED, TRIPLEX, DUPLEX, DUPLEX_DISAGREE, SIMPLEX, SET_NONE = range(6)  # SensorSetStatus
KIND_IMU, KIND_GNSS, KIND_ALTIMETER = 1, 2, 3  # SENSOR_ISOLATED value: reason x 100 + kind x 10 + unit

# Monitor flag bits (section 12.8, SensorHealth.monitor_flags).
GNSS_BIAS_FLAG, ALTIMETER_BIAS_FLAG, GNSS_NIS_FLAG, ALTIMETER_NIS_FLAG = 1, 2, 4, 8

PAIRS = ((0, 1), (0, 2), (1, 2))

# Section 12.2: a finite sample is implausible only beyond its range by more than this many
# (noise sigma + bias sigma) of the sensor, so that a healthy unit at the edge of its range is
# never counted implausible.
RANGE_MARGIN_SIGMAS = 6.0


# --------------------------------------------------------------------------
# Parameters (section 9.1)
# --------------------------------------------------------------------------


@dataclass
class MgmtParams:
    enabled: bool
    # vehicle.toml, per unit (unit A first)
    imu_mount_body_m: list
    imu_misalignment_rad: list
    gyro_range_radps: float
    accel_range_mps2: float
    accel_noise_density_mps2_rthz: float
    gyro_noise_density_radps_rthz: float
    accel_bias_instability_mps2: float
    gyro_bias_instability_radps: float
    gnss_antenna_body_m: list
    gnss_position_range_m: float
    gnss_velocity_range_mps: float
    gnss_position_sigma_m: list
    gnss_position_bias_sigma_m: list
    gnss_velocity_sigma_mps: float
    altimeter_mount_body_m: list
    altimeter_max_range_m: float
    altimeter_sigma_m: float
    altimeter_bias_sigma_m: float
    # nav.toml
    imu_window: int
    accel_threshold_mps2: float
    gyro_threshold_radps: float
    imu_isolate: int
    imu_implausible_isolate: int
    imu_set_change_misalignment_rad: float
    gnss_window: int
    gnss_position_threshold_m: list
    gnss_velocity_threshold_mps: float
    gnss_isolate: int
    gnss_implausible_isolate: int
    calibration_fixes: int
    calibration_limit_m: list
    gnss_set_change_sigma_m: list
    gnss_tie_break_separation: float
    altimeter_window: int
    altimeter_threshold_m: float
    altimeter_isolate: int
    altimeter_implausible_isolate: int
    altimeter_set_change_sigma_m: float
    altimeter_tie_break_separation: float
    gnss_bias_limit_sigmas: float
    altimeter_bias_limit_sigmas: float
    nis_window: int
    gnss_nis_limit: float
    altimeter_nis_limit: float

    @staticmethod
    def from_dict(d: dict) -> "MgmtParams":
        return MgmtParams(**d)

    def to_dict(self) -> dict:
        return dict(self.__dict__)


def mgmt_params_from_config(vehicle: dict, nav: dict) -> MgmtParams:
    """MgmtParams from parsed config/vehicle.toml and nav.toml (validate_nav checks nav)."""
    ref.validate_nav(nav)
    s = vehicle["sensors"]
    imu, gnss, alt = s["imu"], s["gnss"], s["altimeter"]
    im, gm, am, mo = (nav["imu_management"], nav["gnss_management"], nav["altimeter_management"],
                      nav["monitor"])

    def units(v):
        if not (isinstance(v, list) and len(v) == UNITS and all(len(u) == 3 for u in v)):
            raise ValueError("a per-unit key must be an array of 3 arrays of 3 numbers")
        return [[float(e) for e in u] for u in v]

    return MgmtParams(
        enabled=bool(nav["management"]["enabled"]),
        imu_mount_body_m=units(imu["mount_body_m"]),
        imu_misalignment_rad=units(imu["misalignment_rad"]),
        gyro_range_radps=float(imu["gyro_range_radps"]),
        accel_range_mps2=float(imu["accel_range_mps2"]),
        accel_noise_density_mps2_rthz=float(imu["accel_noise_density_mps2_rthz"]),
        gyro_noise_density_radps_rthz=float(imu["gyro_noise_density_radps_rthz"]),
        accel_bias_instability_mps2=float(imu["accel_bias_instability_mps2"]),
        gyro_bias_instability_radps=float(imu["gyro_bias_instability_radps"]),
        gnss_antenna_body_m=units(gnss["antenna_body_m"]),
        gnss_position_range_m=float(gnss["position_range_m"]),
        gnss_velocity_range_mps=float(gnss["velocity_range_mps"]),
        gnss_position_sigma_m=[float(x) for x in gnss["position_sigma_m"]],
        gnss_position_bias_sigma_m=[float(x) for x in gnss["position_bias_sigma_m"]],
        gnss_velocity_sigma_mps=float(gnss["velocity_sigma_mps"]),
        altimeter_mount_body_m=units(alt["mount_body_m"]),
        altimeter_max_range_m=float(alt["max_range_m"]),
        altimeter_sigma_m=float(alt["sigma_m"]),
        altimeter_bias_sigma_m=float(alt["bias_sigma_m"]),
        imu_window=int(im["window_frames"]),
        accel_threshold_mps2=float(im["accel_threshold_mps2"]),
        gyro_threshold_radps=float(im["gyro_threshold_radps"]),
        imu_isolate=int(im["isolate_frames"]),
        imu_implausible_isolate=int(im["implausible_isolate_frames"]),
        imu_set_change_misalignment_rad=float(im["set_change_misalignment_rad"]),
        gnss_window=int(gm["window_fixes"]),
        gnss_position_threshold_m=[float(x) for x in gm["position_threshold_m"]],
        gnss_velocity_threshold_mps=float(gm["velocity_threshold_mps"]),
        gnss_isolate=int(gm["isolate_fixes"]),
        gnss_implausible_isolate=int(gm["implausible_isolate_fixes"]),
        calibration_fixes=int(gm["calibration_fixes"]),
        calibration_limit_m=[float(x) for x in gm["calibration_limit_m"]],
        gnss_set_change_sigma_m=[float(x) for x in gm["set_change_sigma_m"]],
        gnss_tie_break_separation=float(gm["tie_break_separation"]),
        altimeter_window=int(am["window_samples"]),
        altimeter_threshold_m=float(am["threshold_m"]),
        altimeter_isolate=int(am["isolate_samples"]),
        altimeter_implausible_isolate=int(am["implausible_isolate_samples"]),
        altimeter_set_change_sigma_m=float(am["set_change_sigma_m"]),
        altimeter_tie_break_separation=float(am["tie_break_separation"]),
        gnss_bias_limit_sigmas=float(mo["gnss_bias_limit_sigmas"]),
        altimeter_bias_limit_sigmas=float(mo["altimeter_bias_limit_sigmas"]),
        nis_window=int(mo["nis_window"]),
        gnss_nis_limit=float(mo["gnss_nis_limit"]),
        altimeter_nis_limit=float(mo["altimeter_nis_limit"]),
    )


@dataclass
class RangeLimits:
    """Section 12.2: the plausibility limits, range plus RANGE_MARGIN_SIGMAS x (sigma + bias sigma)."""

    accel: float
    gyro: float
    gnss_position: list
    gnss_velocity: float
    altimeter_low: float
    altimeter_high: float


def range_limits(m: MgmtParams) -> RangeLimits:
    k = RANGE_MARGIN_SIGMAS
    root_rate = math.sqrt(1e6 / ref.FRAME_PERIOD_US)  # per-sample sigma = density x sqrt(rate)
    accel_sigma = m.accel_noise_density_mps2_rthz * root_rate + m.accel_bias_instability_mps2
    gyro_sigma = m.gyro_noise_density_radps_rthz * root_rate + m.gyro_bias_instability_radps
    alt_margin = k * (m.altimeter_sigma_m + m.altimeter_bias_sigma_m)
    return RangeLimits(
        accel=m.accel_range_mps2 + k * accel_sigma,
        gyro=m.gyro_range_radps + k * gyro_sigma,
        gnss_position=[m.gnss_position_range_m + k * (m.gnss_position_sigma_m[i] + m.gnss_position_bias_sigma_m[i])
                       for i in range(3)],
        gnss_velocity=m.gnss_velocity_range_mps + k * m.gnss_velocity_sigma_mps,
        altimeter_low=-alt_margin,
        altimeter_high=m.altimeter_max_range_m + alt_margin,
    )


def within(v: list, limits: list) -> bool:
    """Every component finite and |v_i| <= limits_i (NaN fails)."""
    return all(math.isfinite(v[i]) and abs(v[i]) <= limits[i] for i in range(len(v)))


# --------------------------------------------------------------------------
# Comparison, isolation and fusion of one sensor kind (sections 12.4 and 12.11)
# --------------------------------------------------------------------------


def median3(a: float, b: float, c: float) -> float:
    """The middle value: max(min(a, b), min(max(a, b), c)), exact for finite inputs."""
    return max(min(a, b), min(max(a, b), c))


def fuse(values: list) -> list:
    """Per component: the median of three, the mean (a + b) / 2 of two, or the one value."""
    if len(values) == 3:
        return [median3(values[0][i], values[1][i], values[2][i]) for i in range(len(values[0]))]
    if len(values) == 2:
        return [(values[0][i] + values[1][i]) / 2.0 for i in range(len(values[0]))]
    return list(values[0])


def window_mean(w: list, i: int) -> float:
    """Component i of the mean of window w: a sum from 0.0, oldest entry first, then / len."""
    s = 0.0
    for d in w:
        s += d[i]
    return s / float(len(w))


def squared_norm(e: list) -> float:
    s = 0.0
    for x in e:
        s += x * x
    return s


@dataclass
class KindManager:
    """Validity counters, pair windows, isolation, tie-break and fusion of one sensor kind."""

    kind: int
    thresholds: list  # per compared component
    window: int
    isolate_after: int
    implausible_after: int
    gate: float = 0.0  # the tie-break's gate (the filter's chi2 of the kind); 0: no tie-break
    separation: float = 0.0  # tie_break_separation
    isolated: list = field(default_factory=lambda: [False] * UNITS)
    reason: list = field(default_factory=lambda: [REASON_NONE] * UNITS)
    health: list = field(default_factory=lambda: [OK] * UNITS)
    statistic: list = field(default_factory=lambda: [0.0] * UNITS)
    excluded: list = field(default_factory=lambda: [0] * UNITS)
    implausible_run: list = field(default_factory=lambda: [0] * UNITS)
    odd_run: list = field(default_factory=lambda: [0] * UNITS)
    absent_run: list = field(default_factory=lambda: [0] * UNITS)  # epochs since it last took part
    windows: dict = field(default_factory=lambda: {p: [] for p in PAIRS})
    disagree: bool = False  # two live units miscompared and the tie-break did not decide
    tie_windows: list = field(default_factory=lambda: [[] for _ in range(UNITS)])  # residuals
    tie_unit: int | None = None  # the unit of the current tie-break verdict
    tie_run: int = 0  # consecutive epochs with that verdict
    decisions: list | None = None  # (name, value, limit) of every threshold decision; None: off

    def _decide(self, name: str, value: float, limit: float) -> None:
        if self.decisions is not None:
            self.decisions.append((f"{self.kind}:{name}", value, limit))

    def live(self) -> list:
        return [u for u in range(UNITS) if not self.isolated[u]]

    def usable(self) -> list:
        """Live units that took part in at least one of the kind's last `window` epochs."""
        return [u for u in self.live() if self.absent_run[u] < self.window]

    def set_status(self) -> int:
        n = len(self.usable())
        if n == 3:
            return TRIPLEX
        if n == 2:
            return DUPLEX_DISAGREE if self.disagree else DUPLEX
        return SIMPLEX if n == 1 else SET_NONE

    def _clear_tie(self) -> None:
        self.tie_windows = [[] for _ in range(UNITS)]
        self.tie_unit = None
        self.tie_run = 0

    def isolate(self, u: int, reason: int, events: list) -> None:
        self.isolated[u] = True
        self.reason[u] = reason
        self.health[u] = ISOLATED
        self.statistic[u] = 0.0
        self.odd_run[u] = 0
        for p in PAIRS:
            if u in p:
                self.windows[p] = []
        self._clear_tie()
        events.append(("SENSOR_ISOLATED", reason * 100 + self.kind * 10 + u))

    def judge(self, u: int, plausible: bool, events: list) -> bool:
        """Section 12.2 for a new sample of live unit u: whether it is plausible."""
        if not plausible:
            self.implausible_run[u] += 1
            self.health[u] = IMPLAUSIBLE
            if self.implausible_run[u] >= self.implausible_after:
                self.isolate(u, REASON_IMPLAUSIBLE, events)
            return False
        self.implausible_run[u] = 0
        self.health[u] = OK
        return True

    def _pair_test(self, p) -> tuple[bool, float]:
        """(miscompare, statistic) of pair p from its full window (section 12.4)."""
        w = self.windows[p]
        if len(w) < self.window:
            return False, 0.0
        stat = 0.0
        miss = False
        for i, thr in enumerate(self.thresholds):
            m = abs(window_mean(w, i))
            self._decide("pair mean", m, thr)
            stat = max(stat, m / thr)
            miss = miss or m > thr
        return miss, stat

    def _tie_break(self, a: int, b: int, miss: bool, evaluate):
        """Section 12.11: the unit to isolate, or None. Runs at every epoch with exactly two
        live units that both take part, so that the residual windows are full when needed."""
        ev = evaluate()
        if ev is None:  # no filter state at the epoch: decline
            self._clear_tie()
            return None
        res, lo = ev
        for u in (a, b):
            w = self.tie_windows[u]
            w.append(res[u])
            if len(w) > self.window:
                del w[0]
        if not miss or len(self.tie_windows[a]) < self.window:
            self.tie_unit = None
            self.tie_run = 0
            return None
        d2 = {}
        for u in (a, b):
            w = self.tie_windows[u]
            mean = [window_mean(w, i) for i in range(len(w[0]))]
            d2[u] = squared_norm(ref.forward(lo, mean))
        near, far = (a, b) if d2[a] <= d2[b] else (b, a)
        self._decide("tie-break far", d2[far], self.gate)
        self._decide("tie-break near", d2[near], self.separation * self.gate)
        verdict = far if d2[far] > self.gate and d2[near] <= self.separation * self.gate else None
        if verdict is None:
            self.tie_unit = None
            self.tie_run = 0
            return None
        self.tie_run = self.tie_run + 1 if verdict == self.tie_unit else 1
        self.tie_unit = verdict
        return verdict if self.tie_run >= self.isolate_after else None

    def compare_and_fuse(self, values: dict, events: list, evaluate=None):
        """One epoch. values: {unit: mapped vector} of the live units taking part. Returns the
        fused vector, or None. evaluate() -> ({unit: residual}, Cholesky factor of S) or None,
        for the tie-break of a receiver or altimeter pair (section 12.11); None for the IMUs."""
        live = self.live()
        part = sorted(values)
        for u in live:
            if u in values:
                self.absent_run[u] = 0
            else:
                if self.health[u] != IMPLAUSIBLE:
                    self.health[u] = NO_SAMPLE
                self.excluded[u] += 1
                self.absent_run[u] = min(self.absent_run[u] + 1, self.window)
        for a, b in PAIRS:
            if a in values and b in values:
                w = self.windows[(a, b)]
                w.append([values[a][i] - values[b][i] for i in range(len(values[a]))])
                if len(w) > self.window:
                    del w[0]
        miss, stat = {}, {}
        for p in PAIRS:
            miss[p], stat[p] = self._pair_test(p) if p[0] in values and p[1] in values else (False, 0.0)
        for u in live:
            self.statistic[u] = max((stat[p] for p in PAIRS if u in p), default=0.0)
        if len(live) == 3:
            if len(part) == 3:
                for u in part:
                    mine = [p for p in PAIRS if u in p]
                    other = next(p for p in PAIRS if u not in p)
                    odd = miss[mine[0]] and miss[mine[1]] and not miss[other]
                    self.odd_run[u] = self.odd_run[u] + 1 if odd else 0
                    if odd:
                        self.health[u] = SUSPECT
                for u in part:
                    if self.odd_run[u] >= self.isolate_after:
                        self.isolate(u, CROSS_COMPARE, events)
            # else: fewer than three take part: every odd_run holds (section 12.4).
        else:
            for u in range(UNITS):
                self.odd_run[u] = 0
        live = self.live()
        part = [u for u in part if not self.isolated[u]]
        self.disagree = False
        withhold = False
        if len(live) == 2 and evaluate is not None:
            if len(part) == 2:
                a, b = part
                loser = self._tie_break(a, b, miss[(a, b)], evaluate)
                if loser is not None:
                    self.isolate(loser, TIE_BREAK, events)
                    part = [u for u in part if u != loser]
                elif miss[(a, b)]:
                    self.disagree = True
        elif len(live) == 2 and len(part) == 2 and miss[(part[0], part[1])]:
            self.disagree = True  # two disagreeing IMUs: their mean (section 12.4)
        if len(live) != 2:
            self._clear_tie()
        if len(live) == 3 and len(part) == 2 and miss[(part[0], part[1])] and evaluate is not None:
            withhold = True  # two of three receivers or altimeters miscompare: nothing this epoch
        if not part or withhold or (self.disagree and evaluate is not None):
            return None  # two disagreeing receivers or altimeters: neither is used
        return fuse([values[u] for u in part])


# --------------------------------------------------------------------------
# Epochs by measurement time (section 12.10)
# --------------------------------------------------------------------------


@dataclass
class EpochAssembler:
    """The pending samples of one kind (GNSS or altimeter) and the time of its last epoch."""

    timeout_us: int
    pending: list = field(default_factory=lambda: [None] * UNITS)  # (t, value) or None
    last_time: list = field(default_factory=lambda: [None] * UNITS)  # newest plausible t per unit
    last_epoch: int | None = None  # tau of the last epoch; None: none yet

    def offer(self, kind: KindManager, u: int, t: int, value, plausible_value: bool, met_us: int,
              events: list) -> None:
        """A new sample of live unit u measured at t (section 12.10, steps 1 and 2)."""
        in_sequence = t <= met_us and (self.last_time[u] is None or self.last_time[u] < t)
        if not kind.judge(u, plausible_value and in_sequence, events):
            return
        self.last_time[u] = t
        if self.last_epoch is not None and t <= self.last_epoch:
            kind.health[u] = NO_SAMPLE  # late: its epoch ran without it
            return
        self.pending[u] = (t, value)  # replaces an older pending sample of u, if any

    def take(self, kind: KindManager, met_us: int):
        """Step 3: (tau, {unit: value}) of the epoch due at this frame, or None."""
        live = kind.live()
        for u in range(UNITS):
            if u not in live:
                self.pending[u] = None
        times = [self.pending[u][0] for u in live if self.pending[u] is not None]
        if not times:
            return None
        tau = min(times)
        waiting = [u for u in kind.usable() if self.pending[u] is None]
        if waiting and met_us - tau < self.timeout_us:
            return None
        values = {}
        for u in live:
            if self.pending[u] is not None and self.pending[u][0] == tau:
                values[u] = self.pending[u][1]
                self.pending[u] = None
        self.last_epoch = tau
        return tau, values


# --------------------------------------------------------------------------
# The managed filter (section 12)
# --------------------------------------------------------------------------


@dataclass
class MgmtRecord:
    """What management reports after a frame: SensorHealth (docs/icd.md section 7) and the
    fused single-unit frame it gave the filter (section 12.1)."""

    set_status: list  # IMU, GNSS, altimeter
    health: list  # 3 x 3
    isolation: list  # 3 x 3
    statistic: list  # 3 x 3
    excluded: list  # 3 x 3
    gnss_calibrated: bool
    gnss_calibration_m: list  # 3 x 3
    monitor_flags: int
    events: list  # (name, value) raised at this frame
    fused: dict  # the single-unit frame given to the filter

    def to_json(self) -> dict:
        return dict(self.__dict__)


def _state(record: ref.NavRecord) -> ref.State:
    s = record.state
    return ref.State(s[0:3], s[3:6], s[6:10], s[10:13], s[13:16], s[16:19], s[19])


class ManagedNavFilter:
    """NavFilter behind measurement management; with management off, NavFilter on unit A."""

    def __init__(self, params: ref.Params, mgmt: MgmtParams | None, trace: list | None = None,
                 decisions: list | None = None):
        self.params = params
        self.decisions = decisions
        self.mgmt = mgmt
        self.on = mgmt is not None and mgmt.enabled
        self.nis_trace: list = []
        self.nav = ref.NavFilter(params, trace=trace if not self.on else self.nis_trace)
        self.outer_trace = trace
        if not self.on:
            return
        m = mgmt
        self.limits = range_limits(m)
        self.imu = KindManager(KIND_IMU, [m.accel_threshold_mps2] * 3 + [m.gyro_threshold_radps] * 3,
                               m.imu_window, m.imu_isolate, m.imu_implausible_isolate)
        self.gnss = KindManager(KIND_GNSS, list(m.gnss_position_threshold_m) + [m.gnss_velocity_threshold_mps] * 3,
                                m.gnss_window, m.gnss_isolate, m.gnss_implausible_isolate,
                                params.gnss_position_chi2, m.gnss_tie_break_separation)
        self.alt = KindManager(KIND_ALTIMETER, [m.altimeter_threshold_m], m.altimeter_window,
                               m.altimeter_isolate, m.altimeter_implausible_isolate,
                               params.altimeter_chi2, m.altimeter_tie_break_separation)
        self.gnss_epochs = EpochAssembler(ref.seconds_to_us(params.max_gnss_latency_s))
        for k in (self.imu, self.gnss, self.alt):
            k.decisions = decisions
        self.alt_epochs = EpochAssembler(0)  # the altimeters are sampled with the frame
        self.rot_units = [ref.rot(ref.qexp(m.imu_misalignment_rad[u])) for u in range(UNITS)]
        self.prev_imu_count = [None] * UNITS
        self.prev_gnss_count = [None] * UNITS
        self.prev_alt_count = [None] * UNITS
        self.omega = [0.0, 0.0, 0.0]  # omega-hat_{n-1}: fused angular rate, held when none
        self.omega_prev = [0.0, 0.0, 0.0]  # omega-hat_{n-2}
        self.fused_gnss = {"valid": False, "count": 0, "time": 0, "position": [0.0] * 3,
                           "velocity": [0.0] * 3}
        self.fused_alt = {"valid": False, "count": 0, "time": 0, "range": 0.0}
        self.calibrated = False
        self.calibration_changed = False
        self.cal_sum = [[0.0] * 3 for _ in range(UNITS)]
        self.cal_n = 0
        self.calibration = [[0.0] * 3 for _ in range(UNITS)]
        self.gnss_nis: list = []
        self.alt_nis: list = []
        self.flags = 0
        self.frame_imu = None  # this frame's fused IMU sample (for the state at tau)
        self.state_cache: dict = {}
        self.last_fused: dict | None = None  # the latest fused frame (an ignored frame repeats it)

    # -- helpers --

    def _decide(self, name: str, value: float, limit: float) -> None:
        if self.decisions is not None:
            self.decisions.append((name, value, limit))

    def _within(self, name: str, v: list, limits: list) -> bool:
        for i in range(len(v)):
            self._decide(name, abs(v[i]), limits[i])
        return within(v, limits)

    def _estimate(self) -> ref.State | None:
        r = self.nav.last_record
        if self.nav.x is None or r is None:
            return None
        return _state(r)

    def _attitude(self) -> list:
        """R(q) of the latest estimate; before alignment the pad heading (initial_yaw_rad)."""
        x = self._estimate()
        if x is not None:
            return ref.rot(x.q)
        y = self.params.initial_yaw_rad
        return ref.rot([ref.ieee_cos(0.5 * y), 0.0, 0.0, ref.ieee_sin(0.5 * y)])

    def _state_at(self, tau: int):
        """Section 12.11: (x, P) of the filter at tau, from the fused epoch through the buffered
        frames at or before tau, then on to tau with this frame's fused IMU sample (the held
        one if none); None before initialization or if tau precedes the fused epoch."""
        nav = self.nav
        if nav.x is None or tau < nav.fused_met_us:
            return None
        if tau in self.state_cache:
            return self.state_cache[tau]
        x, cov, t = nav.x, nav.cov, nav.fused_met_us
        for e in nav.buffer:
            if e.met_us > tau:
                break
            x, cov = ref.propagate(self.params, x, cov, e.imu_f, e.imu_w, ref.interval_s(e.met_us, t))
            t = e.met_us
        if t < tau:
            f, w = (self.frame_imu[0:3], self.frame_imu[3:6]) if self.frame_imu is not None else nav.last_imu
            x, cov = ref.propagate(self.params, x, cov, f, w, ref.interval_s(tau, t))
        self.state_cache[tau] = (x, cov)
        return x, cov

    @staticmethod
    def _innovation(cov, hm, rdiag):
        """The Cholesky factor of S = H P H^T + R, or None."""
        s = ref.matmul(hm, ref.matmul(cov, ref.transpose(hm)))
        for i in range(len(rdiag)):
            s[i][i] += rdiag[i]
        return ref.cholesky(s)

    def _inflate(self, kind: int) -> None:
        """Section 12.7: the set of units of `kind` changed."""
        cov = self.nav.cov
        if cov is None:
            return
        m = self.mgmt
        if kind == KIND_IMU:
            mis = m.imu_set_change_misalignment_rad * self.params.g0_mps2
            for i in range(3):
                cov[ref.BA + i][ref.BA + i] += m.accel_bias_instability_mps2 * m.accel_bias_instability_mps2 + mis * mis
                cov[ref.BG + i][ref.BG + i] += m.gyro_bias_instability_radps * m.gyro_bias_instability_radps
        elif kind == KIND_GNSS:
            for i in range(3):
                s = m.gnss_set_change_sigma_m[i]
                cov[ref.BP + i][ref.BP + i] += s * s
        else:
            s = m.altimeter_set_change_sigma_m
            cov[ref.BH][ref.BH] += s * s

    # -- section 12.3: IMUs --

    def _imu(self, frame: dict, events: list):
        m, lim = self.mgmt, self.limits
        period = ref.FRAME_PERIOD_US * 1e-6
        alpha = [(self.omega[i] - self.omega_prev[i]) / period for i in range(3)]
        values = {}
        for u in range(UNITS):
            f = frame["imu_specific_force_mps2"][3 * u : 3 * u + 3]
            w = frame["imu_angular_rate_radps"][3 * u : 3 * u + 3]
            count = frame["imu_count"][u]
            fresh = bool(frame["imu_valid"][u]) and count != self.prev_imu_count[u]
            self.prev_imu_count[u] = count
            if self.imu.isolated[u] or not fresh:
                continue
            plausible = self._within("accel range", f, [lim.accel] * 3) & self._within("gyro range", w, [lim.gyro] * 3)
            if not self.imu.judge(u, plausible, events):
                continue
            r = self.rot_units[u]
            fb, wb = ref.matvec(r, f), ref.matvec(r, w)
            d = [m.imu_mount_body_m[0][i] - m.imu_mount_body_m[u][i] for i in range(3)]
            a1 = ref.cross(alpha, d)
            a2 = ref.cross(self.omega, ref.cross(self.omega, d))
            values[u] = [fb[i] + a1[i] + a2[i] for i in range(3)] + wb
        fused = self.imu.compare_and_fuse(values, events)
        # The shift runs at every processed frame; omega-hat holds when nothing was fused.
        self.omega_prev = self.omega
        if fused is not None:
            self.omega = fused[3:6]
        return fused

    # -- section 12.5: receivers --

    def _gnss(self, frame: dict, met_us: int, omega: list, events: list):
        m, lim = self.mgmt, self.limits
        ep = self.gnss_epochs
        for u in range(UNITS):
            count, valid = frame["gnss_fix_count"][u], bool(frame["gnss_valid"][u])
            fresh = valid and count != self.prev_gnss_count[u]
            self.prev_gnss_count[u] = count
            if self.gnss.isolated[u] or not fresh:
                continue  # no new fix: nothing to judge
            t = frame["gnss_time_met_us"][u]
            p = list(frame["gnss_position_m"][3 * u : 3 * u + 3])
            v = list(frame["gnss_velocity_mps"][3 * u : 3 * u + 3])
            ok = self._within("gnss position range", p, lim.gnss_position) & self._within(
                "gnss velocity range", v, [lim.gnss_velocity] * 3)
            ep.offer(self.gnss, u, t, (p, v), ok, met_us, events)
        epoch = ep.take(self.gnss, met_us)
        if epoch is None:
            return None
        tau, fixes = epoch
        r = self._attitude()
        values = {}
        for u, (p, v) in fixes.items():
            d = [m.gnss_antenna_body_m[0][i] - m.gnss_antenna_body_m[u][i] for i in range(3)]
            rd = ref.matvec(r, d)
            rv = ref.matvec(r, ref.cross(omega, d))
            c = self.calibration[u]
            values[u] = [p[i] + rd[i] - c[i] for i in range(3)] + [v[i] + rv[i] for i in range(3)]
        self._calibrate(values, events)
        fused = self.gnss.compare_and_fuse(values, events, self._gnss_residuals(tau, values))
        if fused is None:
            return None
        return tau, fused

    def _calibrate(self, values: dict, events: list) -> None:
        """Section 12.5, calibration: on the pad, before the first calibration completes. Reads
        the filter as the previous frame left it (initialized, still_run)."""
        m = self.mgmt
        if self.calibrated or len(values) != 3 or self.nav.x is None:
            return
        if self.nav.still_run < self.params.zupt_window_frames:
            return
        med = fuse([values[u][0:3] for u in range(UNITS)])
        for u in range(UNITS):
            for i in range(3):
                self.cal_sum[u][i] += values[u][i] - med[i]
        self.cal_n += 1
        if self.cal_n < m.calibration_fixes:
            return
        n = float(self.cal_n)
        self.calibration = [[self.cal_sum[u][i] / n for i in range(3)] for u in range(UNITS)]
        self.calibrated = True
        # GNSS_CALIBRATED first, then a SENSOR_ISOLATED per receiver beyond the limit, in unit
        # order (section 12.5).
        events.append(("GNSS_CALIBRATED", max(abs(e) for c in self.calibration for e in c)))
        for u in range(UNITS):
            for i in range(3):
                self._decide("calibration offset", abs(self.calibration[u][i]), m.calibration_limit_m[i])
            if any(abs(self.calibration[u][i]) > m.calibration_limit_m[i] for i in range(3)):
                self.gnss.isolate(u, CALIBRATION, events)
                del values[u]  # it takes no part in this epoch either
        for u in values:
            for i in range(3):
                values[u][i] -= self.calibration[u][i]
        self.calibration_changed = True

    def _gnss_residuals(self, tau: int, values: dict):
        def evaluate():
            st = self._state_at(tau)
            if st is None:
                return None
            x, cov = st
            h, hm = ref.h_gnss_position(self.params, x)
            lo = self._innovation(cov, hm, [s * s for s in self.params.gnss_position_sigma_m])
            if lo is None:
                return None
            return {u: [values[u][i] - h[i] for i in range(3)] for u in values}, lo

        return evaluate

    # -- section 12.6: altimeters --

    def _altimeter(self, frame: dict, met_us: int, events: list):
        m, lim = self.mgmt, self.limits
        ep = self.alt_epochs
        for u in range(UNITS):
            count, valid = frame["altimeter_count"][u], bool(frame["altimeter_valid"][u])
            fresh = valid and count != self.prev_alt_count[u]
            self.prev_alt_count[u] = count
            if self.alt.isolated[u] or not fresh:
                continue  # no new sample: nothing to judge
            t = frame["altimeter_time_met_us"][u]
            z = frame["altimeter_range_m"][u]
            self._decide("altimeter range low", z, lim.altimeter_low)
            self._decide("altimeter range high", z, lim.altimeter_high)
            ok = math.isfinite(z) and lim.altimeter_low <= z <= lim.altimeter_high
            ep.offer(self.alt, u, t, z, ok, met_us, events)
        epoch = ep.take(self.alt, met_us)
        if epoch is None:
            return None
        tau, samples = epoch
        r = self._attitude()
        c = r[2][2]
        self._decide("altimeter tilt", c, ref.ieee_cos(self.params.altimeter_max_tilt_rad))
        if not c >= ref.ieee_cos(self.params.altimeter_max_tilt_rad):
            return None  # the filter ignores the altimeters at this tilt (section 5.3): no comparison
        za = ref.dot(r[2], m.altimeter_mount_body_m[0])
        values = {}
        for u, z in samples.items():
            zu = ref.dot(r[2], m.altimeter_mount_body_m[u])
            values[u] = [z + (za - zu) / c]
        fused = self.alt.compare_and_fuse(values, events, self._alt_residuals(tau, values))
        if fused is None:
            return None
        return tau, fused[0]

    def _alt_residuals(self, tau: int, values: dict):
        def evaluate():
            st = self._state_at(tau)
            if st is None:
                return None
            x, cov = st
            h, hm, _ = ref.h_altimeter(self.params, x)
            s = self.params.altimeter_sigma_m
            lo = self._innovation(cov, hm, [s * s])
            if lo is None:
                return None
            return {u: [values[u][0] - h] for u in values}, lo

        return evaluate

    # -- section 12.8: monitors --

    def _monitors(self, events: list) -> None:
        m, p = self.mgmt, self.params
        for kind, d2, _ in self.nis_trace:
            if kind == "gnss_position":
                self.gnss_nis.append(d2)
            elif kind == "altimeter":
                self.alt_nis.append(d2)
        if self.outer_trace is not None:
            self.outer_trace.extend(self.nis_trace)
        self.nis_trace.clear()
        del self.gnss_nis[: max(0, len(self.gnss_nis) - m.nis_window)]
        del self.alt_nis[: max(0, len(self.alt_nis) - m.nis_window)]
        flags = 0
        x = self._estimate()
        if x is not None:
            for i in range(3):
                self._decide("gnss bias monitor", abs(x.bp[i]), m.gnss_bias_limit_sigmas * p.gnss_bias_sigma_m[i])
            self._decide("altimeter bias monitor", abs(x.bh), m.altimeter_bias_limit_sigmas * p.altimeter_bias_sigma_m)
            if any(abs(x.bp[i]) > m.gnss_bias_limit_sigmas * p.gnss_bias_sigma_m[i] for i in range(3)):
                flags |= GNSS_BIAS_FLAG
            if abs(x.bh) > m.altimeter_bias_limit_sigmas * p.altimeter_bias_sigma_m:
                flags |= ALTIMETER_BIAS_FLAG
        if len(self.gnss_nis) == m.nis_window:
            self._decide("gnss nis monitor", window_mean([[e] for e in self.gnss_nis], 0), m.gnss_nis_limit)
        if len(self.alt_nis) == m.nis_window:
            self._decide("altimeter nis monitor", window_mean([[e] for e in self.alt_nis], 0), m.altimeter_nis_limit)
        if len(self.gnss_nis) == m.nis_window and window_mean([[e] for e in self.gnss_nis], 0) > m.gnss_nis_limit:
            flags |= GNSS_NIS_FLAG
        if len(self.alt_nis) == m.nis_window and window_mean([[e] for e in self.alt_nis], 0) > m.altimeter_nis_limit:
            flags |= ALTIMETER_NIS_FLAG
        if flags != self.flags:
            events.append(("NAV_MONITOR_CHANGE", float(flags)))
        self.flags = flags

    # -- the step --

    def step(self, frame: dict) -> tuple[ref.NavRecord, MgmtRecord | None]:
        """One SensorFrame (every wire field, navfiles.read_sensor_log(per_unit=True))."""
        if not self.on:
            return self.nav.step(navfiles.unit_view(frame)), None
        if self.nav.prev_met_us is not None and frame["met_us"] <= self.nav.prev_met_us:
            # Ignored (section 4.2): management changes nothing either, and its record repeats
            # the previous one, the fused frame included (section 12.1).
            fused = dict(self.last_fused, tick=frame["tick"], met_us=frame["met_us"])
            return self.nav.step(fused), self._record([], fused)
        events: list = []
        self.state_cache = {}
        kinds = ((self.imu, KIND_IMU), (self.gnss, KIND_GNSS), (self.alt, KIND_ALTIMETER))
        before = [k.live() for k, _ in kinds]
        self.calibration_changed = False
        imu = self._imu(frame, events)
        self.frame_imu = imu
        omega = imu[3:6] if imu is not None else self.omega
        g = self._gnss(frame, frame["met_us"], omega, events)
        if g is not None:
            tau, v = g
            fg = self.fused_gnss
            fg.update(valid=True, count=(fg["count"] + 1) & 0xFFFFFFFF, time=tau,
                      position=v[0:3], velocity=v[3:6])
        a = self._altimeter(frame, frame["met_us"], events)
        if a is not None:
            tau, z = a
            fa = self.fused_alt
            fa.update(valid=True, count=(fa["count"] + 1) & 0xFFFFFFFF, time=tau, range=z)
        # Section 12.7: a changed set widens the bias sigma of its kind, once per frame, before
        # the filter step; so does the completed GNSS calibration.
        for (k, kind), live in zip(kinds, before):
            if k.live() != live or (kind == KIND_GNSS and self.calibration_changed):
                self._inflate(kind)
        fused = self._fused_frame(frame, imu)
        self.last_fused = fused
        record = self.nav.step(fused)
        self._monitors(events)
        return record, self._record(events, fused)

    def _fused_frame(self, frame: dict, imu) -> dict:
        fg, fa = self.fused_gnss, self.fused_alt
        return {
            "tick": frame["tick"],
            "met_us": frame["met_us"],
            "imu_specific_force_mps2": imu[0:3] if imu is not None else [0.0] * 3,
            "imu_angular_rate_radps": imu[3:6] if imu is not None else [0.0] * 3,
            "imu_valid": imu is not None,
            "gnss_position_m": list(fg["position"]),
            "gnss_velocity_mps": list(fg["velocity"]),
            "gnss_valid": fg["valid"],
            "gnss_fix_count": fg["count"],
            "gnss_time_met_us": fg["time"],
            "altimeter_range_m": fa["range"],
            "altimeter_valid": fa["valid"],
            "altimeter_count": fa["count"],
            "altimeter_time_met_us": fa["time"],
        }

    def _record(self, events: list, fused: dict) -> MgmtRecord:
        kinds = (self.imu, self.gnss, self.alt)
        return MgmtRecord(
            set_status=[k.set_status() for k in kinds],
            health=[list(k.health) for k in kinds],
            isolation=[list(k.reason) for k in kinds],
            statistic=[list(k.statistic) for k in kinds],
            excluded=[list(k.excluded) for k in kinds],
            gnss_calibrated=self.calibrated,
            gnss_calibration_m=[list(c) for c in self.calibration],
            monitor_flags=self.flags,
            events=events,
            fused={k: (list(v) if isinstance(v, list) else v) for k, v in fused.items()
                   if k not in ("tick", "met_us")},
        )
