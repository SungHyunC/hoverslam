"""Tests of the navigation reference filter and its reference vector.

    python3 -m unittest discover -s tools/nav -v
"""

from __future__ import annotations

import json
import math
import struct
import sys
import tomllib
import unittest
from pathlib import Path
from unittest import mock

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import hs_nav_ref as ref  # noqa: E402
import make_reference_vector as gen  # noqa: E402

ROOT = HERE.parent.parent
VECTOR = ROOT / "interface" / "nav" / "reference_vector.json"


def params() -> ref.Params:
    return gen.load_params()


def sample_state() -> ref.State:
    q = gen.quat_from_rpy(0.2, -0.15, 0.7)
    return ref.State(
        p=[3.0, -2.0, 12.0],
        v=[1.5, -0.5, 2.0],
        q=q,
        ba=[0.01, -0.02, 0.005],
        bg=[0.001, 0.002, -0.0015],
        bp=[0.2, -0.15, 0.35],
        bh=0.012,
    )


def numeric_jacobian(fn, x: ref.State, eps: float = 1e-6):
    """d fn(x (+) dx) / d dx by central differences over the error states."""
    cols = []
    for j in range(ref.N):
        dx = [0.0] * ref.N
        dx[j] = eps
        hp = fn(ref.inject(x, dx))
        dx[j] = -eps
        hm = fn(ref.inject(x, dx))
        cols.append([(a - b) / (2 * eps) for a, b in zip(hp, hm)])
    return ref.transpose(cols)


class Jacobians(unittest.TestCase):
    """The analytic H matrices of section 5 against finite differences."""

    def assert_close(self, analytic, numeric, tol=1e-6):
        for i, (ra, rn) in enumerate(zip(analytic, numeric)):
            for j, (a, n) in enumerate(zip(ra, rn)):
                self.assertAlmostEqual(a, n, delta=tol * max(1.0, abs(n)), msg=f"H[{i}][{j}]")

    def test_gnss_position(self):
        p, x = params(), sample_state()
        _, hm = ref.h_gnss_position(p, x)
        self.assert_close(hm, numeric_jacobian(lambda s: ref.h_gnss_position(p, s)[0], x))

    def test_gnss_velocity(self):
        p, x = params(), sample_state()
        w = [0.3, -0.2, 0.1]
        _, hm = ref.h_gnss_velocity(p, x, w)
        self.assert_close(hm, numeric_jacobian(lambda s: ref.h_gnss_velocity(p, s, w)[0], x))

    def test_zupt(self):
        p, x = params(), sample_state()
        w = [0.3, -0.2, 0.1]
        _, hm = ref.h_zupt(p, x, w)
        self.assert_close(hm, numeric_jacobian(lambda s: ref.h_zupt(p, s, w)[0], x))

    def test_zupt_is_the_velocity_of_the_base_center(self):
        """A vehicle rocking about its resting base center predicts zero (section 5.4)."""
        p = params()
        q = gen.quat_from_rpy(0.02, -0.01, 0.3)
        w_true = [0.004, -0.003, 0.002]
        bg = [1e-5, -2e-5, 3e-5]
        arm = [0.0, 0.0, p.com_height_above_base_m]  # the CoM above the base
        v = ref.matvec(ref.rot(q), ref.cross(w_true, arm))
        x = ref.State(p=[0.0, 0.0, 3.0], v=v, q=q, ba=[0.0] * 3, bg=bg, bp=[0.1, 0.2, 0.3], bh=0.01)
        h, _ = ref.h_zupt(p, x, [w_true[i] + bg[i] for i in range(3)])
        for e in h:
            self.assertAlmostEqual(e, 0.0, delta=1e-15)
        self.assertGreater(ref.norm3(v), 0.01)

    def test_altimeter(self):
        p, x = params(), sample_state()
        _, hm, _ = ref.h_altimeter(p, x)
        self.assert_close(hm, numeric_jacobian(lambda s: [ref.h_altimeter(p, s)[0]], x))

    def test_altimeter_range_is_the_slant_range_plus_the_bias(self):
        p = params()
        x = sample_state()
        h, _, c = ref.h_altimeter(p, x)
        r = ref.rot(x.q)
        mount = [x.p[i] + ref.matvec(r, p.altimeter_mount_body_m)[i] for i in range(3)]
        beam = ref.matvec(r, [0.0, 0.0, -1.0])
        hit = [mount[i] + (h - x.bh) * beam[i] for i in range(3)]
        self.assertAlmostEqual(hit[2], 0.0, places=12)
        self.assertAlmostEqual(c, r[2][2])

    def test_gnss_position_is_the_antenna_plus_the_bias(self):
        p = params()
        x = sample_state()
        h, _ = ref.h_gnss_position(p, x)
        ant = ref.matvec(ref.rot(x.q), p.gnss_antenna_body_m)
        for i in range(3):
            self.assertAlmostEqual(h[i], x.p[i] + ant[i] + x.bp[i], places=12)

    def test_transition_matrix_is_first_order_accurate(self):
        """F of section 3.3 predicts how a small error propagates, to O(dt^2)."""
        p, x = params(), sample_state()
        f_meas, w_meas, dt = [0.5, -0.3, 11.0], [0.2, -0.1, 0.05], 0.01
        x1, rb, f, dq = ref.propagate_state(x, f_meas, w_meas, dt, p.g0_mps2)
        fm = ref.transition_matrix(rb, f, dq, dt)

        def err(a: ref.State, b: ref.State):
            dq_ = ref.qmul([b.q[0], -b.q[1], -b.q[2], -b.q[3]], a.q)
            if dq_[0] < 0:
                dq_ = [-e for e in dq_]
            th = [2.0 * e for e in dq_[1:]]
            return (
                [a.p[i] - b.p[i] for i in range(3)]
                + [a.v[i] - b.v[i] for i in range(3)]
                + th
                + [a.ba[i] - b.ba[i] for i in range(3)]
                + [a.bg[i] - b.bg[i] for i in range(3)]
                + [a.bp[i] - b.bp[i] for i in range(3)]
                + [a.bh - b.bh]
            )

        eps = 1e-5
        for j in range(ref.N):
            dx = [0.0] * ref.N
            dx[j] = eps
            xp, *_ = ref.propagate_state(ref.inject(x, dx), f_meas, w_meas, dt, p.g0_mps2)
            col = [e / eps for e in err(xp, x1)]
            for i in range(ref.N):
                self.assertAlmostEqual(fm[i][j], col[i], delta=2e-3, msg=f"F[{i}][{j}]")


class Pieces(unittest.TestCase):
    def test_exp_small_angle_branch_is_continuous(self):
        for t in (0.5e-6, 0.999999e-6, 1e-6, 2e-6):
            phi = [t * 0.6, -t * 0.8, 0.0]
            q = ref.qexp(phi)
            exact = [math.cos(0.5 * t), math.sin(0.5 * t) * 0.6, -math.sin(0.5 * t) * 0.8, 0.0]
            for a, b in zip(q, exact):
                self.assertAlmostEqual(a, b, delta=1e-15)

    def test_alignment_levels_from_gravity(self):
        p = params()
        q_true = gen.quat_from_rpy(0.03, -0.02, p.initial_yaw_rad)
        f = ref.matvec(ref.transpose(ref.rot(q_true)), [0.0, 0.0, p.g0_mps2])
        nav = ref.NavFilter(p)
        frame = {
            "tick": 0, "met_us": 0, "imu_valid": True,
            "imu_specific_force_mps2": f, "imu_angular_rate_radps": [0.0, 0.0, 0.0],
            "gnss_position_m": [0.0] * 3, "gnss_velocity_mps": [0.0] * 3, "gnss_valid": False,
            "gnss_fix_count": 0, "gnss_time_met_us": 0, "altimeter_range_m": 0.0,
            "altimeter_valid": False, "altimeter_count": 0, "altimeter_time_met_us": 0,
        }
        for n in range(p.alignment_frames):
            frame = dict(frame, tick=10 * n, met_us=10_000 * n)
            rec = nav.step(frame)
            expect = ref.NOMINAL if n == p.alignment_frames - 1 else ref.ALIGNING
            self.assertEqual(rec.nav_status, expect)
        for a, b in zip(nav.x.q, q_true):
            self.assertAlmostEqual(a, b, delta=1e-12)
        self.assertAlmostEqual(nav.x.p[2], p.com_height_above_base_m * ref.rot(q_true)[2][2], places=12)

    def test_extreme_finite_inputs_give_ieee_results_not_exceptions(self):
        """Section 8.1: NaN or an infinity where Python's math raises, as in C++ and Rust."""
        self.assertTrue(math.isnan(ref.ieee_sqrt(-1.0)))
        self.assertEqual(ref.ieee_sqrt(2.0), math.sqrt(2.0))
        self.assertEqual(math.copysign(1.0, ref.ieee_sqrt(-0.0)), -1.0)
        self.assertTrue(math.isnan(ref.ieee_sin(math.inf)) and math.isnan(ref.ieee_cos(-math.inf)))
        self.assertEqual((ref.ieee_sin(0.3), ref.ieee_cos(0.3)), (math.sin(0.3), math.cos(0.3)))
        self.assertEqual((ref.ieee_div(1.0, 0.0), ref.ieee_div(1.0, -0.0)), (math.inf, -math.inf))
        self.assertEqual(ref.ieee_div(-2.0, 0.0), -math.inf)
        self.assertTrue(math.isnan(ref.ieee_div(0.0, 0.0)) and math.isnan(ref.ieee_div(math.nan, 0.0)))
        self.assertEqual(ref.ieee_div(3.0, 2.0), 1.5)
        # An invalid operation gives the hardware's NaN (as in C++ and Rust); a NaN argument passes through.
        bits = lambda x: struct.pack("<d", x)  # noqa: E731
        hardware_nan = bits(math.inf - math.inf)
        for result in (ref.ieee_sqrt(-1.0), ref.ieee_sin(math.inf), ref.ieee_cos(-math.inf), ref.ieee_div(0.0, -0.0)):
            self.assertEqual(bits(result), hardware_nan)
        payload = struct.unpack("<d", struct.pack("<Q", 0x7FF8_0000_0000_0123))[0]
        for result in (ref.ieee_sqrt(payload), ref.ieee_sin(payload), ref.ieee_div(payload, 0.0),
                       ref.ieee_atan2(payload, 1.0), ref.ieee_atan2(-math.nan, payload)):
            self.assertEqual(bits(result), bits(payload))
        self.assertEqual(ref.ieee_atan2(1.0, -2.0), math.atan2(1.0, -2.0))
        # A finite rotation vector whose norm overflows.
        self.assertTrue(all(math.isnan(e) for e in ref.qexp([1e300, 0.0, 0.0])))
        p = params()
        at_rest = {
            "imu_valid": True, "imu_specific_force_mps2": [0.0, 0.0, p.g0_mps2],
            "imu_angular_rate_radps": [0.0, 0.0, 0.0],
            "gnss_position_m": [0.0] * 3, "gnss_velocity_mps": [0.0] * 3, "gnss_valid": False,
            "gnss_fix_count": 0, "gnss_time_met_us": 0, "altimeter_range_m": 0.0,
            "altimeter_valid": False, "altimeter_count": 0, "altimeter_time_met_us": 0,
        }

        def last_record(frames: int, **changes):
            nav = ref.NavFilter(p)
            for n in range(frames):
                frame = dict(at_rest, tick=10 * n, met_us=10_000 * n)
                for key, value in changes.items():
                    frame[key] = value(n)
                rec = nav.step(frame)
            return rec

        # A usable gyro sample of 1e300 rad/s after alignment: Exp of an
        # infinite angle (sin and cos of infinity).
        start = p.alignment_frames + 2
        rec = last_record(start + 2 * p.lag_frames,
                          imu_angular_rate_radps=lambda n: [1e300, 0.0, 0.0] if n >= start else [0.0] * 3)
        self.assertTrue(math.isnan(rec.state[6]))
        # A mean specific force of 0 during alignment: levelling divides 0 by 0.
        rec = last_record(p.alignment_frames, imu_specific_force_mps2=lambda n: [0.0, 0.0, 0.0])
        self.assertEqual(rec.nav_status, ref.NOMINAL)
        self.assertTrue(all(math.isnan(e) for e in rec.state[6:10]))

    def test_cholesky_failure_and_nan_are_rejections(self):
        x = sample_state()
        cov = ref.zeros(ref.N, ref.N)  # S = R = 0: not positive definite
        hm = ref.zeros(1, ref.N)
        hm[0][2] = 1.0
        _, _, ok = ref.update(x, cov, [1.0], [0.0], hm, [0.0], 10.0)
        self.assertFalse(ok)
        cov = ref.eye(ref.N)
        _, _, ok = ref.update(x, cov, [float("nan")], [0.0], hm, [1.0], 10.0)
        self.assertFalse(ok)

    def test_another_vehicle_schema_is_refused(self):
        load = {}
        for name in ("vehicle", "site", "nav"):
            with open(ROOT / "config" / f"{name}.toml", "rb") as f:
                load[name] = tomllib.load(f)
        ref.params_from_config(load["vehicle"], load["site"], load["nav"])
        load["vehicle"]["vehicle"]["schema_version"] = 2
        with self.assertRaisesRegex(ValueError, "unsupported vehicle schema_version 2"):
            ref.params_from_config(load["vehicle"], load["site"], load["nav"])

    def test_nav_toml_has_exactly_the_documented_keys(self):
        with open(ROOT / "config" / "nav.toml", "rb") as f:
            nav = tomllib.load(f)
        self.assertEqual(
            {k: sorted(v) for k, v in nav.items()},
            {k: sorted(v) for k, v in ref.NAV_KEYS.items()},
        )
        ref.validate_nav(nav)

    def test_bias_prior_is_what_the_dispersed_scenarios_draw(self):
        """The GNSS and altimeter bias sigmas of nav.toml are the sigmas with which the
        dispersed scenarios draw the biases (section 3.4): a change to one needs the other."""
        with open(ROOT / "config" / "nav.toml", "rb") as f:
            align = tomllib.load(f)["alignment"]
        drawn, unbiased = [], []
        for path in sorted((ROOT / "sim" / "scenarios").glob("*.toml")):
            with open(path, "rb") as f:
                d = tomllib.load(f).get("dispersions", {})
            if not d.get("enabled") or "gnss_position_bias_horizontal_m" not in d:
                continue
            h = d["gnss_position_bias_horizontal_m"]["sigma"]
            v = d["gnss_position_bias_vertical_m"]["sigma"]
            self.assertEqual(align["altimeter_bias_sigma_m"], d["altimeter_bias_m"]["sigma"], path.name)
            if h == v == 0.0:
                # The receiver-bias dispersion turned off on purpose (precision_landing_gnss_unbiased,
                # fdir.md case S9c): no receiver bias is drawn, so there is no GNSS prior to match
                # (the altimeter's is checked above).
                unbiased.append(path.stem)
                continue
            drawn.append(path.stem)
            self.assertEqual(align["gnss_bias_sigma_m"], [h, h, v], path.name)
        self.assertIn("hover_dispersed", drawn)
        self.assertEqual(unbiased, ["precision_landing_gnss_unbiased"])

    def test_nav_toml_validation(self):
        """Section 9.2, the same checks as crates/hs-navcfg and fsw's loader."""
        with open(ROOT / "config" / "nav.toml", "rb") as f:
            base = tomllib.load(f)

        def bad(sec, key, value):
            nav = {k: dict(v) for k, v in base.items()}
            if value is None:
                del nav[sec][key]
            else:
                nav[sec][key] = value
            with self.assertRaises(ValueError, msg=f"{sec}.{key} = {value!r}"):
                ref.validate_nav(nav)

        bad("fusion", "lag_frames", 6)  # 50 ms < 60 ms
        bad("fusion", "lag_frames", 7.0)  # not an integer
        bad("fusion", "max_gnss_latency_s", 0.0601)
        bad("zupt", "sigma_mps", 0.0)
        bad("zupt", "window_frames", None)
        bad("zupt", "extra", 1)
        bad("recovery", "confirm_fixes", 0)
        bad("recovery", "altimeter_reject_limit", 0)
        bad("altimeter", "max_tilt_rad", 1.6)
        bad("nav", "schema_version", 1)
        bad("alignment", "gnss_bias_sigma_m", [0.3, 0.0, 0.5])
        bad("alignment", "gnss_bias_sigma_m", [0.3, 0.3])
        bad("alignment", "altimeter_bias_sigma_m", 0.0)
        bad("process", "gnss_bias_random_walk_m_rts", -1e-3)
        bad("process", "altimeter_bias_random_walk_m_rts", float("nan"))
        bad("process", "accel_bias_random_walk_mps2_rts", 0.0)
        # At most 3600 s, checked before seconds_to_us converts them.
        bad("fusion", "gnss_outage_degraded_s", 3600.000001)
        bad("fusion", "gnss_outage_degraded_s", 1e300)
        bad("fusion", "max_gnss_latency_s", 3600.000001)
        bad("fusion", "max_gnss_latency_s", 1e300)
        ok = {k: dict(v) for k, v in base.items()}
        ok["fusion"]["max_gnss_latency_s"] = 0.0600004  # rounds to 60000 us
        ref.validate_nav(ok)
        # A bias random walk of 0 makes the bias a random constant (section 9.2).
        ok["process"]["gnss_bias_random_walk_m_rts"] = 0.0
        ok["process"]["altimeter_bias_random_walk_m_rts"] = 0.0
        ref.validate_nav(ok)
        ok["fusion"]["gnss_outage_degraded_s"] = 3600.0
        ref.validate_nav(ok)
        ok["fusion"]["gnss_outage_degraded_s"] = 3600.000001
        with self.assertRaisesRegex(ValueError, "gnss_outage_degraded_s must be at most 3600"):
            ref.validate_nav(ok)
        ok["fusion"]["gnss_outage_degraded_s"] = 1.0
        ok["fusion"]["max_gnss_latency_s"] = 3600.000001
        with self.assertRaisesRegex(ValueError, r"max_gnss_latency_s must be in \[0, 3600\]"):
            ref.validate_nav(ok)

    def test_interval_is_integer_subtraction_then_scale(self):
        big = 2**53 + 10_000
        self.assertEqual(ref.interval_s(big, 2**53), 10_000 * 1e-6)
        self.assertEqual(ref.interval_s(30_000, 10_000), 20_000 * 1e-6)

    def test_gnss_reset_sets_position_velocity_and_covariance(self):
        """Section 7.4: the reset state reproduces the fix exactly through h()."""
        p = params()
        nav = ref.NavFilter(p)
        nav.x = sample_state()
        nav.cov = ref.eye(ref.N)
        for i in range(ref.N):
            for j in range(ref.N):
                nav.cov[i][j] = 0.01 if i != j else 1e-6
        nav.cov[ref.BP][ref.BP] = 0.04  # sigma of the east GNSS bias 0.2 m
        before = [row[:] for row in nav.cov]
        w = [0.3, -0.2, 0.1]
        e = ref.Epoch(1_000_000, [0.0, 0.0, 9.8], w, held=False, zupt=False,
                      gnss={"time": 1_000_000, "position": [1.0, 2.0, 30.0],
                            "velocity": [0.5, -0.5, 1.0]})
        nav._gnss_reset(e)
        h, _ = ref.h_gnss_position(p, nav.x)
        for a, b in zip(h, e.gnss["position"]):
            self.assertAlmostEqual(a, b, places=12)
        h, _ = ref.h_gnss_velocity(p, nav.x, w)
        for a, b in zip(h, e.gnss["velocity"]):
            self.assertAlmostEqual(a, b, places=12)
        c = nav.cov
        # The position error is -(GNSS bias error) - (fix noise): the position block is the
        # bias block plus the fix's variance, its row is minus the bias row against every
        # state from the attitude on, and it is uncorrelated with the velocity.
        s = p.gnss_position_sigma_m
        for i in range(3):
            for j in range(3):
                self.assertEqual(c[i][j], before[ref.BP + i][ref.BP + j] + (s[i] * s[i] if i == j else 0.0))
                self.assertEqual(c[i][3 + j], 0.0)
                self.assertEqual(c[3 + j][i], 0.0)
            for j in range(ref.TH, ref.N):
                self.assertEqual(c[i][j], -before[ref.BP + i][j])
                self.assertEqual(c[j][i], c[i][j])
        self.assertEqual(c[0][0], 0.04 + 0.25)
        self.assertEqual(c[2][2], 1e-6 + 1.0)
        self.assertEqual(c[0][ref.BP], -0.04)  # P[p, b_p] = -P[b_p, b_p]
        # The velocity takes the fix's variance only.
        for i in range(3, 6):
            for j in range(ref.N):
                self.assertEqual(c[i][j], 0.05 * 0.05 if i == j else 0.0)
                self.assertEqual(c[j][i], c[i][j])
        self.assertEqual(c[6][6], 0.05 * 0.05)  # floored
        self.assertEqual(c[6][7], 0.01)  # attitude cross terms kept
        self.assertEqual(c[ref.BP][ref.BP], 0.04)  # the bias block is kept
        self.assertEqual((nav.invalid, nav.confirm, nav.counts[ref.NAV_RESETS]), (True, 0, 1))


def bits(values) -> bytes:
    """The IEEE 754 bit patterns of the floats, so that signed zeros and NaN payloads compare too."""
    return struct.pack(f"<{len(values)}d", *values)


def flat(m) -> list:
    return [e for row in m for e in row]


def record_bits(rec: ref.NavRecord):
    return (rec.tick, rec.met_us, rec.nav_status, rec.fused_met_us, tuple(rec.counts),
            bits(rec.state), bits(rec.covariance))


def at_rest_frames(p: ref.Params, frames: int, start: int, **after_start) -> list:
    """The vehicle at rest on the pad, with the given IMU values from frame `start` on."""
    out = []
    for n in range(frames):
        frame = {
            "tick": 10 * n, "met_us": 10_000 * n,
            "imu_valid": True, "imu_specific_force_mps2": [0.0, 0.0, p.g0_mps2],
            "imu_angular_rate_radps": [0.0, 0.0, 0.0],
            "gnss_position_m": [0.0] * 3, "gnss_velocity_mps": [0.0] * 3, "gnss_valid": False,
            "gnss_fix_count": 0, "gnss_time_met_us": 0, "altimeter_range_m": 0.0,
            "altimeter_valid": False, "altimeter_count": 0, "altimeter_time_met_us": 0,
        }
        if n >= start:
            frame.update(after_start)
        out.append(frame)
    return out


class StructuralZeros(unittest.TestCase):
    """The products skip structural zeros only where every sum stays bit-identical (section 8.1)."""

    def test_every_element_outside_a_pattern_is_zero(self):
        p, x = params(), sample_state()
        w = [0.2, -0.1, 0.05]
        _, rb, f, dq = ref.propagate_state(x, [0.5, -0.3, 11.0], w, 0.01, p.g0_mps2)
        cases = [
            ("F", ref.transition_matrix(rb, f, dq, 0.01), ref.F_ROWS),
            ("H of the GNSS position", ref.h_gnss_position(p, x)[1], ref.H_GNSS_POSITION_ROWS),
            ("H of the GNSS velocity", ref.h_gnss_velocity(p, x, w)[1], ref.H_POINT_VELOCITY_ROWS),
            ("H of the ZUPT", ref.h_zupt(p, x, w)[1], ref.H_POINT_VELOCITY_ROWS),
            ("H of the altimeter", ref.h_altimeter(p, x)[1], ref.H_ALTIMETER_ROWS),
        ]
        for name, m, rows in cases:
            self.assertEqual(len(m), len(rows), name)
            for i, (row, ks) in enumerate(zip(m, rows)):
                self.assertEqual(list(ks), sorted(set(ks)), f"{name}, row {i}: ascending, no repeats")
                for j, e in enumerate(row):
                    if j not in ks:
                        self.assertEqual(e, 0.0, f"{name}[{i}][{j}]")

    def test_a_product_is_the_full_sum_bit_for_bit(self):
        """Also with an infinity or a NaN in a factor, where a skipped term would be NaN."""
        p, x = params(), sample_state()
        _, rb, f, dq = ref.propagate_state(x, [0.5, -0.3, 11.0], [0.2, -0.1, 0.05], 0.01, p.g0_mps2)
        fm = ref.transition_matrix(rb, f, dq, 0.01)
        cov = [[math.sin(1.0 + 19 * i + j) for j in range(ref.N)] for i in range(ref.N)]
        for bad in (None, math.inf, math.nan):
            c = [row[:] for row in cov]
            if bad is not None:
                c[ref.TH][0] = bad  # meets a structural zero in every row of F but the attitude rows
            full = (ref.matmul(fm, c), ref.matmul(c, ref.transpose(fm)))
            skip = (ref.matmul(fm, c, a_rows=ref.F_ROWS), ref.matmul(c, ref.transpose(fm), b_cols=ref.F_ROWS))
            for s, u in zip(skip, full):
                self.assertEqual(bits(flat(s)), bits(flat(u)), bad)
            if bad is not None:
                # What the finiteness check prevents: skipping 0 * c[TH][0] would leave
                # a finite value where the full sum is NaN.
                self.assertTrue(math.isnan(full[0][ref.BA][0]))
                self.assertTrue(math.isfinite(ref._matmul_rows(fm, ref.F_ROWS, c)[ref.BA][0]))
        with self.assertRaises(ValueError):
            ref.matmul(fm, fm, a_rows=ref.F_ROWS, b_cols=ref.F_ROWS)

    def test_runs_are_bit_identical_with_and_without_the_skip(self):
        """The vector's frames, and extreme inputs that put an infinity or a NaN into the covariance.

        Bit for bit, NaN signs and payloads included: both runs are this implementation, with one
        operand order. Section 8.3 does not compare NaNs (a NaN never agrees).
        """
        doc = json.loads(VECTOR.read_text(encoding="utf-8"))
        p = ref.Params.from_dict(doc["params"])
        start, n = p.alignment_frames + 2, p.alignment_frames + 4 * p.lag_frames
        runs = {
            "the vector": (doc["frames"], False),
            # The attitude becomes NaN (Exp of an infinite angle), then F and P.
            "a gyro sample of 1e300 rad/s": (
                at_rest_frames(p, n, start, imu_angular_rate_radps=[1e300, 0.0, 0.0]), True),
            # F stays finite; F P Fᵀ overflows to infinities in P.
            "a specific force of 1e300 m/s²": (
                at_rest_frames(p, n, start, imu_specific_force_mps2=[1e300, 0.0, 0.0]), True),
        }
        for name, (frames, extreme) in runs.items():
            records = ref.run(p, frames)
            skip = [record_bits(r) for r in records]
            with mock.patch.object(ref, "SKIP_STRUCTURAL_ZEROS", False):
                full = [record_bits(r) for r in ref.run(p, frames)]
            self.assertEqual(len(skip), len(frames))
            for a, b in zip(skip, full):
                self.assertEqual(a, b, f"{name}, tick {b[0]}")
            if extreme:
                self.assertFalse(all(math.isfinite(e) for e in records[-1].covariance), name)
                # Without the finiteness check the skip would change the records.
                with mock.patch.object(ref, "_finite_matrix", lambda m: True):
                    unchecked = [record_bits(r) for r in ref.run(p, frames)]
                self.assertNotEqual(unchecked, full, name)


class ReferenceVector(unittest.TestCase):
    """The committed vector is what the reference filter computes (section 11.1)."""

    @classmethod
    def setUpClass(cls):
        with open(VECTOR, encoding="utf-8") as f:
            cls.doc = json.load(f)

    def test_params_match_the_repository_config(self):
        self.assertEqual(self.doc["params"], params().to_dict())
        for name, h in self.doc["config_hashes"].items():
            self.assertEqual(h, gen.config_hash(ROOT / "config" / f"{name}.toml"), name)

    def test_inputs_regenerate(self):
        frames = gen.synthesize(params())
        self.assertEqual(len(frames), len(self.doc["frames"]))
        for a, b in zip(frames, self.doc["frames"]):
            for k, v in b.items():
                if isinstance(v, list):
                    for x, y in zip(a[k], v):
                        self.assertAlmostEqual(x, y, delta=1e-12 * max(1.0, abs(y)), msg=k)
                elif isinstance(v, float):
                    self.assertAlmostEqual(a[k], v, delta=1e-12 * max(1.0, abs(v)), msg=k)
                else:
                    self.assertEqual(a[k], v, k)

    def test_reference_filter_reproduces_the_expected_output(self):
        """The conformance check of section 8, applied to this implementation."""
        tol = self.doc["tolerance"]
        p = ref.Params.from_dict(self.doc["params"])
        records = ref.run(p, self.doc["frames"])
        self.assertEqual(len(records), len(self.doc["expected"]))
        # Largest deviation of each kind, relative to the scale its tolerance multiplies
        # (|expected| + sigma, 1, sqrt(P_ii P_jj)), printed so a pass shows its margin.
        worst = {"state_relative": (0.0, ""), "quaternion_absolute": (0.0, ""), "covariance_relative": (0.0, "")}

        def note(kind: str, value: float, where: str) -> None:
            if value > worst[kind][0]:
                worst[kind] = (value, where)

        for rec, exp in zip(records, self.doc["expected"]):
            where = f"tick {exp['tick']}"
            self.assertEqual(
                (rec.tick, rec.met_us, rec.nav_status, rec.fused_met_us, rec.counts),
                (exp["tick"], exp["met_us"], exp["nav_status"], exp["fused_met_us"], exp["counts"]),
                where,
            )
            sig = [math.sqrt(rec.covariance[ref.N * i - i * (i - 1) // 2]) for i in range(ref.N)]
            # State index -> error-state index for the sigma: q has 4 entries, 3 errors.
            sigma = sig[0:6] + [0.0] * 4 + sig[9:]
            for i, (a, b) in enumerate(zip(rec.state, exp["state"])):
                if 6 <= i < 10:
                    note("quaternion_absolute", abs(a - b), f"{where}, state {i}")
                    self.assertLessEqual(abs(a - b), tol["quaternion_absolute"], where)
                else:
                    scale = abs(b) + sigma[i]
                    if scale > 0.0:
                        note("state_relative", abs(a - b) / scale, f"{where}, state {i}")
                    self.assertLessEqual(abs(a - b), tol["state_relative"] * scale, where)
            if "covariance" in exp:
                c = exp["covariance"]
                diag = [c[ref.N * i - i * (i - 1) // 2] for i in range(ref.N)]
                k = 0
                for i in range(ref.N):
                    for j in range(i, ref.N):
                        scale = math.sqrt(diag[i] * diag[j])
                        if scale > 0.0:
                            note("covariance_relative", abs(rec.covariance[k] - c[k]) / scale, f"{where}, P[{i}][{j}]")
                        self.assertLessEqual(abs(rec.covariance[k] - c[k]), tol["covariance_relative"] * scale, where)
                        k += 1
        print(f"\nreference vector, {len(records)} frames: largest deviation against each tolerance")
        for kind, (value, where) in worst.items():
            print(f"  {kind}: {value:.3e} (tolerance {tol[kind]:.0e}){f', at {where}' if where else ''}")

    def test_every_frame_carries_the_covariance(self):
        self.assertTrue(all("covariance" in e for e in self.doc["expected"]))

    def test_every_gated_update_is_traced_with_its_kind(self):
        # The flight check's innovation statistic reads the GNSS position updates of the trace.
        p = ref.Params.from_dict(self.doc["params"])
        trace = []
        records = ref.run(p, self.doc["frames"], trace)
        counts = records[-1].counts
        traced = {}
        accepted = {}
        for kind, d2, gate in trace:
            traced[kind] = traced.get(kind, 0) + 1
            accepted[kind] = accepted.get(kind, 0) + (d2 <= gate)
        for kind, acc, rej in (("gnss_position", ref.GNSS_POS_ACCEPTED, ref.GNSS_POS_REJECTED),
                               ("gnss_velocity", ref.GNSS_VEL_ACCEPTED, ref.GNSS_VEL_REJECTED),
                               ("altimeter", ref.ALT_ACCEPTED, ref.ALT_REJECTED),
                               ("zupt", ref.ZUPT_ACCEPTED, ref.ZUPT_REJECTED)):
            # The vector never fails a factorization, so every update is traced.
            self.assertEqual(traced[kind], counts[acc] + counts[rej], kind)
            self.assertEqual(accepted[kind], counts[acc], kind)

    def test_scenario_exercises_every_path(self):
        exp = self.doc["expected"]
        frames = self.doc["frames"]
        statuses = [e["nav_status"] for e in exp]
        self.assertEqual(statuses[0], ref.UNINITIALIZED)
        self.assertEqual(set(statuses), {ref.UNINITIALIZED, ref.ALIGNING, ref.NOMINAL,
                                         ref.DEGRADED, ref.INVALID})
        first = next(i for i, e in enumerate(exp) if e["nav_status"] == ref.NOMINAL)
        self.assertEqual(exp[first]["met_us"], 1_200_000, "alignment restarted at frame 20")
        final = exp[-1]["counts"]
        for name in ("GNSS_POS_ACCEPTED", "GNSS_VEL_ACCEPTED", "ALT_ACCEPTED", "ZUPT_ACCEPTED"):
            self.assertGreater(final[getattr(ref, name)], 10, name)
        # The position outlier and 3 x 5 jump fixes.
        self.assertEqual(final[ref.GNSS_POS_REJECTED], 16)
        # The velocity outlier, and the fix measured as the tilt manoeuvre starts
        # (its lever-arm velocity uses a body rate the epoch's IMU mean lacks).
        self.assertEqual(final[ref.GNSS_VEL_REJECTED], 2)
        # The outlier; every sample against a reset to a jumped fix; the altimeter fault.
        self.assertEqual(final[ref.ALT_REJECTED], 134)
        self.assertEqual(final[ref.GNSS_LATE], 4, "late, off-grid, replaced, in the frame gap")
        self.assertEqual(final[ref.ALT_LATE], 2, "late and replaced")
        self.assertGreater(final[ref.ZUPT_REJECTED], 0, "after the IMU spike")
        self.assertEqual(final[ref.NAV_RESETS], 16)
        # Frame gap and the stale frame (ignored: repeats the previous output).
        mets = [f["met_us"] for f in frames]
        self.assertTrue(any(b - a > 10_000 for a, b in zip(mets, mets[1:])))
        stale = next(i for i in range(1, len(mets)) if mets[i] <= mets[i - 1])
        for k in ("nav_status", "fused_met_us", "state", "counts", "covariance"):
            self.assertEqual(exp[stale][k], exp[stale - 1][k], k)
        self._check_recovery(exp)
        # Velocity tracks the synthetic truth after liftoff.
        state = exp[-1]["state"]
        t = (exp[-1]["met_us"] * 1e-6) - gen.LIFTOFF_S
        for i in range(3):
            self.assertAlmostEqual(state[3 + i], gen.ACCEL_WORLD[i] * t, delta=0.3)

    def _check_recovery(self, exp):
        """The section 7.4 events of the vector, by frame (section 11.1)."""
        by_frame = {e["met_us"] // 10_000: e for e in exp}

        def at(n):
            e = by_frame[n]
            return e["nav_status"], e["counts"][ref.NAV_RESETS]

        # 5th rejection with a held IMU epoch in the buffer: INVALID, no reset;
        # the next usable fix resets.
        self.assertEqual(at(576), (ref.NOMINAL, 0))
        self.assertEqual(at(577), (ref.INVALID, 0))
        self.assertEqual(at(587), (ref.INVALID, 1))
        self.assertEqual(at(617), (ref.NOMINAL, 1))
        # Transient jump: reset to the bad fix, the altimeter drops the
        # confirmation, the next (bad) fix resets again, the good one is confirmed.
        self.assertEqual(at(697), (ref.INVALID, 2))
        self.assertEqual(at(707), (ref.INVALID, 3))
        self.assertEqual(at(717), (ref.INVALID, 4))
        self.assertEqual(at(746), (ref.INVALID, 4))
        self.assertEqual(at(747), (ref.NOMINAL, 4))
        # Altimeter fault with a healthy receiver: the 20th consecutive rejection
        # makes the filter INVALID without a reset; the next fix resets.
        self.assertEqual(at(795), (ref.NOMINAL, 4))
        self.assertEqual(at(796), (ref.INVALID, 4))
        self.assertEqual(at(797), (ref.INVALID, 5))
        self.assertEqual(at(867), (ref.NOMINAL, 9))
        # IMU hold: the fix fused at 887 is used up without a reset.
        self.assertEqual(at(887), (ref.INVALID, 9))
        self.assertEqual(at(897), (ref.INVALID, 10))
        # Permanent jump: INVALID to the end, a reset at every fix.
        self.assertEqual(at(997), (ref.INVALID, 11))
        self.assertTrue(all(e["nav_status"] == ref.INVALID for e in exp
                            if e["met_us"] >= 9_970_000))

    def test_altimeter_skip_paths_change_the_output(self):
        """Dropping the tilt check would fuse samples the vector skips."""
        p = ref.Params.from_dict(self.doc["params"])
        exp = self.doc["expected"]
        for patch in ("tilt",):
            orig = ref.h_altimeter

            def patched(pp, x, orig=orig, patch=patch):
                h, hm, c = orig(pp, x)
                return h, hm, 1.0

            ref.h_altimeter = patched
            try:
                recs = ref.run(p, self.doc["frames"])
            finally:
                ref.h_altimeter = orig
            self.assertNotEqual(recs[-1].counts, exp[-1]["counts"], patch)


if __name__ == "__main__":
    unittest.main()
