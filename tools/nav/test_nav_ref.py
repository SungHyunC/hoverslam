"""Tests of the navigation reference filter and its reference vector.

    python3 -m unittest discover -s tools/nav -v
"""

from __future__ import annotations

import json
import math
import sys
import tomllib
import unittest
from pathlib import Path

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
    )


def numeric_jacobian(fn, x: ref.State, eps: float = 1e-6):
    """d fn(x (+) dx) / d dx by central differences over the 15 error states."""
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

    def test_altimeter(self):
        p, x = params(), sample_state()
        _, hm, _ = ref.h_altimeter(p, x)
        self.assert_close(hm, numeric_jacobian(lambda s: [ref.h_altimeter(p, s)[0]], x))

    def test_altimeter_range_is_the_slant_range(self):
        p = params()
        x = sample_state()
        h, _, c = ref.h_altimeter(p, x)
        r = ref.rot(x.q)
        mount = [x.p[i] + ref.matvec(r, p.altimeter_mount_body_m)[i] for i in range(3)]
        beam = ref.matvec(r, [0.0, 0.0, -1.0])
        hit = [mount[i] + h * beam[i] for i in range(3)]
        self.assertAlmostEqual(hit[2], 0.0, places=12)
        self.assertAlmostEqual(c, r[2][2])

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

    def test_nav_toml_has_exactly_the_documented_keys(self):
        with open(ROOT / "config" / "nav.toml", "rb") as f:
            nav = tomllib.load(f)
        self.assertEqual(
            {k: sorted(v) for k, v in nav.items()},
            {
                "nav": ["schema_version"],
                "alignment": sorted(["frames", "initial_yaw_rad", "position_sigma_m",
                                     "velocity_sigma_mps", "tilt_sigma_rad", "yaw_sigma_rad"]),
                "process": sorted(["accel_bias_random_walk_mps2_rts",
                                   "gyro_bias_random_walk_radps_rts"]),
                "fusion": ["gnss_outage_degraded_s", "lag_frames"],
                "gating": ["altimeter_chi2", "gnss_position_chi2", "gnss_velocity_chi2"],
                "altimeter": ["max_tilt_rad", "min_range_m"],
            },
        )


class ReferenceVector(unittest.TestCase):
    """The committed vector is what the reference filter computes (section 11)."""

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
        for rec, exp in zip(records, self.doc["expected"]):
            where = f"tick {exp['tick']}"
            self.assertEqual(
                (rec.tick, rec.met_us, rec.nav_status, rec.fused_met_us, rec.counts),
                (exp["tick"], exp["met_us"], exp["nav_status"], exp["fused_met_us"], exp["counts"]),
                where,
            )
            sig = [math.sqrt(rec.covariance[ref.N * i - i * (i - 1) // 2]) for i in range(ref.N)]
            # State index -> error-state index for the sigma: q has 4 entries, 3 errors.
            sigma = sig[0:6] + [0.0] * 4 + sig[9:15]
            for i, (a, b) in enumerate(zip(rec.state, exp["state"])):
                if 6 <= i < 10:
                    self.assertLessEqual(abs(a - b), tol["quaternion_absolute"], where)
                else:
                    self.assertLessEqual(abs(a - b), tol["state_relative"] * (abs(b) + sigma[i]), where)
            if "covariance" in exp:
                c = exp["covariance"]
                diag = [c[ref.N * i - i * (i - 1) // 2] for i in range(ref.N)]
                k = 0
                for i in range(ref.N):
                    for j in range(i, ref.N):
                        bound = tol["covariance_relative"] * math.sqrt(diag[i] * diag[j])
                        self.assertLessEqual(abs(rec.covariance[k] - c[k]), bound, where)
                        k += 1

    def test_scenario_exercises_every_path(self):
        exp = self.doc["expected"]
        statuses = {e["nav_status"] for e in exp}
        self.assertTrue({ref.ALIGNING, ref.NOMINAL} <= statuses)
        first = next(i for i, e in enumerate(exp) if e["nav_status"] == ref.NOMINAL)
        self.assertEqual(first, 20 + 100, "alignment restarted after the invalid IMU frame")
        final = exp[-1]["counts"]
        self.assertGreater(final[ref.GNSS_POS_ACCEPTED], 10)
        self.assertEqual(final[ref.GNSS_POS_REJECTED], 1, "the outlier")
        self.assertGreater(final[ref.ALT_ACCEPTED], 50)
        # The estimate tracks the synthetic truth (CoM position within a few GNSS sigmas).
        state = exp[-1]["state"]
        t = (exp[-1]["met_us"] * 1e-6) - gen.LIFTOFF_S
        for i in range(3):
            truth_v = gen.ACCEL_WORLD[i] * t
            self.assertAlmostEqual(state[3 + i], truth_v, delta=0.1)


if __name__ == "__main__":
    unittest.main()
