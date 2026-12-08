"""Unit tests of the nav flight check (check_flight.py)."""

from __future__ import annotations

import math
import unittest

import check_flight as cf
import hs_nav_ref as ref


class CheckFlightTest(unittest.TestCase):
    def test_attitude_error_follows_the_error_state_convention(self):
        # q_true = q_est (x) Exp(dtheta) recovers dtheta.
        q_est = ref.qnormalize([0.9, 0.1, -0.2, 0.3])
        dtheta = [0.01, -0.02, 0.03]
        angle = math.sqrt(sum(e * e for e in dtheta))
        half = 0.5 * angle
        dq = [math.cos(half)] + [math.sin(half) * e / angle for e in dtheta]
        q_true = ref.qmul(q_est, dq)
        got = cf.attitude_error(q_est, q_true)
        for g, w in zip(got, dtheta):
            self.assertAlmostEqual(g, w, places=12)
        # The sign of the quaternion does not matter.
        got = cf.attitude_error(q_est, [-e for e in q_true])
        for g, w in zip(got, dtheta):
            self.assertAlmostEqual(g, w, places=12)

    def test_nees_uses_the_upper_triangle_of_the_record(self):
        # Diagonal covariance with variances 1..15: NEES of err is sum err_i^2 / (i + 1).
        cov = []
        for i in range(ref.N):
            for j in range(i, ref.N):
                cov.append(float(i + 1) if i == j else 0.0)
        err = [1.0] * 9
        self.assertAlmostEqual(cf.nees(err, cov), sum(1.0 / (i + 1) for i in range(9)), places=12)

    def test_pooled_bound_applies_to_full_campaigns_only(self):
        def runs(means):
            return [{"metrics": {"mean_nees": m}} for m in means]

        self.assertTrue(cf.pooled_check(runs([7.2] * 10))["pass"])
        low = cf.pooled_check(runs([4.2] * 10))  # e.g. Q x 100: pessimistic
        self.assertFalse(low["pass"])
        self.assertTrue(cf.pooled_check(runs([4.2] * 3))["pass"])  # too few runs to judge
        self.assertFalse(cf.pooled_check(runs([14.0] * 10))["pass"])

    def test_sensor_frame_layout_matches_the_reference_filter(self):
        apid, fields = cf.sensor_frame_layout()
        self.assertEqual(apid, 0x020)
        names = {name for name, _, _ in fields}
        for key in ("imu_valid", "gnss_valid", "altimeter_valid"):
            self.assertIn(key, names)


if __name__ == "__main__":
    unittest.main()
