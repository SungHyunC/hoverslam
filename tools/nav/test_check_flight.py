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
        # Diagonal covariance with variances 1..N: NEES of err is sum err_i^2 / (i + 1).
        cov = []
        for i in range(ref.N):
            for j in range(i, ref.N):
                cov.append(float(i + 1) if i == j else 0.0)
        err = [1.0] * 9
        self.assertAlmostEqual(cf.nees(err, cov), sum(1.0 / (i + 1) for i in range(9)), places=12)

    def test_pooled_bound_applies_to_full_campaigns_only(self):
        def runs(means):
            return [{"metrics": {"mean_nees": m}} for m in means]

        self.assertTrue(cf.pooled_check(runs([4.3] * 10))["pass"])
        low = cf.pooled_check(runs([2.5] * 10))  # e.g. Q x 100: pessimistic
        self.assertFalse(low["pass"])
        self.assertTrue(cf.pooled_check(runs([2.5] * 3))["pass"])  # too few runs to judge
        self.assertFalse(cf.pooled_check(runs([14.0] * 10))["pass"])

    def test_each_campaign_has_its_own_pooled_bounds(self):
        runs = [{"metrics": {"mean_nees": 3.2}} for _ in range(13)]
        self.assertTrue(cf.pooled_check(runs, "nominal")["pass"])
        dispersed = cf.pooled_check(runs, "dispersed")
        self.assertFalse(dispersed["pass"])
        self.assertEqual(dispersed["campaign"], "dispersed")
        with self.assertRaises(KeyError):
            cf.pooled_check(runs, "hover")

    def test_gnss_drift_moves_every_fix_east_by_its_measurement_time(self):
        frames = [
            {"gnss_position_m": [1.0, 2.0, 3.0], "gnss_time_met_us": 2_500_000},
            {"gnss_position_m": [1.0, 2.0, 3.0], "gnss_time_met_us": 2_500_000},  # the same fix again
            {"gnss_position_m": [-4.0, 0.5, 9.0], "gnss_time_met_us": 10_000_000},
        ]
        cf.add_gnss_drift(frames, 0.02)
        self.assertEqual(frames[0]["gnss_position_m"], [1.0 + 0.05, 2.0, 3.0])
        self.assertEqual(frames[1]["gnss_position_m"], frames[0]["gnss_position_m"])
        self.assertEqual(frames[2]["gnss_position_m"], [-4.0 + 0.2, 0.5, 9.0])

    def test_the_drift_test_turns_off_only_the_gnss_bias_random_walk(self):
        base = cf.load_params()
        off = cf.load_params(gnss_bias_random_walk_m_rts=0.0)
        self.assertGreater(base.gnss_bias_random_walk_m_rts, 0.0)
        self.assertEqual(off.gnss_bias_random_walk_m_rts, 0.0)
        self.assertEqual(cf.dataclasses.replace(off, gnss_bias_random_walk_m_rts=base.gnss_bias_random_walk_m_rts),
                         base)

    def test_touchdown_tick_comes_from_the_summary(self):
        import json
        import tempfile
        from pathlib import Path

        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "summary.json"
            path.write_text(json.dumps({"touchdown": None}), encoding="utf-8")
            self.assertIsNone(cf.read_touchdown_tick(path))
            first, latest = {"tick": 36730, "vertical_speed_mps": 0.5}, {"tick": 38100}
            path.write_text(json.dumps({"touchdown": latest, "touchdowns": [first, latest]}),
                            encoding="utf-8")
            self.assertEqual(cf.read_touchdown_tick(path), 36730)  # the first contact, not a hop's
            path.write_text(json.dumps({"touchdown": latest}), encoding="utf-8")
            with self.assertRaises(ValueError):  # an older summary: not silently the latest
                cf.read_touchdown_tick(path)

    def test_truth_moves_to_the_nominal_com_point(self):
        # A CoM offset c (body) moves every structure point to -c from the true
        # CoM. Seen from the shifted truth with the nominal lever arm, the GNSS
        # antenna must be where the simulator puts it: p + R (r_ant - c), moving
        # at v + R (w x (r_ant - c)).
        c = [0.02, -0.01, 0.07]
        r_ant = [0.0, 0.0, 2.8]
        q = ref.qnormalize([0.95, 0.12, -0.2, 0.18])
        w = [0.3, -0.5, 0.2]
        t = {"p": [1.0, -2.0, 15.0], "v": [0.4, 0.1, -1.2], "q": q, "w": w}
        nom = cf.nominal_com_truth(t, c)
        r = ref.rot(q)
        arm = [r_ant[i] - c[i] for i in range(3)]
        want_p = [t["p"][i] + e for i, e in enumerate(ref.matvec(r, arm))]
        want_v = [t["v"][i] + e for i, e in enumerate(ref.matvec(r, ref.cross(w, arm)))]
        got_p = [nom["p"][i] + e for i, e in enumerate(ref.matvec(r, r_ant))]
        got_v = [nom["v"][i] + e for i, e in enumerate(ref.matvec(r, ref.cross(w, r_ant)))]
        for g, e in zip(got_p + got_v, want_p + want_v):
            self.assertAlmostEqual(g, e, places=12)
        self.assertEqual(nom["q"], q)
        # Upright and still: the nominal point is c below the CoM, straight down.
        up = cf.nominal_com_truth({"p": [0.0, 0.0, 3.0], "v": [0.0] * 3,
                                   "q": [1.0, 0.0, 0.0, 0.0], "w": [0.0] * 3}, c)
        self.assertEqual(up["p"], [-0.02, 0.01, 3.0 - 0.07])
        # No offset: truth unchanged.
        self.assertIs(cf.nominal_com_truth(t, [0.0, 0.0, 0.0]), t)

    def test_com_offset_comes_from_the_summary(self):
        import json
        import tempfile
        from pathlib import Path

        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "summary.json"
            with self.assertRaises(FileNotFoundError):
                cf.read_com_offset(path)
            path.write_text(json.dumps({"dispersions": None}), encoding="utf-8")
            self.assertEqual(cf.read_com_offset(path), [0.0, 0.0, 0.0])  # dispersions off
            path.write_text(json.dumps({"dispersions": {"com_offset_m": [0.01, -0.02, 0.05]}}),
                            encoding="utf-8")
            self.assertEqual(cf.read_com_offset(path), [0.01, -0.02, 0.05])

    def test_a_run_without_summary_is_an_input_error(self):
        import contextlib
        import io
        import tempfile
        from pathlib import Path

        with tempfile.TemporaryDirectory() as d:
            run = Path(d)
            (run / "sim").mkdir()
            (run / cf.SENSOR_LOG).write_bytes(b"")
            (run / cf.TRUTH).write_text("tick", encoding="utf-8")
            err = io.StringIO()
            with contextlib.redirect_stderr(err):
                self.assertEqual(cf.main([str(run)]), 2)
            self.assertIn("summary.json", err.getvalue())

    def test_sensor_frame_layout_matches_the_reference_filter(self):
        apid, fields = cf.sensor_frame_layout()
        self.assertEqual(apid, 0x020)
        names = {name for name, _, _ in fields}
        for key in ("imu_valid", "gnss_valid", "altimeter_valid"):
            self.assertIn(key, names)


if __name__ == "__main__":
    unittest.main()
