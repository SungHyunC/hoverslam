"""Frame conventions and resampling of the 3D render (flight.py). Standard library only:
python3 -m unittest discover -s media/blender -p 'test_*.py'"""

from __future__ import annotations

import math
import random
import re
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import cut  # noqa: E402
import flight as F  # noqa: E402


def close(a, b, tol=1e-12):
    return all(abs(x - y) <= tol for x, y in zip(a, b))


def random_quat(rng: random.Random) -> F.Quat:
    return F.q_norm(tuple(rng.gauss(0, 1) for _ in range(4)))


class FrameConventions(unittest.TestCase):
    def test_world_mapping_is_identity_and_right_handed(self):
        ex, ey, ez = (F.to_blender_vec(v) for v in ((1, 0, 0), (0, 1, 0), (0, 0, 1)))
        # Blender X = east, Y = north, Z = up; x cross y = z (right-handed, Z up).
        cross = (ex[1] * ey[2] - ex[2] * ey[1], ex[2] * ey[0] - ex[0] * ey[2], ex[0] * ey[1] - ex[1] * ey[0])
        self.assertEqual(cross, ez)
        self.assertEqual(ez, (0.0, 0.0, 1.0))

    def test_quaternion_is_hamilton_body_to_world(self):
        # docs/icd.md: q = (w, x, y, z), v_world = q v_body q*. A +90 deg rotation about world x
        # turns the nose (body +z) toward world -y, and body +y toward world +z.
        q = F.q_from_axis_angle((1, 0, 0), math.pi / 2)
        self.assertTrue(close(F.q_rotate(q, (0, 0, 1)), (0, -1, 0)))
        self.assertTrue(close(F.q_rotate(q, (0, 1, 0)), (0, 0, 1)))
        # Composition order: q_a q_b applies q_b first (Hamilton).
        qa = F.q_from_axis_angle((0, 0, 1), math.pi / 2)
        v = F.q_rotate(F.q_mul(qa, q), (0, 0, 1))  # nose -> -y -> +x
        self.assertTrue(close(v, (1, 0, 0)))
        self.assertEqual(F.to_blender_quat((0.1, 0.2, 0.3, 0.4)), (0.1, 0.2, 0.3, 0.4))

    def test_tilt_matches_the_simulator(self):
        # sim/src/math.rs Quat::tilt: acos(1 - 2 (x^2 + y^2)), the nose's angle from vertical.
        rng = random.Random(4)
        for _ in range(50):
            q = random_quat(rng)
            nose = F.q_rotate(q, (0, 0, 1))
            tilt = math.acos(max(-1.0, min(1.0, 1 - 2 * (q[1] ** 2 + q[2] ** 2))))
            self.assertAlmostEqual(math.acos(max(-1.0, min(1.0, nose[2]))), tilt, places=9)

    def test_gimbal_euler_xyz_is_the_icd_thrust_line(self):
        # The gimbal node's Euler XYZ (dx, dy, 0) carries body +z onto the ICD thrust direction.
        for dx, dy in [(0.1, 0.0), (0.0, 0.1), (0.12, -0.07), (-0.05, 0.11)]:
            m = F.euler_xyz_matrix(dx, dy, 0.0)
            self.assertTrue(close(F.mat_vec(m, (0, 0, 1)), F.thrust_direction((dx, dy)), 1e-15))
        # Signs (sim/src/engine.rs thrust_direction_matches_icd): +dx pushes toward -y, +dy toward +x.
        self.assertLess(F.thrust_direction((0.1, 0.0))[1], 0.0)
        self.assertGreater(F.thrust_direction((0.0, 0.1))[0], 0.0)

    def test_a_mirrored_axis_is_not_a_rotation(self):
        # A mirrored world (x -> -x) cannot be written as a rotation: det = -1. The mapping is
        # a proper rotation (the identity), so no handedness flip can hide in it.
        m = [[F.to_blender_vec(e)[i] for e in ((1, 0, 0), (0, 1, 0), (0, 0, 1))] for i in range(3)]
        det = (m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
               + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]))
        self.assertEqual(det, 1.0)


class Resampling(unittest.TestCase):
    def test_slerp_endpoints_and_constant_rate(self):
        a = F.q_from_axis_angle((0, 0, 1), 0.0)
        b = F.q_from_axis_angle((0, 0, 1), 0.8)
        self.assertTrue(close(F.slerp(a, b, 0.0), a))
        self.assertTrue(close(F.slerp(a, b, 1.0), b))
        for u in (0.1, 0.25, 0.5, 0.9):
            self.assertAlmostEqual(F.q_angle(a, F.slerp(a, b, u)), 0.8 * u, places=12)

    def test_slerp_takes_the_short_way_across_a_sign_flip(self):
        a = F.q_from_axis_angle((1, 0, 0), 0.2)
        b = F.q_from_axis_angle((1, 0, 0), 0.3)
        nb = tuple(-c for c in b)  # the same attitude
        m = F.slerp(a, nb, 0.5)
        self.assertAlmostEqual(F.q_angle(m, F.q_from_axis_angle((1, 0, 0), 0.25)), 0.0, places=7)

    def test_continuous_signs(self):
        qs = [F.q_from_axis_angle((0, 1, 0), 0.01 * k) for k in range(10)]
        flipped = [tuple(-c for c in q) if k % 3 == 1 else q for k, q in enumerate(qs)]
        out = F.continuous(flipped)
        for p, q in zip(out, out[1:]):
            self.assertGreater(sum(x * y for x, y in zip(p, q)), 0.0)
        for q, o in zip(qs, out):
            self.assertTrue(close(q, o))

    def test_bracket_and_linear_position(self):
        t = [0.01 * k for k in range(101)]
        x = [math.sin(v) for v in t]
        for tt in (0.0, 0.005, 0.333, 0.999, 1.0):
            i, u = F.bracket(t, tt)
            self.assertLessEqual(t[i], tt + 1e-12)
            want = x[i] + (x[i + 1] - x[i]) * u
            self.assertAlmostEqual(F.lerp_col(x, i, u), want, places=15)
        # Exactly at a row: that row's value.
        i, u = F.bracket(t, t[37])
        self.assertAlmostEqual(F.lerp_col(x, i, u), x[37], places=15)
        # Clamped beyond the log.
        self.assertEqual(F.bracket(t, -1.0), (0, 0.0))
        self.assertEqual(F.bracket(t, 5.0), (99, 1.0))

    def test_frame_times_are_real_time(self):
        ts = F.frame_times(1.0, 2.0)
        self.assertEqual(len(ts), 31)
        self.assertAlmostEqual(ts[-1] - ts[0], 1.0, places=12)
        self.assertAlmostEqual(ts[1] - ts[0], 1 / 30, places=15)

    def test_sample_on_a_synthetic_log(self):
        with tempfile.TemporaryDirectory() as d:
            run = Path(d)
            write_synthetic_run(run)
            f = F.load_flight(run)
            s = F.sample(f, 0.015)  # halfway between rows 1 and 2
            self.assertAlmostEqual(s.pos[0], 1.5 * 0.01 * 2.0, places=12)
            q1 = F.q_from_axis_angle((0, 0, 1), 0.01)
            q2 = F.q_from_axis_angle((0, 0, 1), 0.02)
            self.assertAlmostEqual(F.q_angle(s.quat, F.slerp(q1, q2, 0.5)), 0.0, places=7)
            self.assertEqual(s.mode, "ASCENT")
            self.assertEqual(len(s.compressions), 4)
            self.assertTrue(s.engine_on)

    def test_gear_height_is_the_lowest_footpad_as_drawn(self):
        import dataclasses
        with tempfile.TemporaryDirectory() as d:
            run = Path(d)
            write_synthetic_run(run)
            f = F.load_flight(run)
            s = F.sample(f, 0.015)  # CoM 3 m up, contact points 3 m below it: on the surface
            self.assertAlmostEqual(F.gear_height(s, f.geometry), 0.0, places=12)
            # Sunk 1 cm into the pad with each leg compressed 1 cm: drawn on the surface, 0.
            sunk = dataclasses.replace(s, pos=(s.pos[0], s.pos[1], 2.99), compressions=[0.01] * 4)
            self.assertAlmostEqual(F.gear_height(sunk, f.geometry), 0.0, places=12)
            up = dataclasses.replace(s, pos=(s.pos[0], s.pos[1], 4.5))
            self.assertAlmostEqual(F.gear_height(up, f.geometry), 1.5, places=12)


def write_synthetic_run(run: Path, rows: int = 10) -> None:
    import json
    (run / "sim" / "render").mkdir(parents=True)
    th = ("tick,met_s,pos_x_m,pos_y_m,pos_z_m,vel_x_mps,vel_y_mps,vel_z_mps,q_w,q_x,q_y,q_z,rate_x_radps,"
          "rate_y_radps,rate_z_radps,mass_kg,thrust_n,throttle,engine_on_cmd,throttle_cmd,gimbal_x_rad,"
          "gimbal_y_rad,gimbal_cmd_x_rad,gimbal_cmd_y_rad,wind_x_mps,wind_y_mps,wind_z_mps,altitude_m,"
          "tilt_rad,legs_in_contact,mode")
    rh = ("tick,met_s,aero_x_n,aero_y_n,aero_z_n,contact_x_n,contact_y_n,contact_z_n,thrust_dir_x,"
          "thrust_dir_y,thrust_dir_z,leg_compression_0_m,leg_compression_1_m,leg_compression_2_m,"
          "leg_compression_3_m")
    tl, rl = [th], [rh]
    for k in range(rows):
        t = 0.01 * k
        q = F.q_from_axis_angle((0, 0, 1), t)
        tl.append(",".join(str(v) for v in [k * 10, t, 2.0 * t, 0, 3, 2, 0, 0, *q, 0, 0, 1, 1000, 15000, 0.75,
                                            1, 0.75, 0, 0, 0, 0, 3.6, -4.8, 0, 0, 0, 0, 3]))
        rl.append(",".join(str(v) for v in [k * 10, t, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0]))
    (run / "sim" / "truth.csv").write_text("\n".join(tl) + "\n")
    (run / "sim" / "render" / "render.csv").write_text("\n".join(rl) + "\n")
    geom = {"leg_contact_body_m": [[1, 1, -3]] * 4, "base_body_m": [0, 0, -3], "nose_body_m": [0, 0, 3],
            "gimbal_point_body_m": [0, 0, -2.5], "thrust_misalignment_rad": [0, 0], "com_offset_m": [0, 0, 0],
            "log_hz": 100}
    (run / "sim" / "render" / "render_geometry.json").write_text(json.dumps(geom))


class Geometry(unittest.TestCase):
    def test_vehicle_file_legs(self):
        v = F.load_vehicle()
        legs = v.legs_body()
        self.assertEqual(len(legs), v.leg_count)
        for x, y, z in legs:
            self.assertAlmostEqual(math.hypot(x, y), v.leg_radius_m, places=12)
            self.assertEqual(z, -v.com_height_m)
        self.assertAlmostEqual(math.atan2(legs[0][1], legs[0][0]), v.first_leg_azimuth_rad, places=12)

    def test_export_check_accepts_the_formula_and_rejects_a_mirror(self):
        v = F.load_vehicle()
        c = (0.001, -0.017, -0.008)
        geom = {"com_offset_m": list(c),
                "leg_contact_body_m": [[x - c[0], y - c[1], z - c[2]] for x, y, z in v.legs_body()],
                "gimbal_point_body_m": [g - ci for g, ci in zip(v.gimbal_point_m, c)],
                "base_body_m": [-c[0], -c[1], -v.com_height_m - c[2]],
                "nose_body_m": [-c[0], -c[1], v.length_m - v.com_height_m - c[2]]}
        self.assertEqual(F.check_geometry(geom, v), [])
        mirrored = dict(geom, leg_contact_body_m=[[-x, y, z] for x, y, z in geom["leg_contact_body_m"]])
        self.assertTrue(F.check_geometry(mirrored, v))

    def test_pads_come_from_the_site_file(self):
        pads = {p.name: p for p in F.load_pads()}
        self.assertEqual(pads["LP-1"].position_m, (0.0, 0.0, 0.0))
        self.assertEqual(pads["TP-1"].position_m, (40.0, 30.0, 0.0))
        self.assertEqual(pads["TP-1"].zone_radius_m, 3.0)

    def test_wind_heading(self):
        self.assertAlmostEqual(F.wind_heading_deg((0, 1, 0)), 0.0)
        self.assertAlmostEqual(F.wind_heading_deg((1, 0, 0)), 90.0)
        self.assertAlmostEqual(F.wind_from_deg((1, 0, 0)), 270.0)


class Cut(unittest.TestCase):
    def test_shots_are_ordered_and_start_at_t0(self):
        starts = [s[0] for s in cut.SHOTS]
        self.assertEqual(starts[0], cut.T0)
        self.assertEqual(starts, sorted(starts))
        self.assertEqual(cut.shot_at(cut.T0)[0], cut.SHOTS[0][1])
        self.assertEqual(cut.shot_at(1e6)[0], cut.SHOTS[-1][1])
        for _, cam, _ in cut.SHOTS:
            self.assertIn(cam, cut.CAMERAS)

    def test_captions_match_the_cameras(self):
        pads = {p.name: p.position_m for p in F.load_pads()}
        lp, tp = pads["LP-1"], pads["TP-1"]
        mid = ((lp[0] + tp[0]) / 2, (lp[1] + tp[1]) / 2)

        def nums(text):
            return [float(x) for x in re.findall(r"(\d+(?:\.\d+)?) m", text)]

        dist = {
            "wide": math.dist(cut.CAMERAS["wide"][0][:2], mid),  # on the bisector: = distance to the line
            "tele": math.dist(cut.CAMERAS["tele"][0][:2], mid),
            "pad": math.dist(cut.CAMERAS["pad"][0][:2], tp[:2]),
        }
        for name, text in cut.CAMERA_TEXT.items():
            lens, metres = nums(text)
            self.assertEqual(lens, cut.CAMERAS[name][1], name)
            self.assertLess(abs(metres - dist[name]), 0.5, name)


if __name__ == "__main__":
    unittest.main()
