"""The fault clips' pure-Python parts: story.py's decoding, the short picture's framing (cut.py)
and inert.py's comparison. Standard library only:
python3 -m unittest discover -s media/blender -p 'test_*.py'"""

from __future__ import annotations

import json
import math
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import cut  # noqa: E402
import inert  # noqa: E402
import story  # noqa: E402


class Story(unittest.TestCase):
    def test_sensor_isolated_value(self):
        # docs/icd.md 7.1: reason x 100 + kind x 10 + unit
        self.assertEqual(story.decode_isolation(121.0), ("CROSS_COMPARE", "GNSS", "B"))
        self.assertEqual(story.decode_isolation(210.0), ("IMPLAUSIBLE", "IMU", "A"))
        self.assertEqual(story.decode_isolation(232.0), ("IMPLAUSIBLE", "altimeter", "C"))

    def test_s7_table_and_ramp(self):
        path, f = story.fault_table("S7")
        self.assertEqual(path.name, "s07_receiver_ramp_20s.toml")
        self.assertEqual((f["sensor"], f["unit"], f["kind"]), ("gnss", "B", "ramp"))
        full = math.hypot(*f["magnitude"])
        self.assertEqual(story.ramp_offset_m(f, 17.0, 16.9), 0.0)
        self.assertAlmostEqual(story.ramp_offset_m(f, 17.0, 17.0 + f["ramp_s"] / 4), full / 4)
        self.assertAlmostEqual(story.ramp_offset_m(f, 17.0, 99.0), full)

    def test_events_and_states(self):
        st = story.Story("X1", [story.Event(16.0, "injected", "a", "s"), story.Event(16.0, "detected", "b", "s"),
                                story.Event(34.3, "landed", "c", "s")],
                         {"B": [(0.07, "LIVE"), (16.0, "ISOLATED EXITED")]})
        self.assertIsNone(st.last_event(15.99))
        self.assertEqual(st.last_event(16.0).kind, "detected")
        self.assertEqual(st.state_at("B", 15.9), "LIVE")
        self.assertEqual(st.state_at("B", 16.0), "ISOLATED EXITED")
        self.assertEqual(st.state_at("B", 0.0), "LIVE")  # before the first downlinked status: the first
        rt = story.from_json(json.loads(json.dumps(story.to_json(st))))
        self.assertEqual(rt.states, st.states)
        self.assertEqual([e.text for e in rt.events], ["a", "b", "c"])


class ShortPicture(unittest.TestCase):
    def test_full_picture_keeps_the_cameras(self):
        for name, (_, lens, _) in cut.CAMERAS.items():
            self.assertEqual(cut.camera_setup(name, 860), (lens, 0.0))
            self.assertEqual(cut.camera_text(name, 860), cut.CAMERA_TEXT[name])

    def test_short_wide_holds_the_pads_and_the_climb(self):
        lens, shift = cut.camera_setup("wide", cut.SHORT_PICTURE_H)
        self.assertEqual(lens, 24.0)
        self.assertIn("24 mm", cut.camera_text("wide", cut.SHORT_PICTURE_H))
        half = 18.0 / lens * cut.SHORT_PICTURE_H / 1920  # tan of the half picture height
        centre = shift * 36.0 / lens
        # cut.py's numbers: the pads' near edges 0.193 below the aim, the S7 nose 0.267 above it
        self.assertLess(centre - half, -0.193 - 0.015)
        self.assertGreater(centre + half, 0.267 + 0.015)

    def test_other_heights_are_refused(self):
        with self.assertRaises(ValueError):
            cut.camera_setup("wide", 700)


class Inert(unittest.TestCase):
    def test_host_timing_is_ignored_and_nothing_else(self):
        with tempfile.TemporaryDirectory() as d:
            d = Path(d)
            (d / "a").mkdir()
            (d / "b").mkdir()
            base = {"landing": {"miss_distance_m": 0.06}, "wall_time_s": 3.1,
                    "link": {"p99_round_trip_us": 40, "frames": 3684}}
            (d / "a/s.json").write_text(json.dumps(base))
            (d / "b/s.json").write_text(json.dumps(dict(base, wall_time_s=9.9, link={"p99_round_trip_us": 77,
                                                                                    "frames": 3684})))
            (d / "a/t.csv").write_text("1,2\n")
            (d / "b/t.csv").write_text("1,2\n")
            out = d / "inert.json"
            rc = inert.main(["--runner", "r", "--plain", str(d / "a"), "--export", str(d / "b"), "--out", str(out),
                             "s.json", "t.csv"])
            self.assertEqual(rc, 0)
            res = json.loads(out.read_text())
            self.assertEqual(res["files"][0]["host_keys_ignored"], ["p99_round_trip_us", "wall_time_s"])
            (d / "b/s.json").write_text(json.dumps(dict(base, landing={"miss_distance_m": 0.07})))
            self.assertEqual(inert.main(["--runner", "r", "--plain", str(d / "a"), "--export", str(d / "b"),
                                         "--out", str(out), "s.json"]), 1)
            (d / "b/t.csv").write_text("1,3\n")
            self.assertEqual(inert.main(["--runner", "r", "--plain", str(d / "a"), "--export", str(d / "b"),
                                         "--out", str(out), "t.csv"]), 1)


if __name__ == "__main__":
    unittest.main()
