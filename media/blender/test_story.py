"""The fault clips' pure-Python parts: story.py's decoding, the short picture's framing (cut.py)
inert.py's comparison and stamp.py's commit stamp. Standard library only:
python3 -m unittest discover -s media/blender -p 'test_*.py'"""

from __future__ import annotations

import io
import json
import math
import shutil
import subprocess
import sys
import tempfile
import unittest
from unittest import mock
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import cut  # noqa: E402
import inert  # noqa: E402
import owned  # noqa: E402
import stamp  # noqa: E402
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


class StripHelpers(unittest.TestCase):
    def test_clip_note_only_when_clipped(self):
        under = {"A": ([1.0, 2.0], [0.5, 1.228]), "B": ([1.0], [1.188])}
        self.assertFalse(story.clipped(under))
        self.assertFalse(story.clipped({"A": ([1.0], [story.STAT_CLIP])}))
        self.assertTrue(story.clipped(dict(under, C=([3.0], [story.STAT_CLIP + 0.01]))))
        self.assertEqual(story.STAT_CLIP, 2.4)  # media/render.py's S7 chart clips at 2.4x

    def test_end_labels_do_not_overlap(self):
        out = story.spread_labels([(1878, 960, "A"), (1878, 961, "C"), (1400, 920, "B")], min_dy=14, near_dx=24)
        ys = {t: y for _, y, t in out}
        self.assertEqual(ys["B"], 920)
        self.assertGreaterEqual(abs(ys["A"] - ys["C"]), 14)
        self.assertEqual(max(ys["A"], ys["C"]), 961)  # the lower one stays where its line ends
        far = story.spread_labels([(100, 50, "A"), (300, 50, "C")], min_dy=14, near_dx=24)
        self.assertEqual([y for _, y, _ in far], [50, 50])


class Inert(unittest.TestCase):
    def run_inert(self, d: Path, *files: str) -> int:
        return inert.main(["--runner", "r", "--plain", str(d / "a"), "--export", str(d / "b"),
                           "--out", str(d / "inert.json"), *files])

    def pair(self, d: Path, name: str, a, b) -> None:
        for side, v in (("a", a), ("b", b)):
            (d / side).mkdir(exist_ok=True)
            (d / side / name).write_text(json.dumps(v) if not isinstance(v, str) else v)

    def test_host_timing_is_ignored_and_nothing_else(self):
        with tempfile.TemporaryDirectory() as d:
            d = Path(d)
            base = {"landing": {"miss_distance_m": 0.06}, "wall_time_s": 3.1,
                    "link": {"p99_round_trip_us": 40, "frames": 3684}}
            self.pair(d, "summary.json", base, dict(base, wall_time_s=9.9, link={"p99_round_trip_us": 77,
                                                                              "frames": 3684}))
            self.pair(d, "t.csv", "1,2\n", "1,2\n")
            self.assertEqual(self.run_inert(d, "summary.json", "t.csv"), 0)
            res = json.loads((d / "inert.json").read_text())
            self.assertEqual(res["files"][0]["host_paths_ignored"], ["link.p99_round_trip_us", "wall_time_s"])
            self.pair(d, "summary.json", base, dict(base, landing={"miss_distance_m": 0.07}))
            self.assertEqual(self.run_inert(d, "summary.json"), 1)
            self.pair(d, "t.csv", "1,2\n", "1,3\n")
            self.assertEqual(self.run_inert(d, "t.csv"), 1)

    def test_paths_are_scoped_to_their_file(self):
        with tempfile.TemporaryDirectory() as d:
            d = Path(d)
            # A summary.json key elsewhere, or in another kind of file, is compared.
            self.pair(d, "summary.json", {"fsw": {"wall_time_s": 1}}, {"fsw": {"wall_time_s": 2}})
            self.assertEqual(self.run_inert(d, "summary.json"), 1)
            self.pair(d, "other.json", {"wall_time_s": 1}, {"wall_time_s": 2})
            self.assertEqual(self.run_inert(d, "other.json"), 1)

    def test_voter_host_counters_ignored_flight_counters_compared(self):
        ch = {"channel": "B", "state": "ISOLATED", "isolated_tick": 16000, "miscompares": 0, "retransmissions": 0,
              "loop_overruns": 0, "answer_time_max_us": 300, "planner_wait_max_us": 40000}
        v = {"vote_latency_max_us": 44000, "sim_duplicates_dropped": 1, "sim_duplicates_answered": 0,
             "telemetry_dropped": 4534, "telemetry_forwarded": 2267, "results": {"UNANIMOUS": 16000}, "channels": [ch]}
        host = dict(v, vote_latency_max_us=51000, sim_duplicates_dropped=2, sim_duplicates_answered=1,
                    telemetry_dropped=4533, channels=[dict(ch, retransmissions=2, loop_overruns=1,
                                                           answer_time_max_us=410, planner_wait_max_us=9)])
        flight = {"telemetry_forwarded": 2266, "results": {"UNANIMOUS": 15999}}
        flight_ch = {"isolated_tick": 16010, "miscompares": 1, "state": "LIVE"}
        with tempfile.TemporaryDirectory() as d:
            d = Path(d)
            for name, wrap in (("voter.json", lambda x: x), ("report.json", lambda x: {"flights": [{"voter": x}]})):
                self.pair(d, name, wrap(v), wrap(host))
                self.assertEqual(self.run_inert(d, name), 0, name)
                for k, val in flight.items():
                    self.pair(d, name, wrap(v), wrap(dict(v, **{k: val})))
                    self.assertEqual(self.run_inert(d, name), 1, (name, k))
                for k, val in flight_ch.items():
                    self.pair(d, name, wrap(v), wrap(dict(v, channels=[dict(ch, **{k: val})])))
                    self.assertEqual(self.run_inert(d, name), 1, (name, k))

    def test_overruns_are_host_timing(self):
        with tempfile.TemporaryDirectory() as d:
            d = Path(d)
            s = {"fsw": {"overruns": 0, "cycles_completed": 3684}, "link": {"deadline_misses": 0}}
            self.pair(d, "summary.json", s, {"fsw": {"overruns": 3, "cycles_completed": 3684},
                                             "link": {"deadline_misses": 1}})
            self.assertEqual(self.run_inert(d, "summary.json"), 0)
            self.pair(d, "summary.json", s, dict(s, fsw={"overruns": 0, "cycles_completed": 3685}))
            self.assertEqual(self.run_inert(d, "summary.json"), 1)

    def test_relay_event_times_only(self):
        with tempfile.TemporaryDirectory() as d:
            d = Path(d)
            ev = {"met_s": 21.78, "kind": "FAULT_START"}
            r = {"fault_start_met_s": 21.78, "events": [ev]}
            self.pair(d, "relay.json", r, dict(r, events=[dict(ev, met_s=21.79)]))
            self.assertEqual(self.run_inert(d, "relay.json"), 0)
            self.pair(d, "relay.json", r, dict(r, events=[dict(ev, kind="FAULT_END")]))
            self.assertEqual(self.run_inert(d, "relay.json"), 1)
            self.pair(d, "relay.json", r, dict(r, fault_start_met_s=21.79))
            self.assertEqual(self.run_inert(d, "relay.json"), 1)


@unittest.skipUnless(shutil.which("git"), "needs git")
class Stamp(unittest.TestCase):
    def test_dirty_tree_says_so(self):
        with tempfile.TemporaryDirectory() as d:
            d = Path(d)
            g = ["git", "-C", str(d), "-c", "user.name=t", "-c", "user.email=t@example.invalid"]
            subprocess.run(["git", "init", "-q", str(d)], check=True)
            (d / "a.py").write_text("x = 1\n")
            (d / ".gitignore").write_text("out/\n")
            subprocess.run(g + ["add", "-A"], check=True)
            subprocess.run(g + ["commit", "-q", "-m", "c"], check=True)
            head = subprocess.run(["git", "-C", str(d), "rev-parse", "--short", "HEAD"], capture_output=True,
                                  text=True, check=True).stdout.strip()
            self.assertEqual(stamp.source_stamp(d), head)
            (d / "out").mkdir()
            (d / "out/frame.png").write_text("ignored")
            self.assertEqual(stamp.source_stamp(d), head)
            (d / "a.py").write_text("x = 2\n")
            self.assertEqual(stamp.source_stamp(d), head + "-dirty")
            subprocess.run(g + ["checkout", "-q", "--", "a.py"], check=True)
            (d / "new.py").write_text("y = 1\n")
            self.assertEqual(stamp.source_stamp(d), head + "-dirty")

    def test_no_repository_refuses(self):
        with tempfile.TemporaryDirectory() as d:
            with self.assertRaises(RuntimeError):
                stamp.source_stamp(Path(d))


class RenderedAt(unittest.TestCase):
    """The footer names the commit the 3D pictures were rendered at, or refuses."""

    def test_footer_equal_different_missing_dirty(self):
        self.assertEqual(stamp.footer_commit("4e381b7", "4e381b7"), ("4e381b7", False))
        for rendered, composed in (("f7c6ec2", "4e381b7"), (None, "4e381b7"), ("4e381b7-dirty", "4e381b7-dirty"),
                                   ("4e381b7", "4e381b7-dirty")):
            with self.assertRaises(stamp.StaleFrames, msg=(rendered, composed)):
                stamp.footer_commit(rendered, composed)
        self.assertEqual(stamp.footer_commit("f7c6ec2", "4e381b7", review=True),
                         ("4e381b7, 3D rendered at f7c6ec2", True))
        self.assertEqual(stamp.footer_commit(None, "4e381b7", review=True), ("4e381b7, 3D rendered at unrecorded", True))
        self.assertEqual(stamp.footer_commit("a-dirty", "a-dirty", review=True), ("a-dirty", True))
        self.assertEqual(stamp.footer_commit("4e381b7", "4e381b7", review=True), ("4e381b7", False))

    def test_footer_left_on_a_review_frame(self):
        self.assertEqual(stamp.footer_left("wide · 24 mm", False), "wide · 24 mm")
        self.assertEqual(stamp.footer_left("wide · 24 mm", True), "review frame, not for publishing")

    def test_render_set_keeps_only_the_same_clean_commit(self):
        with tempfile.TemporaryDirectory() as d:
            fr = Path(d) / "frames"
            fr.mkdir()
            (fr / "f00001.png").write_bytes(owned.PNG)
            self.assertFalse(stamp.render_set(fr, "aaaaaaa"))  # missing: the old frames go
            self.assertFalse((fr / "f00001.png").exists())
            self.assertEqual(stamp.read_rendered(fr), "aaaaaaa")
            (fr / "f00001.png").write_bytes(owned.PNG)
            (fr / "render-clip.json").write_text("{}")
            self.assertTrue(stamp.render_set(fr, "aaaaaaa"))  # equal: resumed
            self.assertTrue((fr / "f00001.png").exists())
            self.assertFalse(stamp.render_set(fr, "bbbbbbb"))  # different: the old frames go
            self.assertFalse((fr / "f00001.png").exists())
            (fr / "f00001.png").write_bytes(owned.PNG)
            self.assertFalse(stamp.render_set(fr, "bbbbbbb-dirty"))  # dirty: never resumed
            self.assertFalse(stamp.render_set(fr, "bbbbbbb-dirty"))
            self.assertEqual(stamp.read_rendered(fr), "bbbbbbb-dirty")

    def test_render_set_refuses_a_folder_it_did_not_write(self):
        with tempfile.TemporaryDirectory() as d:
            for name, foreign in (("file", "thesis.docx"), ("folder", "notes"), ("framename", "f00002.png"),
                                                    ("resumed", "thesis.docx"), ("notpng", "f00003.png")):
                fr = Path(d) / name
                fr.mkdir()
                (fr / "f00001.png").write_bytes(owned.PNG)
                (fr / "still-in-flight.png").write_bytes(owned.PNG)
                if name == "resumed":  # a set at this very commit, which would be resumed
                    (fr / stamp.RENDERED_AT).write_text("aaaaaaa\n")
                if name == "notpng":  # a file named like a frame that is not a PNG
                    (fr / foreign).write_text("a thesis chapter, named oddly")
                elif name not in ("file", "resumed"):  # a sub-folder, also one named like a frame
                    (fr / foreign).mkdir()
                    (fr / foreign / "a.txt").write_text("keep me")
                else:
                    (fr / foreign).write_text("keep me")
                before = sorted(p.relative_to(fr).as_posix() for p in fr.rglob("*"))
                with self.assertRaises(owned.Foreign) as e:
                    stamp.render_set(fr, "aaaaaaa")
                self.assertIn(foreign, str(e.exception))
                self.assertEqual(sorted(p.relative_to(fr).as_posix() for p in fr.rglob("*")), before)
                self.assertEqual(stamp.main(["--render-set", str(fr), "aaaaaaa"]), 1)
                self.assertEqual(sorted(p.relative_to(fr).as_posix() for p in fr.rglob("*")), before)

    @unittest.skipIf(sys.platform == "win32", "symlinks need privileges on Windows")
    def test_links_are_refused(self):
        with tempfile.TemporaryDirectory() as d:
            d = Path(d)
            real = d / "real"
            real.mkdir()
            (real / "f00001.png").write_bytes(owned.PNG)
            (d / "linked").symlink_to(real, target_is_directory=True)
            with self.assertRaises(owned.Foreign):
                stamp.render_set(d / "linked", "aaaaaaa")  # the folder itself is a link
            fr = d / "frames"
            fr.mkdir()
            (fr / "f00002.png").symlink_to(real / "f00001.png")  # a link named like a frame
            with self.assertRaises(owned.Foreign):
                stamp.render_set(fr, "aaaaaaa")
            self.assertTrue((real / "f00001.png").exists())
            self.assertTrue((fr / "f00002.png").is_symlink())

    def test_usage_errors(self):
        self.assertEqual(stamp.main(["--render-set"]), 2)
        self.assertEqual(stamp.main(["--render-set", "x"]), 2)
        self.assertEqual(stamp.main(["--composed-from"]), 2)
        self.assertEqual(owned.main(["--remove-copy"]), 2)

    def test_composed_from_each_condition(self):
        ok = {"rendered_at": "a", "composed_at": "a", "footer": "a", "review": False}
        cases = {
            "review": dict(ok, review=True),                       # only the review flag
            "mixed": dict(ok, rendered_at="b"),                    # only rendered != composed
            "dirty": dict(ok, rendered_at="a-dirty", composed_at="a-dirty", footer="a-dirty"),
        }
        with tempfile.TemporaryDirectory() as d:
            d = Path(d)
            good = d / "ok.mp4"
            good.write_text("")
            stamp.sidecar(good).write_text(json.dumps(ok))
            self.assertEqual(stamp.composed_from([good])[str(good)]["footer"], "a")
            for name, side in cases.items():
                f = d / f"{name}.mp4"
                f.write_text("")
                stamp.sidecar(f).write_text(json.dumps(side))
                with self.assertRaises(stamp.StaleFrames, msg=name):
                    stamp.composed_from([good, f])
                self.assertEqual(stamp.composed_from([good, f], review=True)[str(f)], side)
            bare = d / "bare.mp4"
            bare.write_text("")
            with self.assertRaises(stamp.StaleFrames):
                stamp.composed_from([good, bare])
            self.assertIsNone(stamp.composed_from([bare], review=True)[str(bare)])

    def test_sidecar_round_trip(self):
        with tempfile.TemporaryDirectory() as d:
            f = Path(d) / "clip.mp4"
            f.write_text("")
            stamp.write_sidecar(f, "a", "a", "a", False)
            self.assertEqual(stamp.composed_from([f])[str(f)]["composed_at"], "a")


class OwnedCopy(unittest.TestCase):
    def test_remove_copy_only_with_the_mark(self):
        with tempfile.TemporaryDirectory() as d:
            mine, other = Path(d) / "mine", Path(d) / "other"
            for x in (mine, other):
                (x / "sim").mkdir(parents=True)
                (x / "sim" / "truth.csv").write_text("t")
            owned.mark_copy(mine)
            owned.remove_copy(mine)
            self.assertFalse(mine.exists())
            owned.remove_copy(mine)  # absent: nothing to do
            with self.assertRaises(owned.Foreign):
                owned.remove_copy(other)
            self.assertTrue((other / "sim" / "truth.csv").exists())
            self.assertEqual(owned.main(["--remove-copy", str(other)]), 1)
            self.assertTrue((other / "sim" / "truth.csv").exists())


try:
    import compose  # Pillow, numpy, matplotlib's fonts: the media venv, not CI's pure-Python job
except ImportError:
    compose = None


@unittest.skipIf(compose is None, "needs the media venv (Pillow)")
class ComposeWiring(unittest.TestCase):
    """compose.py's main: refuses, labels a review frame, writes the clip's record."""

    def run_clip(self, d: Path, rendered: str | None, extra: list[str] = ()) -> tuple[int, list]:
        fr = d / "frames"
        fr.mkdir(exist_ok=True)
        (fr / stamp.RENDERED_AT).unlink(missing_ok=True)
        if rendered:
            (fr / stamp.RENDERED_AT).write_text(rendered + "\n")
        out = d / "clip.mp4"
        calls = []

        def fake_clip(a):
            calls.append((a.commit, compose.REVIEW_FRAME,
                          compose.stamps.footer_left("wide", compose.REVIEW_FRAME)))
            self.assertFalse(stamp.sidecar(out).exists())  # the old record is gone before encoding
            out.write_text("mp4")
            return {}
        stamp.sidecar(out).write_text("old")
        with mock.patch.object(compose, "clip", fake_clip):
            rc = compose.main(["clip", "--frames", str(fr), "--flight", str(d), "--commit", "4e381b7",
                               "--out", str(out), *extra])
        return rc, calls

    def test_footer_draws_the_review_label(self):
        d = mock.MagicMock()
        d.textlength.return_value = 10.0
        for review, left in ((False, "wide · 24 mm"), (True, "review frame, not for publishing")):
            d.text.reset_mock()
            with mock.patch.object(compose, "REVIEW_FRAME", review):
                compose.footer(d, "wide · 24 mm", "4e381b7", "x1")
            texts = [c.args[1] for c in d.text.call_args_list]
            self.assertEqual(texts[0], left)
            self.assertIn("hoverslam 4e381b7 ", texts[1])

    def test_review_mark_draws_the_label(self):
        d = mock.MagicMock()
        d.textlength.return_value = 10.0
        for review in (False, True):
            d.text.reset_mock()
            with mock.patch.object(compose, "REVIEW_FRAME", review):
                compose.review_mark(d, "a title")
            texts = [c.args[1] for c in d.text.call_args_list]
            self.assertEqual(texts, ["review frame, not for publishing"] if review else [])

    def test_stills_and_sheet_use_the_review_mark(self):
        class Marked(Exception):
            pass

        def mark(d, title):
            raise Marked(title)
        with tempfile.TemporaryDirectory() as d:
            d = Path(d)
            (d / "stills").mkdir()
            from PIL import Image
            Image.new("RGB", (8, 8)).save(d / "stills" / "still-in-flight.png")
            a = mock.Mock(stills=d / "stills", out=d / "o", frames=d / "frames", flight=d)
            with mock.patch.object(compose, "review_mark", mark):
                with self.assertRaises(Marked):
                    compose.stills(a)
                with mock.patch.object(compose.F, "load_flight", return_value=mock.Mock(t_end=37.0)):
                    with self.assertRaises(Marked) as e:
                        compose.sheet(a)
                self.assertIn("Contact sheet", str(e.exception))

    def test_refuses_labels_and_records(self):
        with tempfile.TemporaryDirectory() as d:
            d = Path(d)
            rc, calls = self.run_clip(d, "f7c6ec2")
            self.assertEqual((rc, calls), (1, []))
            rc, calls = self.run_clip(d, None)
            self.assertEqual((rc, calls), (1, []))
            rc, calls = self.run_clip(d, "f7c6ec2", ["--review"])
            self.assertEqual(rc, 0)
            self.assertEqual(calls, [("4e381b7, 3D rendered at f7c6ec2", True, "review frame, not for publishing")])
            self.assertTrue(json.loads(stamp.sidecar(d / "clip.mp4").read_text())["review"])
            rc, calls = self.run_clip(d, "4e381b7")
            self.assertEqual((rc, calls), (0, [("4e381b7", False, "wide")]))
            side = json.loads(stamp.sidecar(d / "clip.mp4").read_text())
            self.assertEqual(side, {"rendered_at": "4e381b7", "composed_at": "4e381b7", "footer": "4e381b7",
                                    "review": False})


try:
    import numpy as np
    import overview_guard  # numpy and media/style.py (matplotlib); its decoding needs imageio-ffmpeg, not these tests
except ImportError:
    overview_guard = None


@unittest.skipIf(overview_guard is None, "needs numpy and matplotlib")
class OverviewGuard(unittest.TestCase):
    SPANS = [(100, 200, "a"), (300, 350, "b")]

    def test_window_follows_rc_lookahead(self):
        for n in (10, 50):
            w = overview_guard.windows(400, self.SPANS, n)
            self.assertEqual(list(np.flatnonzero(w)), list(range(100 - n, 100)) + list(range(300 - n, 300)))
        self.assertEqual(int(overview_guard.windows(400, [(5, 9, "c")], 50).sum()), 5)  # clipped at frame 0

    def test_zero_outside_the_window_tolerance_inside(self):
        near = overview_guard.windows(400, self.SPANS, 50)
        ok = {49: 0.0, 60: 7.2, 99: 0.5, 250: 0.0}
        self.assertEqual(overview_guard.judge(ok, near, 8.0), ([], [], 2))
        over, outside, _ = overview_guard.judge({**ok, 49: 0.01}, near, 8.0)  # one block, one level, outside
        self.assertEqual((over, outside), ([], [(49, 0.01)]))
        over, outside, _ = overview_guard.judge({**ok, 60: 8.5}, near, 8.0)
        self.assertEqual((over, outside), ([(60, 8.5)], []))

    def test_lookahead_read_from_the_stream_and_must_agree(self):
        with tempfile.TemporaryDirectory() as d:
            d = Path(d)
            for name, n in (("a.mp4", 50), ("b.mp4", 50), ("c.mp4", 40)):
                (d / name).write_bytes(b"ftyp junk x264 - core 159 - options: cabac=1 rc_lookahead=" + str(n).encode()
                                       + b" rc=crf mbtree=1")
            (d / "none.mp4").write_bytes(b"ftyp no encoder settings here")
            self.assertEqual(overview_guard.lookahead(d / "c.mp4"), 40)
            self.assertEqual(overview_guard.common_lookahead(d / "a.mp4", d / "b.mp4"), 50)
            with self.assertRaises(SystemExit):
                overview_guard.common_lookahead(d / "a.mp4", d / "c.mp4")
            with self.assertRaises(SystemExit):
                overview_guard.lookahead(d / "none.mp4")

    def test_main_judges_with_the_lookahead_read_from_the_files(self):
        """main() on a stub MP4 pair encoded with rc_lookahead=10, one flight scene at 100-200: a frame
        that differs 8 before the scene passes, one that differs 15 before it fails, so main() uses
        neither a fixed 50 nor any other window than the files'."""
        def run(d, diff_at):
            (d / "two.mp4").write_bytes(b"x264 - core 159 - options: cabac=1 rc_lookahead=10 rc=crf")
            (d / "three.mp4").write_bytes(b"x264 - core 159 - options: cabac=1 rc_lookahead=10 rc=crf")
            hashes = json.dumps({"frames": ["h"] * 300})
            for n in ("two.json", "three.json", "data.json"):
                (d / n).write_text(hashes if n != "data.json" else "{}", encoding="utf-8")

            def frames(path):
                for k in range(300):
                    f = np.zeros((8, 8, 3), np.uint8)
                    if path.name == "three.mp4" and k == diff_at:
                        f[:] = 2
                    yield f

            argv = ["--data", str(d / "data.json"), "--two", str(d / "two.mp4"), "--three", str(d / "three.mp4"),
                    "--two-hashes", str(d / "two.json"), "--three-hashes", str(d / "three.json"),
                    "--out", str(d / "guard.json")]
            with mock.patch.object(overview_guard, "flight_frames", return_value=(300, [(100, 200, "a")])),                     mock.patch.object(overview_guard, "frames", frames),                     mock.patch.object(sys, "stderr", io.StringIO()):
                rc = overview_guard.main(argv)
            return rc, json.loads((d / "guard.json").read_text(encoding="utf-8"))

        with tempfile.TemporaryDirectory() as d:
            rc, res = run(Path(d), 92)
            self.assertEqual((rc, res["rc_lookahead"], res["window_frames"], res["outside_window_nonzero"]), (0, 10, 10, 0))
            rc, res = run(Path(d), 85)
            self.assertEqual((rc, res["outside_window_nonzero"], res["outside_first"]), (1, 1, [[85, 2.0]]))


if __name__ == "__main__":
    unittest.main()
