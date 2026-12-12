"""The fault clips' pure-Python parts: story.py's decoding, the short picture's framing (cut.py)
inert.py's comparison and stamp.py's commit stamp. Standard library only:
python3 -m unittest discover -s media/blender -p 'test_*.py'"""

from __future__ import annotations

import hashlib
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


def key(f: Path) -> str:
    return f"{f.parent.name}/{f.name}"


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

    def test_composed_from_keys_name_no_local_path(self):
        with tempfile.TemporaryDirectory() as d:
            f = Path(d) / "crosswind" / "hoverslam-3d-crosswind.mp4"
            f.parent.mkdir()
            f.write_text("")
            stamp.write_sidecar(f, "a", "a", "a", False)
            self.assertEqual(list(stamp.composed_from([f])), ["crosswind/hoverslam-3d-crosswind.mp4"])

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
            self.assertEqual(stamp.composed_from([good])[key(good)]["footer"], "a")
            for name, side in cases.items():
                f = d / f"{name}.mp4"
                f.write_text("")
                stamp.sidecar(f).write_text(json.dumps(side))
                with self.assertRaises(stamp.StaleFrames, msg=name):
                    stamp.composed_from([good, f])
                self.assertEqual(stamp.composed_from([good, f], review=True)[key(f)], side)
            bare = d / "bare.mp4"
            bare.write_text("")
            with self.assertRaises(stamp.StaleFrames):
                stamp.composed_from([good, bare])
            self.assertIsNone(stamp.composed_from([bare], review=True)[key(bare)])

    def test_sidecar_round_trip(self):
        with tempfile.TemporaryDirectory() as d:
            f = Path(d) / "clip.mp4"
            f.write_text("")
            stamp.write_sidecar(f, "a", "a", "a", False)
            self.assertEqual(stamp.composed_from([f])[key(f)]["composed_at"], "a")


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
            import ffpin  # compose.py's: on the path once compose.py is imported
            self.assertEqual(side, {"rendered_at": "4e381b7", "composed_at": "4e381b7", "footer": "4e381b7",
                                    "review": False, "ffmpeg": ffpin.PINNED})


try:
    import numpy as np
    import overview_guard  # numpy and media/style.py (matplotlib); its decoding needs imageio-ffmpeg, not these tests
    import ffpin  # media/ffpin.py (imageio-ffmpeg only when called)
except ImportError:
    overview_guard = None


@unittest.skipIf(overview_guard is None, "needs numpy and matplotlib")
class OverviewGuard(unittest.TestCase):
    """main() on stub decoded frames and stub probes: 4,500 frames (EXPECTED_FRAMES), one flight scene
    at 100-200. Every frame outside it must be equal, exactly; nothing inside it is compared; each
    file's length, frame rate, size, pixel format and duration are required."""

    N = 4500
    GOOD = {"width": 1920, "height": 1080, "fps": "30", "pix_fmt": "yuv420p", "duration_s": 150.0}

    def run_guard(self, d, three=lambda k, f: f, hashes3=None, n2=N, n3=N, probe3=None, scenes=N, packets3=None):
        for n in ("two.mp4", "three.mp4"):
            (d / n).write_bytes(b"")
        (d / "data.json").write_text("{}", encoding="utf-8")
        (d / "two.json").write_text(json.dumps({"frames": [f"h{k}" for k in range(self.N)]}), encoding="utf-8")
        h3 = hashes3 if hashes3 is not None else [f"h{k}" for k in range(self.N)]
        (d / "three.json").write_text(json.dumps({"frames": h3}), encoding="utf-8")

        def frames(path):
            if path.name == "three.mp4":
                for k in range(n3):
                    yield three(k, overview_guard_base(k))
            else:
                for k in range(n2):
                    yield overview_guard_base(k)

        def probe(path):
            return dict(probe3 if (probe3 is not None and path.name == "three.mp4") else self.GOOD)

        def packets(path):
            if packets3 is not None and path.name == "three.mp4":
                return packets3
            return (1, 15360), [(512 * k, 512) for k in range(self.N)]

        argv = ["--data", str(d / "data.json"), "--two", str(d / "two.mp4"), "--three", str(d / "three.mp4"),
                "--two-hashes", str(d / "two.json"), "--three-hashes", str(d / "three.json"),
                "--out", str(d / "guard.json")]
        err = io.StringIO()
        with mock.patch.object(overview_guard, "flight_frames", return_value=(scenes, [(100, 200, "a")])), \
                mock.patch.object(overview_guard, "frames", frames), mock.patch.object(overview_guard, "probe", probe),                 mock.patch.object(overview_guard, "packets", packets), \
                mock.patch.object(ffpin, "version", return_value="4.2.2-static"), mock.patch.object(sys, "stderr", err):
            rc = overview_guard.main(argv)
        self.stderr = err.getvalue()
        return rc, json.loads((d / "guard.json").read_text(encoding="utf-8"))

    def test_equal_outside_passes_whatever_the_flight_scene_holds(self):
        def three(k, f):
            return f + 50 if 100 <= k < 200 else f
        with tempfile.TemporaryDirectory() as d:
            rc, res = self.run_guard(Path(d), three)
        self.assertEqual((rc, res["frames_compared"], res["encoded_frames_differing"], res["faults"]),
                         (0, 4400, 0, []))
        self.assertEqual(res["ffmpeg"], "4.2.2-static")

    def test_one_pixel_one_level_fails_anywhere_outside(self):
        for at in (0, 99, 200, 4499):  # next to the scene too: no window is allowed any more
            def three(k, f, at=at):
                if k == at:
                    f = f.copy()
                    f[3, 3, 1] ^= 1
                return f
            with self.subTest(frame=at), tempfile.TemporaryDirectory() as d:
                rc, res = self.run_guard(Path(d), three)
                self.assertEqual((rc, res["encoded_frames_differing"], res["encoded_first"][0][0]), (1, 1, at))
                self.assertIn(f"first: {at} at ", self.stderr)  # the frame is named where overview_3d.sh shows it

    def test_a_swapped_pair_fails(self):
        def three(k, f):
            return {50: overview_guard_base(51), 51: overview_guard_base(50)}.get(k, f)
        with tempfile.TemporaryDirectory() as d:
            rc, res = self.run_guard(Path(d), three)
        self.assertEqual((rc, [e[0] for e in res["encoded_first"]]), (1, [50, 51]))
        self.assertIn("first: 50 at 1.67 s, 51 at 1.70 s", self.stderr)

    def test_a_composed_difference_fails_alone(self):
        h3 = [f"h{k}" for k in range(self.N)]
        h3[250] = "other"
        with tempfile.TemporaryDirectory() as d:
            rc, res = self.run_guard(Path(d), hashes3=h3)
        self.assertEqual((rc, res["composed_frames_differing"], res["encoded_frames_differing"]), (1, 1, 0))

    def test_each_file_must_have_exactly_the_expected_frames(self):
        for case, kw, key in (("3D one frame more", {"n3": 4501}, "three_decoded"),
                              ("2D one frame more", {"n2": 4501}, "two_decoded"),
                              ("3D one frame less", {"n3": 4499}, "three_decoded"),
                              ("2D one frame less", {"n2": 4499}, "two_decoded"),
                              ("both a second more", {"n2": 4530, "n3": 4530}, "two_decoded")):
            with self.subTest(case), tempfile.TemporaryDirectory() as d:
                rc, res = self.run_guard(Path(d), **kw)
                self.assertEqual(rc, 1)
                self.assertNotEqual(res["frame_counts"][key], 4500)
                self.assertTrue(any(f.startswith(key) for f in res["faults"]), res["faults"])

    def test_a_scene_list_of_another_length_fails(self):
        with tempfile.TemporaryDirectory() as d:
            rc, res = self.run_guard(Path(d), scenes=4530)
        self.assertEqual((rc, res["frame_counts"]["scene_list"]), (1, 4530))

    def test_the_stream_must_say_30_fps_1080p_yuv420p_150_s(self):
        for case, change in (("25 fps", {"fps": "25"}), ("720p", {"width": 1280, "height": 720}),
                             ("yuv444p", {"pix_fmt": "yuv444p"}), ("180 s", {"duration_s": 180.0}),
                             ("no duration", {"duration_s": None})):
            with self.subTest(case), tempfile.TemporaryDirectory() as d:
                rc, res = self.run_guard(Path(d), probe3={**self.GOOD, **change})
                self.assertEqual(rc, 1)
                self.assertTrue(any(f.startswith("three:") for f in res["faults"]), res["faults"])

    def test_the_packets_must_be_evenly_timed_at_30_fps(self):
        good = [(512 * k, 512) for k in range(self.N)]
        # Coded order (B-frames): the timestamps are checked in presentation order.
        shuffled = [good[k ^ 1] for k in range(self.N)]
        self.assertEqual(overview_guard.packet_faults((1, 15360), shuffled), [])
        uneven = [(512 * k + (154 if k % 2 else 0), 512) for k in range(self.N)]  # odd frames 10 ms late
        for case, tb, pk in (("30.001 fps", (1, 15360), [(511 * k, 511) for k in range(self.N)]),
                             ("uneven frame times", (1, 15360), uneven),
                             ("one packet long", (1, 15360), good[:9] + [(512 * 9, 1024)] + good[10:]),
                             ("a gap", (1, 15360), good[:100] + [(t + 512, d) for t, d in good[100:]]),
                             ("4,501 packets", (1, 15360), good + [(512 * self.N, 512)]),
                             ("a time base without 1/30 s", (1, 30001), [(1000 * k, 1000) for k in range(self.N)]),
                             ("no time base", None, good)):
            with self.subTest(case):
                self.assertTrue(overview_guard.packet_faults(tb, pk))
                with tempfile.TemporaryDirectory() as d:
                    rc, res = self.run_guard(Path(d), packets3=(tb, pk))
                self.assertEqual(rc, 1)
                self.assertTrue(any(f.startswith("three: packet") for f in res["faults"]), res["faults"])

    def test_parse_packets_reads_framemd5(self):
        text = ("#format: frame checksums\n#version: 2\n#hash: MD5\n#tb 0: 1/15360\n#media_type 0: video\n"
                "#codec_id 0: h264\n#dimensions 0: 1920x1080\n#sar 0: 1/1\n"
                "#stream#, dts,        pts, duration,     size, hash\n"
                "0,      -1024,          0,      512,    40433, 0a1b\n"
                "0,       -512,       1536,      512,     1210, 2c3d\n")
        self.assertEqual(overview_guard.parse_packets(text), ((1, 15360), [(0, 512), (1536, 512)]))

    def test_ffmpeg_must_exit_0(self):
        # A damaged file: ffmpeg decodes what it can and exits non-zero. The frames it gave are not enough.
        frame = bytes(1920 * 1080 * 3)
        for rc in (0, 1, 69):
            proc = mock.Mock(stdout=io.BytesIO(frame * 3), returncode=rc)
            proc.wait.return_value = rc
            with self.subTest(rc=rc), mock.patch.object(overview_guard.subprocess, "Popen", return_value=proc),                     mock.patch.object(ffpin, "exe", return_value="ffmpeg"):
                got = overview_guard.frames(Path("x.mp4"))
                if rc == 0:
                    self.assertEqual(len(list(got)), 3)
                else:
                    with self.assertRaisesRegex(SystemExit, rf"could not decode all of x\.mp4 \(exit {rc}\)"):
                        list(got)

    def test_parse_probe_reads_ffmpeg_4_2_2(self):
        err = ("Input #0, mov,mp4,m4a,3gp,3g2,mj2, from 'x.mp4':\n  Duration: 00:02:30.00, start: 0.000000, bitrate: 630 kb/s\n"
               "    Stream #0:0(und): Video: h264 (High) (avc1 / 0x31637661), yuv420p(tv, bt709), 1920x1080, "
               "627 kb/s, 30 fps, 30 tbr, 15360 tbn, 60 tbc (default)\n")
        self.assertEqual(overview_guard.parse_probe(err),
                         {"duration_s": 150.0, "pix_fmt": "yuv420p", "width": 1920, "height": 1080, "fps": "30"})
        self.assertEqual(overview_guard.stream_faults(overview_guard.parse_probe(err)), [])
        self.assertEqual(overview_guard.parse_probe(err.replace("30 fps", "25 fps"))["fps"], "25")


def overview_guard_base(k):
    """A 16x16 frame lit at one pixel that moves with k: each frame distinct, so a swap shows."""
    f = np.zeros((16, 16, 3), np.uint8)
    f[k % 16, (k // 16) % 16] = 200
    return f


try:
    import imageio_ffmpeg  # noqa: F401
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    import video  # media/video.py: Pillow, matplotlib's fonts, imageio-ffmpeg
except ImportError:
    video = None


@unittest.skipIf(video is None, "needs Pillow, matplotlib, numpy and imageio-ffmpeg")
class SegmentedEncode(unittest.TestCase):
    """video.py's encode_segment and join_segments with the real encoder, at 320x180: the joined MP4
    decodes to each scene's own frames, and two cuts that differ in one scene decode equal, exactly,
    everywhere else (the property overview_guard.py relies on)."""

    def cut(self, d, name, scenes):
        segs = []
        for k, frames in enumerate(scenes):
            seg = d / f"{name}-{k}.mp4"
            enc = video.encode_segment(seg, 20)
            for f in frames:
                enc.stdin.write(f.tobytes())
            enc.stdin.close()
            self.assertEqual(enc.wait(timeout=120), 0)
            segs.append(seg)
        out = d / f"{name}.mp4"
        video.join_segments(segs, out, d / f"{name}.txt", timeout=120)
        return out, segs

    def decode(self, path):
        """Each decoded frame's sha256: a failing comparison of these prints in an instant, where
        assertEqual on the frames' bytes spends minutes in difflib building its message."""
        raw = subprocess.run([imageio_ffmpeg.get_ffmpeg_exe(), "-v", "error", "-i", str(path), "-f", "rawvideo",
                              "-pix_fmt", "rgb24", "-"], capture_output=True, check=True, timeout=120).stdout
        n = 320 * 180 * 3
        return [hashlib.sha256(raw[i:i + n]).hexdigest() for i in range(0, len(raw), n)]

    def test_scenes_outside_the_changed_one_decode_equal(self):
        rng = np.random.default_rng(7)

        def scene(seed, n):
            r = np.random.default_rng(seed)
            base = r.integers(0, 255, (180, 320, 3), dtype=np.uint8)
            return [np.roll(base, 4 * i, axis=1) for i in range(n)]

        # Scene lengths in whole milliseconds (a multiple of 3 frames), as every overview scene is:
        # the concat demuxer starts each segment at the previous one's MP4 duration, which is
        # stored in milliseconds (test_a_scene_of_a_fraction_of_a_millisecond_is_caught).
        a = [scene(1, 21), scene(2, 24), scene(3, 15)]
        b = [a[0], [f ^ rng.integers(0, 255, f.shape, dtype=np.uint8) for f in a[1]], a[2]]
        with tempfile.TemporaryDirectory() as d, mock.patch.object(video, "W", 320), mock.patch.object(video, "H", 180):
            d = Path(d)
            ja, sa = self.cut(d, "a", a)
            jb, _ = self.cut(d, "b", b)
            da, db = self.decode(ja), self.decode(jb)
            self.assertEqual((len(da), len(db)), (60, 60))
            self.assertEqual(da, sum((self.decode(s) for s in sa), []))  # the join re-encodes nothing
            self.assertEqual((da[:21], da[45:]), (db[:21], db[45:]))
            self.assertNotEqual(da[21:45], db[21:45])
            p = overview_guard.probe(ja)  # the guard's stream check reads the joined file as written
            self.assertEqual((p["width"], p["height"], p["pix_fmt"], p["duration_s"]), (320, 180, "yuv420p", 2.0))
            # ffmpeg's average over 60 frames prints 29.99; the 4,500-frame cuts print 30, which the
            # guard requires.
            self.assertAlmostEqual(float(p["fps"]), 30, delta=0.02)
            # Every packet 1/30 s, evenly spaced, as the guard requires of the 4,500-frame cuts.
            self.assertEqual(overview_guard.packet_faults(*overview_guard.packets(ja), n=60), [])

    def test_a_scene_of_a_fraction_of_a_millisecond_is_caught(self):
        # 20 frames are 666.67 ms; the segment's MP4 says 667, so the next scene starts 5 ticks
        # (1/15360 s) late. Invisible, but not evenly timed: the guard's packet check names it.
        frames = [np.full((180, 320, 3), 6 * i, np.uint8) for i in range(40)]
        with tempfile.TemporaryDirectory() as d, mock.patch.object(video, "W", 320), mock.patch.object(video, "H", 180):
            j, _ = self.cut(Path(d), "a", [frames[:20], frames[20:]])
            faults = overview_guard.packet_faults(*overview_guard.packets(j), n=40)
        self.assertEqual(faults, ["packets: 1 timestamp steps other than 512 (first: 517 after frame 19)"])



@unittest.skipIf(video is None, "needs Pillow, matplotlib, numpy and imageio-ffmpeg")
class VideoPlan(unittest.TestCase):
    """video.py's own checks, without encoding: the join's timeout and the scene lengths."""

    def test_the_join_passes_its_timeout(self):
        # A join that hangs must end: join_segments gives subprocess.run its timeout (O3).
        seen = {}

        def run(cmd, **kw):
            seen.update(kw)
            return subprocess.CompletedProcess(cmd, 0)

        with tempfile.TemporaryDirectory() as d, mock.patch.object(video.subprocess, "run", run),                 mock.patch.object(video.ffpin, "exe", return_value="ffmpeg"):
            d = Path(d)
            video.join_segments([d / "a.mp4", d / "b.mp4"], d / "j.mp4", d / "j.txt", timeout=77)
            self.assertEqual(seen.get("timeout"), 77)
            video.join_segments([d / "a.mp4"], d / "j.mp4", d / "j.txt")
            self.assertEqual(seen.get("timeout"), 600)

    def scene(self, frames):
        return video.Scene("s", "stills/x.png", frames / 30, [])

    def test_scene_lengths_in_whole_milliseconds(self):
        self.assertEqual(video.scene_length_faults([self.scene(n) for n in (3, 21, 60, 4320)]), [])
        bad = video.scene_length_faults([self.scene(21), self.scene(20), self.scene(31)])
        self.assertEqual(bad, ["scene 1 (s): 20 frames, 666.667 ms", "scene 2 (s): 31 frames, 1033.333 ms"])

    def test_plan_only_stops_on_one(self):
        S = [self.scene(4497), self.scene(3), self.scene(20)]
        with tempfile.TemporaryDirectory() as d, mock.patch.object(video, "scenes", return_value=S),                 mock.patch.object(sys, "argv", ["video.py", "--out", d, "--plan-only"]):
            (Path(d) / "data.json").write_text('{"values": {}}', encoding="utf-8")
            with self.assertRaisesRegex(SystemExit, "whole number of milliseconds.*scene 2 .s.: 20 frames"):
                video.main()
            self.assertFalse((Path(d) / "hoverslam-overview.vtt").exists())


if __name__ == "__main__":
    unittest.main()
