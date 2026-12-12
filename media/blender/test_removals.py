"""Every removal in make_3d.sh, overview_3d.sh and the Python they run is listed here with what
bounds it, and nothing under a user's --out is removed recursively except through owned.py.
Standard library only: python3 -m unittest discover -s media/blender -p 'test_*.py'

A new removal (rm, mv, find -delete, rmtree, unlink, os.remove, a rename) fails test_every_removal_is_listed
until it is added to REMOVALS with its bound, so the table in media/blender/README.md stays the whole
list.

What the scan does not see: a removal whose command is held in a variable or built by eval, backticks
or $(...), rsync --delete, a truncating redirect (> file), python -c, or one run through subprocess
or os.system. The scanned files have no eval, backticks or rsync, and no command substitution that
builds a removal. python -c runs three times, in overview_3d.sh's at, r2 and r1: arithmetic on its
arguments that prints one number and touches no file. Their truncating redirects write only into the work folders ($work/requirements.txt,
the runner logs, $work/check.log, $w/stamps.json). Their subprocesses are git and wslpath (read only),
ffmpeg, Blender, and the flight binaries under the runner's --out in $work. A review has to catch a new
use of any of these.

ShellPaths runs both scripts: --out inside their work folder is refused, with nothing removed, however
the path is written (trailing slash, relative or linked MEDIA_CACHE, linked or not yet made --out), and
/ is refused as MEDIA_CACHE or --out."""

from __future__ import annotations

import os
import re
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SHELL = ["media/blender/make_3d.sh", "media/blender/overview_3d.sh", "media/blender/paths.sh",
         "media/blender/watch.sh", "media/env.sh", "scripts/env.sh"]
# The Python the two scripts run: everything in media/blender but the tests, media/video.py and
# media/fly.py, and the runners make_3d.sh calls with the modules they import.
PYTHON = sorted({p.relative_to(ROOT).as_posix() for p in (ROOT / "media/blender").glob("*.py")
                 if not p.name.startswith("test_")}
                | {"media/video.py", "media/fly.py", "tools/sil/hs_sil.py", "tools/sil/sil_fdir.py",
                   "tools/sil/sil_triplex.py", "tools/sil/fdir_classes.py"})

SH_REMOVAL = re.compile(r"(^|[\s;&|(])(rm|rmdir|mv|unlink|shred|truncate)\s|\s-delete\b")
PY_REMOVAL = re.compile(r"rmtree\(|\.unlink\(|os\.remove\(|os\.unlink\(|\.rmdir\(|shutil\.move\(|os\.replace\("
                        r"|os\.rename\(|\.rename\(|TemporaryDirectory\(|\.replace\(\s*[A-Za-z_][\w.]*\s*\)")

# (file, the line, stripped) -> what bounds it. The README's removal table is this.
CACHE = "$work: $MEDIA_CACHE/work/3d-<flight>, the cache's, this script's own; --out may not be inside it"
REMOVALS = {
    ("media/blender/make_3d.sh", 'rm -rf "$work/plain" "$work/export" "$work/media"'): CACHE,
    ("media/blender/make_3d.sh",
     'rm -f "$out/flight"/*.hssens "$out/flight/sim"/*.hssens "$out/flight"/*.hsnav  # the binary sensor logs: '
     'not drawn'):
        "files of the flight copy make_3d.sh has just made (owned.py --remove-copy, mkdir, --mark-copy, then cp)",
    ("media/blender/make_3d.sh", 'rm -f "$out/check.json"'): "one file by its fixed name, check.py's output",
    ("media/blender/overview_3d.sh", 'rm -rf "${w:?}"'):
        "$w: $MEDIA_CACHE/work/overview, the cache's, this script's own; --out may not be inside it",
    ("media/blender/overview_3d.sh",
     'for f in hoverslam-overview.mp4 hoverslam-overview.vtt storyboard.md; do mv "$m/$f" "$w/$1/$f"; done'):
        "named files moved inside $w",
    ("media/blender/compose.py", "stamps.sidecar(f).unlink(missing_ok=True)"):
        "one file by its fixed name: the <clip>.stamp.json beside the clip or poster being written",
    ("media/blender/owned.py", "e.unlink()"):
        "files of a picture set, after check_pictures: every entry a PNG or log render.py writes there",
    ("media/blender/owned.py", "shutil.rmtree(d)"): "a flight copy that carries make_3d.sh's mark",
    ("media/fly.py", "old.unlink()"):
        "files in <--work>/<flight>/rec, the recording folder fly.py makes; make_3d.sh's --work is under $work",
    ("tools/sil/hs_sil.py", "shutil.rmtree(sim_out, ignore_errors=True)"):
        "<--out>/<run>/sim, hs-sim's output of the same run; make_3d.sh's --out is under $work",
    ("tools/sil/hs_sil.py", "(run_dir / EVENT_LOG).unlink(missing_ok=True)"): "a named file of the run, under $work",
    ("tools/sil/hs_sil.py", "(run_dir / LANDED_STATE).unlink(missing_ok=True)"): "a named file of the run, under $work",
    ("tools/sil/hs_sil.py", "(run_dir / RELAY_RESULT).unlink(missing_ok=True)"): "a named file of the run, under $work",
    ("tools/sil/hs_sil.py", "shutil.rmtree(d)"):
        "<--out>/seed-* folders holding the runner's commands.txt, of an earlier campaign; --out under $work",
    ("media/video.py", 'with tempfile.TemporaryDirectory(prefix="video-segments-") as tmp:'):
        "its own temporary folder of scene segments, removed when the joined MP4 is written",
    ("media/blender/frameio.py", "p.unlink()"):
        "a <name>.part a killed render left in render.py's picture folder (frames/ or stills/ under --out)",
    ("media/blender/frameio.py", "f.unlink()"):
        "a picture of the set to render that does not end in IEND: it is rendered again (frames/ under --out)",
    ("media/blender/frameio.py", "os.replace(tmp, path)"):
        "a picture over its own older copy, once its .part is a whole PNG (frames/ or stills/ under --out)",
    ("tools/sil/sil_fdir.py", "records.unlink()"): "the relay's record file, merged into the run's .hssens; under $work",
}


def found() -> set[tuple[str, str]]:
    out = set()
    for f in SHELL + PYTHON:
        pat = SH_REMOVAL if f.endswith(".sh") else PY_REMOVAL
        for line in (ROOT / f).read_text(encoding="utf-8").splitlines():
            s = line.strip()
            if not s or s.startswith("#"):
                continue
            if pat.search(s if f.endswith(".sh") else s.split("#")[0]):
                out.add((f, s))
    return out


class Removals(unittest.TestCase):
    def test_every_removal_is_listed(self):
        f = found()
        self.assertEqual(sorted(f - set(REMOVALS)), [], "a removal not in REMOVALS: add it with what bounds it")
        self.assertEqual(sorted(set(REMOVALS) - f), [], "REMOVALS lists a removal that is gone")

    def test_recursive_removals_only_in_the_cache_or_through_owned(self):
        for (f, line), _ in REMOVALS.items():
            if f.endswith(".sh") and re.search(r"\brm\s+-[a-z]*r", line):
                targets = re.findall(r'"([^"]+)"', line)
                self.assertTrue(targets and all(t.startswith(("$work/", "${w:?}")) for t in targets), (f, line))
            if f.startswith("media/blender/") and "rmtree" in line:
                self.assertEqual(f, "media/blender/owned.py", line)

    def test_the_runners_write_under_the_cache(self):
        text = (ROOT / "media/blender/make_3d.sh").read_text(encoding="utf-8")
        calls = re.findall(r'^\s*(?:hs|fdir) "([^"]+)"', text, re.M)
        # runner <log> python3 <script> ...: its --out or --work, on the line or the continued one
        for m in re.finditer(r'^\s*runner (?:[^\n]*\\\n)?[^\n]*', text, re.M):
            calls += [c for c in re.findall(r'--(?:out|work) "([^"]+)"', m.group(0))
                      if c != "$d"]  # "$d": the hs and fdir functions' own argument, checked at their calls
        self.assertEqual(len(calls), 8, calls)  # hs x2, fdir x3, fly x2, sil_triplex
        for c in calls:
            self.assertTrue(c.startswith("$work/"), c)

    def test_out_is_checked_after_paths_sh_resolves_it(self):
        for f in ("media/blender/make_3d.sh", "media/blender/overview_3d.sh"):
            text = (ROOT / f).read_text(encoding="utf-8")
            first_rm = text.index("rm -")
            for call in ('. "$here/paths.sh"', 'MEDIA_CACHE="$(canonical_dir ', 'out="$(canonical_dir ',
                         "own_work ", "outside "):
                self.assertLess(text.index(call), first_rm, (f, call))


BASH = shutil.which("bash")
HERE = ROOT / "media/blender"


@unittest.skipUnless(os.name == "posix" and BASH, "runs the scripts under bash with symbolic links")
class ShellPaths(unittest.TestCase):
    """Each case puts a user's file where the script would empty its work folder and points --out
    there; the script must stop with exit 2 before removing anything."""

    WORK = {"overview_3d.sh": "work/overview", "make_3d.sh": "work/3d-crosswind/plain"}

    def setUp(self):
        self.t = Path(tempfile.mkdtemp(prefix="hs paths "))  # a space in every path
        self.addCleanup(shutil.rmtree, self.t)
        self.cache = self.t / "cache"
        (self.t / "pub.mp4").write_bytes(b"")
        for w in self.WORK.values():
            (self.cache / w / "mine").mkdir(parents=True)
            (self.cache / w / "mine" / "keep.txt").write_text("the user's", encoding="utf-8")

    def run_script(self, script, out, cache, cwd=None):
        args = [BASH, str(HERE / script), "--out", str(out)]
        args += ["--published", str(self.t / "pub.mp4")] if script == "overview_3d.sh" else ["--skip-build"]
        env = {**os.environ, "MEDIA_CACHE": str(cache), "HOME": str(self.t / "home")}
        return subprocess.run(args, env=env, cwd=cwd or self.t, capture_output=True, text=True, timeout=60)

    def assert_refused(self, script, out, cache, cwd=None, says="inside the work folder"):
        r = self.run_script(script, out, cache, cwd)
        self.assertEqual(r.returncode, 2, r.stderr)
        self.assertIn(says, r.stderr)
        for w in self.WORK.values():
            self.assertEqual((self.cache / w / "mine" / "keep.txt").read_text(encoding="utf-8"), "the user's")

    def test_inside_the_work_folder_is_refused_however_written(self):
        (self.t / "cachelink").symlink_to(self.cache)
        for script, w in self.WORK.items():
            mine = self.cache / w / "mine"
            (self.t / f"outlink-{script}").symlink_to(mine)
            with self.subTest(script=script, case="trailing slash"):
                self.assert_refused(script, mine, str(self.cache) + "/")
            with self.subTest(script=script, case="relative MEDIA_CACHE"):
                self.assert_refused(script, mine, "cache", cwd=self.t)
            with self.subTest(script=script, case="linked MEDIA_CACHE"):
                self.assert_refused(script, mine, self.t / "cachelink")
            with self.subTest(script=script, case="--out through the linked MEDIA_CACHE"):
                self.assert_refused(script, self.t / "cachelink" / w / "mine", self.cache)
            with self.subTest(script=script, case="linked --out"):
                self.assert_refused(script, self.t / f"outlink-{script}", self.cache)
            with self.subTest(script=script, case="--out not made yet"):
                self.assert_refused(script, mine / "new" / "deeper", self.cache)

    def test_a_linked_work_folder_is_refused(self):
        for script, w in (("overview_3d.sh", "work/overview"), ("make_3d.sh", "work/3d-crosswind")):
            with self.subTest(script=script):
                user = self.t / f"user-{script}"
                user.mkdir()
                (user / "keep.txt").write_text("theirs", encoding="utf-8")
                shutil.rmtree(self.cache / w)
                (self.cache / w).symlink_to(user)
                r = self.run_script(script, self.t / "out", self.cache)
                self.assertEqual(r.returncode, 2, r.stderr)
                self.assertIn("is a link", r.stderr)
                self.assertEqual((user / "keep.txt").read_text(encoding="utf-8"), "theirs")

    def test_an_unresolvable_path_stops_the_script(self):
        (self.t / "a file").write_text("", encoding="utf-8")
        for script in self.WORK:
            with self.subTest(script=script, case="MEDIA_CACHE"):
                self.assert_refused(script, self.t / "out", self.t / "a file" / "cache", says="cannot resolve MEDIA_CACHE")
            with self.subTest(script=script, case="--out"):
                self.assert_refused(script, self.t / "a file" / "out", self.cache, says="cannot resolve --out")

    def test_the_root_is_refused(self):
        # canonical_dir refuses / itself, so neither the cache nor --out can be the whole filesystem.
        for script in self.WORK:
            with self.subTest(script=script, case="MEDIA_CACHE=/"):
                self.assert_refused(script, self.t / "out", "/", says="cannot resolve MEDIA_CACHE")
            with self.subTest(script=script, case="--out /"):
                self.assert_refused(script, "/", self.cache, says="cannot resolve --out")

    def test_a_published_file_inside_the_work_folder_is_refused(self):
        # It would be removed with the folder before before_after.py reads it.
        mine = self.cache / "work/overview/mine"
        (mine / "old.mp4").write_bytes(b"the old cut")
        (self.t / "cachelink").symlink_to(self.cache)
        for case, pub in (("as written", mine / "old.mp4"),
                          ("through a linked MEDIA_CACHE", self.t / "cachelink/work/overview/mine/old.mp4")):
            with self.subTest(case):
                args = [BASH, str(HERE / "overview_3d.sh"), "--out", str(self.t / "out"), "--published", str(pub)]
                env = {**os.environ, "MEDIA_CACHE": str(self.cache), "HOME": str(self.t / "home")}
                r = subprocess.run(args, env=env, cwd=self.t, capture_output=True, text=True, timeout=60)
                self.assertEqual(r.returncode, 2, r.stderr)
                self.assertIn("is inside the work folder", r.stderr)
                self.assertIn("copy it elsewhere first", r.stderr)
                self.assertEqual((mine / "old.mp4").read_bytes(), b"the old cut")
                self.assertEqual((mine / "keep.txt").read_text(encoding="utf-8"), "the user's")

    def test_an_ordinary_new_out_passes_the_check(self):
        # overview_3d.sh goes on to its input checks (no venv here); nothing in the cache is removed.
        out = self.t / "new out" / "overview"
        r = self.run_script("overview_3d.sh", out, str(self.cache) + "/")
        self.assertEqual(r.returncode, 2, r.stderr)
        self.assertIn("no venv", r.stderr)
        self.assertTrue(out.is_dir())
        # make_3d.sh would go on to build, so its check is run through paths.sh with the same calls.
        sh = (f'. "{HERE}/paths.sh"; c="$(canonical_dir "$1")" && o="$(canonical_dir "$2")" '
              f'&& w="$(own_work t "$c/work/3d-x")" && outside t "$o" "$c/work" && echo "$o"')
        r = subprocess.run([BASH, "-c", sh, "-", str(self.cache) + "/", str(self.t / "new out" / "3d")],
                           capture_output=True, text=True, timeout=60)
        self.assertEqual((r.returncode, r.stdout.strip()), (0, str((self.t / "new out" / "3d").resolve())), r.stderr)
        self.assertTrue((self.cache / "work/3d-crosswind/plain/mine/keep.txt").exists())

if __name__ == "__main__":
    unittest.main()
