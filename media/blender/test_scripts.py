"""The media shell scripts' own guards, run under bash: watch.sh's stall check (make_3d.sh's render
steps), media/env.sh's build folder per checkout, and media/build.sh's message for a build folder
configured from another checkout. Standard library only:
python3 -m unittest discover -s media/blender -p 'test_*.py'"""

from __future__ import annotations

import os
import shutil
import subprocess
import tempfile
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
BASH = shutil.which("bash")


def bash(script: str, *args: str, env: dict | None = None, timeout: float = 60) -> subprocess.CompletedProcess:
    return subprocess.run([BASH, "-c", script, "-", *args], capture_output=True, text=True, timeout=timeout,
                          env={**os.environ, **(env or {})})


@unittest.skipUnless(os.name == "posix" and BASH, "runs bash")
class Watch(unittest.TestCase):
    WATCH = f'. "{ROOT}/media/blender/watch.sh"; '

    def setUp(self):
        self.t = Path(tempfile.mkdtemp(prefix="hs watch "))
        self.addCleanup(shutil.rmtree, self.t)
        self.log = self.t / "render.log"

    def test_a_silent_command_is_stopped(self):
        # A launcher that waits with no output, as WSL's does once Windows has ended Blender.
        t0 = time.monotonic()
        r = bash(self.WATCH + 'run_watched 2 "$1" sh -c "echo started; echo \\$\\$ > \\"$2\\"; exec sleep 300"',
                 str(self.log), str(self.t / "pid"))
        self.assertEqual(r.returncode, 1, r.stderr)
        self.assertIn("no output for", r.stderr)
        self.assertLess(time.monotonic() - t0, 30)
        pid = int((self.t / "pid").read_text())
        time.sleep(0.5)
        with self.assertRaises(ProcessLookupError):
            os.kill(pid, 0)  # the command it started is gone
        self.assertIn("started", self.log.read_text())

    def test_a_command_that_keeps_writing_runs_to_its_end(self):
        r = bash(self.WATCH + 'run_watched 3 "$1" sh -c "for i in 1 2 3 4 5 6 7 8; do echo frame \\$i; sleep 1; done"',
                 str(self.log))
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertIn("frame 8", self.log.read_text())
        self.assertIn("frame 8", r.stdout)  # shown as it comes, too

    def test_the_exit_code_is_kept(self):
        r = bash(self.WATCH + 'run_watched 30 "$1" sh -c "echo x; exit 3" || echo "rc=$?"', str(self.log))
        self.assertIn("rc=3", r.stdout)

    def test_make_3d_watches_both_render_steps(self):
        text = (ROOT / "media/blender/make_3d.sh").read_text(encoding="utf-8")
        self.assertIn('. "$here/watch.sh"', text)
        self.assertIn('run_watched "$stall" "$log" "$blender"', text)
        for step in ('watched "$work/render-clip.log" clip ', 'watched "$work/render-stills.log" stills '):
            self.assertIn(step, text)
        for unwatched in ('render.py")" -- clip', 'render.py")" -- stills'):
            self.assertNotIn(unwatched, text)


@unittest.skipUnless(os.name == "posix" and BASH, "runs bash")
class BuildFolder(unittest.TestCase):
    def setUp(self):
        self.t = Path(tempfile.mkdtemp(prefix="hs build "))
        self.addCleanup(shutil.rmtree, self.t)

    def test_one_build_folder_per_checkout(self):
        def root_for(media_dir):
            r = bash(f'. "{media_dir}/env.sh" && echo "$HS_BUILD_ROOT"', env={"MEDIA_CACHE": str(self.t / "cache"),
                                                                            "HS_BUILD_ROOT": "", "CARGO_TARGET_DIR": ""})
            self.assertEqual(r.returncode, 0, r.stderr)
            return r.stdout.strip()

        other = self.t / "clone"
        (other / "media").mkdir(parents=True)
        (other / "scripts").mkdir()
        shutil.copy(ROOT / "media/env.sh", other / "media/env.sh")
        shutil.copy(ROOT / "scripts/env.sh", other / "scripts/env.sh")
        here, there = root_for(ROOT / "media"), root_for(other / "media")
        for r in (here, there):
            self.assertRegex(r, "^" + str(self.t / "cache" / "build") + "/[0-9a-f]{12}$")
        self.assertNotEqual(here, there)
        self.assertEqual(here, root_for(ROOT / "media"))  # the same checkout keeps its folder

    def test_a_folder_from_another_checkout_is_refused_with_what_to_do(self):
        fsw = self.t / "root" / "fsw-faults"
        fsw.mkdir(parents=True)
        (fsw / "CMakeCache.txt").write_text("CMAKE_HOME_DIRECTORY:INTERNAL=/somewhere/else/fsw\n", encoding="utf-8")
        r = bash(f'"{ROOT}/media/build.sh"', env={"HS_BUILD_ROOT": str(self.t / "root"),
                                                   "MEDIA_CACHE": str(self.t / "cache")})
        self.assertEqual(r.returncode, 2, r.stderr)
        self.assertIn("was configured for /somewhere/else/fsw, not for this checkout", r.stderr)
        self.assertIn("unset HS_BUILD_ROOT", r.stderr)
        self.assertEqual((fsw / "CMakeCache.txt").read_text(encoding="utf-8"),
                         "CMAKE_HOME_DIRECTORY:INTERNAL=/somewhere/else/fsw\n")


import sys  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
import public  # noqa: E402


class Public(unittest.TestCase):
    LOCAL = ["/home/someone/hs-final/media/blender/out/x1/a.mp4", "see /mnt/c/Users/x/y", "/tmp/abc/d",
             r"C:\Users\x\Videos", "C:/Users/x", r"\\wsl.localhost\Ubuntu\home", "~/.cache/x",
             "/Users/x/file", "/root/x"]
    CLEAN = ["https://github.com/SungHyunC/hoverslam/pull/46", "crosswind/hoverslam-3d-crosswind.mp4",
             "T+20.0 s, 1:30 of the overview", "media/blender/out/<flight>/", "rendered_at: d338717",
             "00:01:02.500 --> 00:01:05.000", "sim/truth.csv and events.csv", "a/b and /c: ratio 3/4"]

    def test_local_paths_are_found(self):
        for s in self.LOCAL:
            with self.subTest(s=s):
                self.assertTrue(public.hits(s), s)

    def test_ordinary_text_is_not(self):
        for s in self.CLEAN:
            with self.subTest(s=s):
                self.assertEqual(public.hits(s), [], s)

    def test_home_and_user_values(self):
        self.assertTrue(public.hits("x /srv/build/alice/y", home="/srv/build/alice"))
        self.assertTrue(public.hits("made by alice on", user="alice"))
        self.assertEqual(public.hits("malice aforethought", user="alice"), [])

    def test_main_fails_on_a_file_with_one(self):
        with tempfile.TemporaryDirectory() as d:
            good, bad = Path(d) / "good.json", Path(d) / "stamps.json"
            good.write_text('{"crosswind/a.mp4": {"footer": "d338717"}}', encoding="utf-8")
            bad.write_text('{"/home/u/hs/media/blender/out/crosswind/a.mp4": {}}', encoding="utf-8")
            env = {"HOME": "/nonexistent-home", "USER": "nobody-here"}
            ok = subprocess.run([sys.executable, str(ROOT / "media/blender/public.py"), str(good)],
                                capture_output=True, text=True, env={**os.environ, **env})
            no = subprocess.run([sys.executable, str(ROOT / "media/blender/public.py"), str(good), str(bad)],
                                capture_output=True, text=True, env={**os.environ, **env})
            self.assertEqual((ok.returncode, no.returncode), (0, 1), no.stderr)
            self.assertIn("stamps.json", no.stderr)

    def test_both_scripts_run_it_on_their_text_outputs(self):
        m3 = (ROOT / "media/blender/make_3d.sh").read_text(encoding="utf-8")
        self.assertIn('texts=("$out/check.json" "$out"/inert*.json "$out"/*.stamp.json)', m3)
        self.assertIn('"$py" "$here/public.py" "${texts[@]}"', m3)
        ov = (ROOT / "media/blender/overview_3d.sh").read_text(encoding="utf-8")
        self.assertIn('"$py" "$here/public.py" "$w/stamps.json" "$w/guard.json" "$w/hoverslam-overview.vtt" '
                      '"$w/storyboard.md"', ov)
        self.assertLess(ov.index("public.py"), ov.index('for f in "${RESULTS[@]}"; do cp'))


if __name__ == "__main__":
    unittest.main()
