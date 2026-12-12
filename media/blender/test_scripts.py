"""The media shell scripts' own guards, run under bash: watch.sh's stall check (make_3d.sh's render
steps), media/env.sh's build folder per checkout, and media/build.sh's message for a build folder
configured from another checkout. Standard library only:
python3 -m unittest discover -s media/blender -p 'test_*.py'"""

from __future__ import annotations

import hashlib
import os
import random
import shutil
import socket
import struct
import subprocess
import sys
import tempfile
import time
import unittest
import zlib
from pathlib import Path
from unittest import mock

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



    def test_the_key_is_the_checkouts_physical_path(self):
        # A checkout reached through a symbolic link keeps its own build folder (cd -P, pwd -P).
        real = self.t / "real"
        (real / "media").mkdir(parents=True)
        (real / "scripts").mkdir()
        shutil.copy(ROOT / "media/env.sh", real / "media/env.sh")
        shutil.copy(ROOT / "scripts/env.sh", real / "scripts/env.sh")
        link = self.t / "link"
        link.symlink_to(real)

        def key(media_dir):
            r = bash(f'. "{media_dir}/env.sh" && echo "$MEDIA_SRC_KEY"', env={"MEDIA_CACHE": str(self.t / "cache")})
            self.assertEqual(r.returncode, 0, r.stderr)
            return r.stdout.strip()

        want = hashlib.sha256((str(real.resolve()) + "\n").encode()).hexdigest()[:12]
        self.assertEqual((key(real / "media"), key(link / "media")), (want, want))

    def test_make_3d_checks_its_own_build_folder_too(self):
        m3 = (ROOT / "media/blender/make_3d.sh").read_text(encoding="utf-8")
        self.assertLess(m3.index('build_folder_ok "$fsw_dir" make_3d.sh || exit 2'), m3.index("cmake -S fsw"))
        fsw = self.t / "fsw-faults"
        fsw.mkdir()
        check = f'. "{ROOT}/media/env.sh" && build_folder_ok "$1" make_3d.sh'
        (fsw / "CMakeCache.txt").write_text("CMAKE_HOME_DIRECTORY:INTERNAL=/somewhere/else/fsw\n", encoding="utf-8")
        r = bash(check, str(fsw), env={"MEDIA_CACHE": str(self.t / "cache")})
        self.assertEqual(r.returncode, 2, r.stderr)
        self.assertIn("make_3d.sh: " + str(fsw) + " was configured for /somewhere/else/fsw, not for this checkout",
                      r.stderr)
        (fsw / "CMakeCache.txt").write_text(f"CMAKE_HOME_DIRECTORY:INTERNAL={(ROOT / 'fsw').resolve()}\n",
                                            encoding="utf-8")
        r = bash(check, str(fsw), env={"MEDIA_CACHE": str(self.t / "cache")})
        self.assertEqual(r.returncode, 0, r.stderr)


@unittest.skipUnless(os.name == "posix" and BASH, "runs bash")
class StallOption(unittest.TestCase):
    def test_the_floor_and_the_form(self):
        # Refused while the options are read, before anything is built or removed.
        for v, msg in (("10", "at least 30"), ("29", "at least 30"), ("0", "at least 30"),
                       ("abc", "whole number"), ("", "whole number"), ("45.5", "whole number")):
            with self.subTest(v=v):
                r = subprocess.run([BASH, str(ROOT / "media/blender/make_3d.sh"), "--stall-seconds", v],
                                   capture_output=True, text=True, timeout=30)
                self.assertEqual(r.returncode, 2, r.stderr)
                self.assertIn(msg, r.stderr)


sys.path.insert(0, str(Path(__file__).resolve().parent))
import public  # noqa: E402

# Made-up local names: a home, a user, a host (full and short).
NAMES = ["/home/zedkin", "zedkin", "qorvath-pc.lan", "qorvath-pc"]


def chunk(kind: bytes, body: bytes) -> bytes:
    return struct.pack(">I", len(body)) + kind + body + struct.pack(">I", zlib.crc32(kind + body))


def png(*chunks: bytes) -> bytes:
    ihdr = chunk(b"IHDR", struct.pack(">IIBBBBB", 1, 1, 8, 2, 0, 0, 0))
    return b"\x89PNG\r\n\x1a\n" + ihdr + b"".join(chunks) + chunk(b"IEND", b"")


def box(kind: bytes, body: bytes) -> bytes:
    return struct.pack(">I", 8 + len(body)) + kind + body


class Public(unittest.TestCase):
    LOCAL = ["/home/someone/hs-final/media/blender/out/x1/a.mp4", "see /mnt/c/Users/x/y", "/tmp/abc/d",
             r"C:\Users\x\Videos", "C:/Users/x", r"\\wsl.localhost\Ubuntu\home", r"\\wsl$\Ubuntu\home", "~/.cache/x",
             "/Users/x/file", "/root/x", r"C:\\Users\\x (JSON)", r"C:\USERS\x", r"d:\work", "cwd=/home/a",
             # a root right after text, any case
             "log:/home/a/b", "see/home/a/b", "file:///home/a/b", "/HOME/A/x",
             # URL-encoded
             "%2Fhome%2Fa%2Fb", "C%3A%5CUsers%5Cx", "%252Fhome%252Fa",
             # the other roots, UNC
             "/opt/x/y", "/srv/x", "/__w/hoverslam/hoverslam/x", "/github/workspace/x", r"\\fileserver\share\x",
             # a drive letter is not a scheme; schemes other than http(s) are not web addresses
             "C://Users/someone/out.mp4", "vscode://file/home/a/b.py", "sftp://box/home/a/b"]
    NAMED = ["made by zedkin on", "made by ZEDKIN on", "built on qorvath-pc.lan", "host QORVATH-PC", "Zedkin's",
             # names inside URL-shaped text, and schemes that name local paths
             "http://QORVATH-PC:5173/", "http://qorvath-pc.local/x", "https://example.org/~zedkin/notes",
             "vscode://file/home/zedkin/a.py", "sftp://box/home/zedkin/a"]
    CLEAN = ["https://github.com/SungHyunC/hoverslam/pull/46", "crosswind/hoverslam-3d-crosswind.mp4",
             "T+20.0 s, 1:30 of the overview", "media/blender/out/<flight>/", "rendered_at: d338717",
             "00:01:02.500 --> 00:01:05.000", "sim/truth.csv and events.csv", "a/b and /c: ratio 3/4",
             # the review's
             "https://github.com/SungHyunC/hoverslam", "T+17.00 s", "2.1 m/s", "1/2", "1/30 s",
             "home in on the pad", "the home position", "ratio 3:2", "C:5 checks",
             # a URL's own path, names inside words
             "https://example.org/home/page", "zedkinsons", "aqorvath-pcb"]

    def test_local_paths_are_found(self):
        for s in self.LOCAL:
            with self.subTest(s=s):
                self.assertTrue(public.hits(s, []), s)

    def test_local_names_are_found_in_any_case(self):
        for s in self.NAMED:
            with self.subTest(s=s):
                self.assertTrue(public.hits(s, NAMES), s)

    def test_ordinary_text_is_not(self):
        for s in self.CLEAN:
            with self.subTest(s=s):
                self.assertEqual(public.hits(s, NAMES), [], s)

    def test_the_allowed_address_only_where_it_is(self):
        # A name that is part of the public address passes there, and only there.
        self.assertEqual(public.hits("see github.com/SungHyunC/hoverslam", ["sunghyunc"]), [])
        self.assertTrue(public.hits("by SungHyunC", ["sunghyunc"]))
        self.assertTrue(public.hits("github.com/SungHyunC/hoverslam-x /home/a/"))
        # The address is a literal: its "." is a dot, not any character.
        for near in ("github-com/SungHyunC/hoverslam", "githubXcom/SungHyunC/hoverslam"):
            with self.subTest(near=near):
                self.assertTrue(public.hits(near, ["sunghyunc"]))

    def test_this_machines_names(self):
        n = public.local_names()
        self.assertIn(socket.gethostname(), n) if len(socket.gethostname()) > 2 else None
        if os.environ.get("HOME", "") not in ("", "/"):
            self.assertIn(os.environ["HOME"], n)

    def test_png_text_chunks(self):
        bad = r"\\wsl.localhost\U\home\a\scene.blend".encode()
        for c in (chunk(b"tEXt", b"File\0" + bad), chunk(b"zTXt", b"File\0\0" + zlib.compress(bad)),
                  chunk(b"iTXt", b"File\0\1\0\0\0" + zlib.compress(bad)),
                  chunk(b"tEXt", b"Note\0C:/Users/x")):
            with self.subTest(c=c[4:8]):
                self.assertTrue(self.scan(png(c)))
        self.assertEqual(self.scan(png(chunk(b"tEXt", b"Software\0compose.py"))), [])

    def test_jpeg_segments(self):
        seg = b"\xff\xfe" + struct.pack(">H", 2 + 10) + b"C:/Users/x"
        app1 = b"\xff\xe1" + struct.pack(">H", 2 + 10) + b"C:\\Users\\x"
        tail = b"\xff\xda\x00\x02" + b"C:/" * 50 + b"\xff\xd9"  # the scan's bytes: not metadata
        self.assertTrue(self.scan(b"\xff\xd8" + seg + tail))
        self.assertTrue(self.scan(b"\xff\xd8" + app1 + tail))
        self.assertEqual(self.scan(b"\xff\xd8" + tail), [])

    def test_mp4_tags(self):
        ftyp = box(b"ftyp", b"isom\0\0\2\0isomiso2avc1mp41")
        mdat = box(b"mdat", b"C:/" * 50)  # sample data: not metadata
        tag = box(b"udta", box(b"meta", b"\0\0\0\0" + box(b"ilst", box(b"\xa9cmt", b"made in C:/Users/x"))))
        self.assertTrue(self.scan(ftyp + box(b"moov", box(b"mvhd", bytes(100)) + tag) + mdat))
        self.assertEqual(self.scan(ftyp + box(b"moov", box(b"mvhd", bytes(100))) + mdat), [])

    def test_raw_bytes_ascii_and_utf16(self):
        rnd = random.Random(7)
        noise = bytes(rnd.getrandbits(8) for _ in range(4096))
        for enc, at in (("ascii", 0), ("utf-16-le", 0), ("utf-16-le", 1), ("utf-16-be", 0), ("utf-16-be", 1)):
            for needle in ("/home/someone/x", "/Users/someone/x", r"\\wsl.localhost\Ubuntu\home",
                           r"\\wsl$\Ubuntu\home", r"\\fileserver\share\x", "zedkin", "ZEDKIN", "qorvath-pc",
                           "Qorvath-PC",
                           # a Windows user folder and a WSL drive mount, whatever the user's name
                           r"C:\Users\bob\x", r"d:\Users\someone\x", "/mnt/c/x/", "/mnt/d/"):
                with self.subTest(enc=enc, at=at, needle=needle):
                    self.assertTrue(self.scan(noise + bytes(at) + needle.encode(enc) + noise))

    # What d39f55f's raw needles matched in 4,295 MB of random bytes (a UNC host with no share, a
    # root in any case with no path after it), and a near miss of each kept needle.
    CHANCE = [rb"\\vQC\ ", rb"\\iXd\ ", rb"\\UKf\ ", rb"\\mlc\ ", rb"\\pNm\ ", rb"\\KaW\ ", b"/ruN/ ",
              b"/run/x ", b"/home/ab/", rb"\\host\ab\ ", b"Zedkin", b"qorvath-p "]

    def test_chance_matches_in_raw_bytes_pass(self):
        rnd = random.Random(5)
        for c in self.CHANCE:
            with self.subTest(c=c):
                self.assertEqual(self.scan(rnd.randbytes(64) + c + b"\0" + rnd.randbytes(64)), [])

    def test_the_raw_needles_chance_rate(self):
        # Each needle's rate is its parts' (k/256)^n; their sum is at or below 1e-12 per byte
        # offset, with the test's names, this machine's, and made-up long and short ones.
        # An open-ended part ({3,}) also matches every longer run: x 1/(1 - p) for each.
        needles = dict(public.raw_needles([]))
        p65, p66 = 65 / 256, 66 / 256
        self.assertAlmostEqual(public.rate(needles["/mnt/ + path"]), 256 ** -5 * p65 ** 3 / (1 - p65) * (2 / 256),
                               delta=1e-22)
        self.assertAlmostEqual(public.rate(needles["\\\\host\\share\\"]), 256 ** -4 * (p66 ** 3 / (1 - p66)) ** 2,
                               delta=1e-20)
        self.assertAlmostEqual(public.rate(needles["/mnt/x/"]), 256 ** -6 * 52 / 256, delta=1e-24)
        for names in (NAMES, public.local_names(), ["/home/abcdef", "abcdef", "abcdefg", "ab-cd.ef", "a1b2c3d4e5"]):
            with self.subTest(names=len(names)):
                total = sum(public.rate(p) for _, p in public.raw_needles(names))
                self.assertLessEqual(total, public.RAW_BUDGET)
        # A name shorter than 6 is not looked for in raw bytes (it is in text and metadata).
        self.assertEqual(public.raw_needles(["abcde"]), public.raw_needles([]))

    def test_the_open_ended_rate_is_what_random_bytes_show(self):
        # A loose needle, so that 4 MB holds thousands of matches: one of 16 bytes, 3 or more of
        # 128 others, one of 16 more (three disjoint classes). Without the 1/(1 - p), p = 1/2, it
        # would predict half the matches.
        cls = lambda lo, hi: "".join(map(chr, range(lo, hi)))  # noqa: E731
        parts = [(cls(0, 16), 1), (cls(128, 256), 3), (cls(16, 32), 1)]
        data = random.Random(3).randbytes(4 << 20).decode("latin-1")
        n = len(public.re.findall("(?=" + public._regex(parts) + ")", data))
        want = public.rate(parts) * len(data)
        self.assertLess(abs(n / want - 1), 0.1, (n, want))

    def test_a_needle_set_over_the_budget_is_refused(self):
        # A home this short ($HOME=/ab, 3 characters) would match by chance about every 16 MB.
        with self.assertRaisesRegex(ValueError, "over 1e-12"):
            public.raw_needles(["/ab"])
        with mock.patch.object(public, "RAW_BUDGET", 1e-20), self.assertRaises(ValueError):
            public.raw_needles([])

    def test_random_bytes_are_clean(self):
        rnd = random.Random(11)
        self.assertEqual(self.scan(rnd.randbytes(4 << 20)), [])

    def scan(self, data: bytes) -> list[str]:
        with tempfile.TemporaryDirectory() as d:
            f = Path(d) / "x.bin"
            f.write_bytes(data)
            return public.file_hits(f, NAMES)

    def run_public(self, *args: str) -> subprocess.CompletedProcess:
        return subprocess.run([sys.executable, str(ROOT / "media/blender/public.py"), *args],
                              capture_output=True, text=True, timeout=60)

    def test_main_fails_on_a_file_with_one(self):
        with tempfile.TemporaryDirectory() as d:
            good, bad = Path(d) / "good.json", Path(d) / "stamps.json"
            good.write_text('{"crosswind/a.mp4": {"footer": "d338717"}}', encoding="utf-8")
            bad.write_text('{"/home/u/hs/media/blender/out/crosswind/a.mp4": {}}', encoding="utf-8")
            ok, no = self.run_public(str(good)), self.run_public(str(good), str(bad))
            self.assertEqual((ok.returncode, no.returncode), (0, 1), no.stderr)
            self.assertIn("stamps.json", no.stderr)
            self.assertEqual(self.run_public().returncode, 2)

    def test_walk_checks_the_deliverables_and_not_the_intermediates(self):
        with tempfile.TemporaryDirectory() as d:
            out = Path(d)
            (out / "check.json").write_text('{"ok": true}', encoding="utf-8")
            for name in ("flight/fsw.log", "frames/rendered_at.txt", "stills/render-stills.json", "scene.blend",
                         "scene.blend1"):
                (out / name).parent.mkdir(exist_ok=True)
                (out / name).write_text("/home/someone/hs/media/blender/out/x", encoding="utf-8")
            r = self.run_public("--walk", str(out))
            self.assertEqual(r.returncode, 0, r.stderr)
            self.assertIn("1 files", r.stderr)
            # A new output, named nowhere: found.
            (out / "notes").mkdir()
            (out / "notes/readme.txt").write_text("made in /home/someone/hs", encoding="utf-8")
            r = self.run_public("--walk", str(out))
            self.assertEqual(r.returncode, 1, r.stderr)
            self.assertIn("notes/readme.txt", r.stderr)
            (out / "notes/readme.txt").unlink()
            # Only the top-level intermediates are skipped, and scene.blend by its exact names.
            for name in ("x/frames/a.txt", "x/flight/a.json", "x/stills/a.txt", "scene.blend-notes.txt",
                         "x/scene.blend.txt", "scene.blend2"):
                with self.subTest(name=name):
                    (out / name).parent.mkdir(parents=True, exist_ok=True)
                    (out / name).write_text("made in /home/someone/hs", encoding="utf-8")
                    r = self.run_public("--walk", str(out))
                    self.assertEqual(r.returncode, 1, r.stderr)
                    self.assertIn(name, r.stderr)
                    (out / name).unlink()
        with tempfile.TemporaryDirectory() as d:
            self.assertEqual(self.run_public("--walk", d).returncode, 2)


def public_block(script: str) -> str:
    s = (ROOT / "media/blender" / script).read_text(encoding="utf-8")
    return s[s.index("# public-check:begin\n"):s.index("# public-check:end\n")]


@unittest.skipUnless(os.name == "posix" and BASH, "runs bash")
class PublicWiring(unittest.TestCase):
    """The two scripts' own lines, run as they are: a hit stops the script."""

    def setUp(self):
        self.t = Path(tempfile.mkdtemp(prefix="hs public "))
        self.addCleanup(shutil.rmtree, self.t)
        self.head = f'set -euo pipefail; py="{sys.executable}"; here="{ROOT}/media/blender"\n'

    def test_make_3d_walks_its_out(self):
        out = self.t / "out"
        (out / "frames").mkdir(parents=True)
        (out / "check.json").write_text('{"ok": true}', encoding="utf-8")
        (out / "frames/rendered_at.txt").write_text("/home/someone/x", encoding="utf-8")
        script = self.head + 'out="$1"\n' + public_block("make_3d.sh") + "echo reached\n"
        r = bash(script, str(out))
        self.assertEqual((r.returncode, r.stdout.strip()), (0, "reached"), r.stderr)
        (out / "story.json").write_text('{"log": "/home/someone/hs/story.log"}', encoding="utf-8")
        r = bash(script, str(out))
        self.assertEqual((r.returncode, r.stdout), (1, ""), r.stderr)
        self.assertIn("make_3d.sh: an output names this machine", r.stderr)
        self.assertIn("story.json", r.stderr)
        m3 = (ROOT / "media/blender/make_3d.sh").read_text(encoding="utf-8")
        self.assertLess(m3.index("# public-check:begin"), m3.index('step "done: $out"'))

    def test_overview_checks_every_file_it_copies_out(self):
        ov = (ROOT / "media/blender/overview_3d.sh").read_text(encoding="utf-8")
        results = next(line for line in ov.splitlines() if line.startswith("RESULTS=("))
        w = self.t / "w"
        w.mkdir()
        names = results[len("RESULTS=("):-1].split()
        self.assertEqual(len(names), 7)
        for n in names:
            (w / n).write_bytes(png() if n.endswith(".png") else b"clean\n")
        script = self.head + results + '\nw="$1"\n' + public_block("overview_3d.sh") + "echo reached\n"
        r = bash(script, str(w))
        self.assertEqual((r.returncode, r.stdout.strip()), (0, "reached"), r.stderr)
        self.assertIn("7 files", r.stderr)
        for n, data in (("storyboard.md", b"cut in /home/someone/hs\n"),
                        ("before-after.png", png(chunk(b"tEXt", b"File\0/home/someone/x.blend")))):
            with self.subTest(n=n):
                keep = (w / n).read_bytes()
                (w / n).write_bytes(data)
                r = bash(script, str(w))
                self.assertEqual((r.returncode, r.stdout), (1, ""), r.stderr)
                self.assertIn("overview_3d.sh: an output names this machine", r.stderr)
                self.assertIn(n, r.stderr)
                (w / n).write_bytes(keep)
        self.assertLess(ov.index("# public-check:begin"), ov.index('for f in "${RESULTS[@]}"; do cp'))


sys.path.insert(0, str(ROOT / "media"))
import ffpin  # noqa: E402  (imageio-ffmpeg only when called; a stand-in here)


class FfPin(unittest.TestCase):
    """ffpin.exe() gives the pinned build's path, and refuses another version or an override."""

    def fake(self, version: str):
        m = type(sys)("imageio_ffmpeg")
        m.get_ffmpeg_version = lambda: version
        m.get_ffmpeg_exe = lambda: "/pinned/ffmpeg"
        return mock.patch.dict(sys.modules, {"imageio_ffmpeg": m})

    def test_the_pinned_build_passes(self):
        with self.fake(ffpin.PINNED), mock.patch.dict(os.environ, {"IMAGEIO_FFMPEG_EXE": ""}):
            self.assertEqual(ffpin.exe(), "/pinned/ffmpeg")
            self.assertEqual(ffpin.version(), "4.2.2-static")

    def test_another_version_is_refused(self):
        for v in ("4.2.3-static", "6.1", "4.2.2", ""):
            with self.subTest(v=v), self.fake(v), mock.patch.dict(os.environ, {"IMAGEIO_FFMPEG_EXE": ""}):
                with self.assertRaisesRegex(ffpin.WrongFfmpeg, "not the pinned 4.2.2-static"):
                    ffpin.exe()

    def test_an_override_is_refused_even_with_the_pinned_version(self):
        with self.fake(ffpin.PINNED), mock.patch.dict(os.environ, {"IMAGEIO_FFMPEG_EXE": "/usr/bin/ffmpeg"}):
            with self.assertRaisesRegex(ffpin.WrongFfmpeg, "IMAGEIO_FFMPEG_EXE is set"):
                ffpin.exe()


@unittest.skipUnless(os.name == "posix" and BASH, "runs bash")
class FfPinWiring(unittest.TestCase):
    """make_3d.sh checks the ffmpeg pin before the render, not first in compose after it."""

    def test_checked_before_the_render(self):
        m3 = (ROOT / "media/blender/make_3d.sh").read_text(encoding="utf-8")
        block = m3[m3.index("# ffpin-check:begin\n"):m3.index("# ffpin-check:end\n")]
        self.assertLess(m3.index("# ffpin-check:end"), m3.index('step "clip frames'))
        head = f'set -euo pipefail; py="{sys.executable}"; here="{ROOT}/media/blender"\n'
        r = bash(head + block + "echo reached\n", env={"IMAGEIO_FFMPEG_EXE": "/usr/bin/true"})
        self.assertEqual((r.returncode, r.stdout), (1, ""), r.stderr)
        self.assertIn("IMAGEIO_FFMPEG_EXE is set", r.stderr)
        self.assertIn("make_3d.sh: not the pinned ffmpeg", r.stderr)



class OverviewWording(unittest.TestCase):
    """overview_3d.sh names its old side as the --published overview, by its hash, never as "the
    published" one: after the site change, the file passed is no longer what the site shows."""

    def test_the_sheet_and_the_usage(self):
        ov = (ROOT / "media/blender/overview_3d.sh").read_text(encoding="utf-8")
        self.assertIn("the --published overview, sha256 ${pub_sha:0:12}, the new cut", ov)
        self.assertIn("--published <the overview to compare with> is required", ov)
        self.assertNotIn("the published overview", ov)
        self.assertNotIn("the published hoverslam-overview.mp4", ov)


if __name__ == "__main__":
    unittest.main()
