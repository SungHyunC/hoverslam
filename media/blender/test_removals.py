"""Every removal in make_3d.sh, overview_3d.sh and the Python they run is listed here with what
bounds it, and nothing under a user's --out is removed recursively except through owned.py.
Standard library only: python3 -m unittest discover -s media/blender -p 'test_*.py'

A new removal (rm, mv, find -delete, rmtree, unlink, os.remove, a rename) fails test_every_removal_is_listed
until it is added to REMOVALS with its bound, so the table in media/blender/README.md stays the whole
list."""

from __future__ import annotations

import re
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SHELL = ["media/blender/make_3d.sh", "media/blender/overview_3d.sh", "media/env.sh", "scripts/env.sh"]
# The Python the two scripts run: everything in media/blender but the tests, media/video.py and
# media/fly.py, and the runners make_3d.sh calls with the modules they import.
PYTHON = sorted({p.relative_to(ROOT).as_posix() for p in (ROOT / "media/blender").glob("*.py")
                 if not p.name.startswith("test_")}
                | {"media/video.py", "media/fly.py", "tools/sil/hs_sil.py", "tools/sil/sil_fdir.py",
                   "tools/sil/sil_triplex.py", "tools/sil/fdir_classes.py"})

SH_REMOVAL = re.compile(r"(^|[\s;&|(])(rm|rmdir|mv|unlink|shred|truncate)\s|\s-delete\b")
PY_REMOVAL = re.compile(r"rmtree\(|\.unlink\(|os\.remove\(|os\.unlink\(|\.rmdir\(|shutil\.move\(|os\.replace\("
                        r"|os\.rename\(|\.rename\(|\.replace\(\s*[A-Za-z_][\w.]*\s*\)")

# (file, the line, stripped) -> what bounds it. The README's removal table is this.
CACHE = "$work: $MEDIA_CACHE/work/3d-<flight>, the cache's, this script's own; --out may not be inside it"
REMOVALS = {
    ("media/blender/make_3d.sh", 'rm -rf "$work/plain" "$work/export" "$work/media"'): CACHE,
    ("media/blender/make_3d.sh",
     'rm -f "$out/flight"/*.hssens "$out/flight/sim"/*.hssens "$out/flight"/*.hsnav  # the binary sensor logs: '
     'not drawn'):
        "files of the flight copy make_3d.sh has just made (owned.py --remove-copy, then cp, then --mark-copy)",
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

    def test_out_may_not_be_inside_the_work_folders(self):
        for f, case in (("media/blender/make_3d.sh", 'case "$out/" in "$MEDIA_CACHE/work/"*)'),
                        ("media/blender/overview_3d.sh", 'case "$out/" in "$w"/*)')):
            self.assertIn(case, (ROOT / f).read_text(encoding="utf-8"), f)


if __name__ == "__main__":
    unittest.main()
