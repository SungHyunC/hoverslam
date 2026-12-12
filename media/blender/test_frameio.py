"""frameio.py: a picture cut short by a killed render is never kept. Standard library only:
python3 -m unittest discover -s media/blender -p 'test_*.py'"""

from __future__ import annotations

import fnmatch
import importlib.util
import struct
import sys
import tempfile
import unittest
import zlib
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parent))
import frameio  # noqa: E402
import owned  # noqa: E402


def chunk(kind: bytes, body: bytes) -> bytes:
    return struct.pack(">I", len(body)) + kind + body + struct.pack(">I", zlib.crc32(kind + body))


def png(seed: int = 0) -> bytes:
    """A whole 64x64 RGB PNG, rows of noise from seed so the file is a few KB."""
    raw = b"".join(b"\0" + bytes((x * 7 + y * 13 + seed) % 256 for x in range(64 * 3)) for y in range(64))
    return (frameio.PNG_SIGNATURE + chunk(b"IHDR", struct.pack(">IIBBBBB", 64, 64, 8, 2, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(raw)) + chunk(b"IEND", b""))


class FrameIO(unittest.TestCase):
    def setUp(self):
        self._d = tempfile.TemporaryDirectory()
        self.addCleanup(self._d.cleanup)
        self.d = Path(self._d.name)

    def names(self, n: int) -> list[str]:
        return [f"f{i:05d}.png" for i in range(n)]

    def test_a_truncated_frame_at_its_final_name_is_rendered_again(self):
        for i, n in enumerate(self.names(4)):
            (self.d / n).write_bytes(png(i))
        whole = (self.d / "f00002.png").read_bytes()
        (self.d / "f00002.png").write_bytes(whole[:len(whole) // 2])  # a write cut short
        (self.d / "f00003.png").write_bytes(whole[:-1])                # one byte short of IEND's CRC
        todo = frameio.resume(self.d, self.names(5))
        self.assertEqual(todo, ["f00002.png", "f00003.png", "f00004.png"])
        self.assertFalse((self.d / "f00002.png").exists())
        self.assertFalse((self.d / "f00003.png").exists())
        self.assertEqual(sorted(p.name for p in self.d.iterdir()), ["f00000.png", "f00001.png"])

    def test_a_leftover_part_is_ignored_and_removed(self):
        (self.d / "f00000.png").write_bytes(png())
        (self.d / "f00001.png.part").write_bytes(png(1)[:100])
        (self.d / "f00002.png.part").write_bytes(png(2))  # whole, but never committed: rendered again
        # No frame glob or count sees it.
        self.assertEqual(fnmatch.filter([p.name for p in self.d.iterdir()], "f*.png"), ["f00000.png"])
        self.assertEqual(frameio.resume(self.d, self.names(3)), ["f00001.png", "f00002.png"])
        self.assertEqual([p.name for p in self.d.iterdir()], ["f00000.png"])

    def test_commit_renames_only_a_whole_picture(self):
        target = self.d / "still-in-flight.png"
        frameio.part(target).write_bytes(png())
        frameio.commit(target)
        self.assertEqual((target.read_bytes(), frameio.part(target).exists()), (png(), False))
        frameio.part(target).write_bytes(png(3)[:-12])  # no IEND
        with self.assertRaises(SystemExit):
            frameio.commit(target)
        self.assertEqual(target.read_bytes(), png())  # the old one is untouched

    def test_not_a_png_is_not_complete(self):
        f = self.d / "f00000.png"
        f.write_bytes(b"x" * 100 + frameio.PNG_END)
        self.assertFalse(frameio.complete_png(f))
        self.assertFalse(frameio.complete_png(self.d / "missing.png"))

    def test_a_picture_folder_with_parts_is_still_the_pipelines(self):
        (self.d / "f00000.png").write_bytes(png())
        (self.d / "f00001.png.part").write_bytes(b"cut")
        (self.d / "still-in-flight.png.part").write_bytes(b"")
        owned.check_pictures(self.d)  # no Foreign
        (self.d / "notes.part").write_bytes(b"x")
        with self.assertRaises(owned.Foreign):
            owned.check_pictures(self.d)



class RenderTo(unittest.TestCase):
    """render.py's render_to without Blender: stand-in bpy, mathutils and scene modules. Blender
    is told to write the .part name exactly, with every metadata stamp off, and the picture
    appears under its own name only once complete."""

    def setUp(self):
        self._d = tempfile.TemporaryDirectory()
        self.addCleanup(self._d.cleanup)
        self.d = Path(self._d.name)
        stub = lambda name: type(sys)(name)  # noqa: E731
        self.render = type("RenderSettings", (), {})()
        for k in ("use_stamp", "use_stamp_date", "use_stamp_time", "use_stamp_render_time", "use_stamp_frame",
                  "use_stamp_camera", "use_stamp_scene", "use_stamp_filename", "use_stamp_hostname",
                  "use_stamp_note", "use_stamp_labels", "use_file_extension"):
            setattr(self.render, k, True)
        self.render.stamp_note_text = "a note"  # not a switch: left as it is
        self.render.filepath = ""
        self.seen = []
        bpy = stub("bpy")
        bpy.context = type("Context", (), {"scene": type("Scene", (), {"render": self.render})()})()
        bpy.ops = type("Ops", (), {})()
        bpy.ops.render = type("RenderOps", (), {"render": staticmethod(self.fake_render)})()
        mathutils = stub("mathutils")
        mathutils.Vector = tuple
        mods = {"bpy": bpy, "mathutils": mathutils, "scene": stub("scene")}
        patcher = mock.patch.dict(sys.modules, mods)
        patcher.start()
        self.addCleanup(patcher.stop)
        # By its path: media/render.py (the 2D renders) is also "render" on the tests' path.
        spec = importlib.util.spec_from_file_location("blender_render", Path(__file__).resolve().parent / "render.py")
        self.mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(self.mod)
        self.write = png()

    def fake_render(self, write_still=False):
        r = self.render
        stamps = {k: getattr(r, k) for k in dir(r) if k.startswith("use_stamp")}
        self.seen.append((r.filepath, r.use_file_extension, stamps))
        if write_still:  # Blender writes exactly filepath when use_file_extension is off
            Path(r.filepath + (".png" if r.use_file_extension else "")).write_bytes(self.write)

    def test_rendered_to_the_part_name_with_no_metadata_then_renamed(self):
        out = self.d / "f00001.png"
        self.mod.render_to(out)
        (path, ext, stamps), = self.seen
        self.assertEqual(path, str(self.d / "f00001.png.part"))
        self.assertFalse(ext)
        self.assertEqual(stamps, {k: False for k in stamps})  # every stamp off, use_stamp too
        self.assertEqual(self.render.stamp_note_text, "a note")
        self.assertEqual(out.read_bytes(), self.write)
        self.assertFalse(frameio.part(out).exists())

    def test_a_render_cut_short_leaves_only_a_part(self):
        out = self.d / "f00002.png"
        self.write = png()[:-12]  # no IEND: the write was cut off
        with self.assertRaises(SystemExit):
            self.mod.render_to(out)
        self.assertFalse(out.exists())
        self.assertTrue(frameio.part(out).exists())
        self.assertEqual(frameio.resume(self.d, [out.name]), [out.name])  # the rerun renders it again
        self.assertFalse(frameio.part(out).exists())


if __name__ == "__main__":
    unittest.main()
