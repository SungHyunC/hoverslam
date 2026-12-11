"""frameio.py: a picture cut short by a killed render is never kept. Standard library only:
python3 -m unittest discover -s media/blender -p 'test_*.py'"""

from __future__ import annotations

import fnmatch
import struct
import sys
import tempfile
import unittest
import zlib
from pathlib import Path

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


if __name__ == "__main__":
    unittest.main()
