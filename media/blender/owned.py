#!/usr/bin/env python3
"""The pipeline removes a folder only when it can show the folder is its own. Standard library only.

- A picture set (make_3d.sh's <out>/frames and <out>/stills): every entry must be a file render.py
  or stamp.py writes there (PICTURE_FILES); anything else, a sub-folder included, stops the run and
  nothing is deleted.
- A copy of a flight (<out>/flight): make_3d.sh writes MARK into it when it copies the run there;
  a folder without that mark is not removed.

  owned.py --remove-copy DIR    remove DIR if it is absent or carries MARK; exit 1 otherwise
  owned.py --mark-copy DIR      write MARK into DIR (made empty, before the copy)
"""

from __future__ import annotations

import re
import shutil
import sys
from pathlib import Path

# render.py's clip frames (f00001.png) and its log (render-clip.json, render-stills.json), its
# stills (still-<name>.png), and stamp.py's record of the commit (rendered_at.txt).
# A picture, or what is left of one a render was killed writing (<name>.part, frameio.py), and
# render.py's and stamp.py's records.
PICTURE_FILES = re.compile(r"(f\d{5}|still-[a-z0-9-]+)\.png(\.part)?|render-(clip|stills)\.json|rendered_at\.txt")
PNG = bytes([0x89]) + b"PNG" + bytes([0x0D, 0x0A, 0x1A, 0x0A])  # every PNG's first eight bytes
MARK = ".make_3d-flight-copy"


class Foreign(RuntimeError):
    """A folder the pipeline would remove holds something it did not write."""


def check_pictures(d: Path) -> None:
    """Foreign, naming the first entry, unless every entry of d is a file the pipeline writes."""
    d = Path(d)
    if d.is_symlink():
        raise Foreign(f"{d} is a link; nothing was removed (the pipeline clears only a folder of its own)")
    if not d.exists():
        return
    if not d.is_dir():
        raise Foreign(f"{d} is not a folder")
    for e in sorted(d.iterdir()):
        if e.is_symlink() or not e.is_file() or not PICTURE_FILES.fullmatch(e.name) or not _content_fits(e):
            raise Foreign(f"{d} holds {e.name}, which the pipeline does not write there; "
                          "nothing was removed (choose another --out, or move it)")


def _content_fits(f: Path) -> bool:
    """A .png the pipeline wrote is a PNG: a file named like a frame that is not one is not ours. A
    .part is whatever a killed render left (frameio.py), and is removed on the rerun."""
    if f.suffix != ".png":
        return True
    with open(f, "rb") as h:
        return h.read(len(PNG)) == PNG


def clear_pictures(d: Path) -> None:
    """Removes a picture set's files, after check_pictures; the folder stays."""
    d = Path(d)
    check_pictures(d)
    if d.exists():
        for e in d.iterdir():
            e.unlink()


def remove_copy(d: Path) -> None:
    """Removes a flight copy that carries MARK; Foreign if d exists without it."""
    d = Path(d)
    if not d.exists() and not d.is_symlink():
        return
    if d.is_symlink() or not d.is_dir() or not (d / MARK).is_file():
        raise Foreign(f"{d} exists and is not a flight copy make_3d.sh made (no {MARK}); "
                      "nothing was removed (choose another --out, or move it)")
    shutil.rmtree(d)


def mark_copy(d: Path) -> None:
    (Path(d) / MARK).write_text("copied here by media/blender/make_3d.sh; it removes this folder on its next run\n",
                                encoding="utf-8")


def main(argv: list[str]) -> int:
    ops = {"--remove-copy": remove_copy, "--mark-copy": mark_copy}
    if len(argv) != 2 or argv[0] not in ops:
        print("usage: owned.py --remove-copy DIR | --mark-copy DIR", file=sys.stderr)
        return 2
    try:
        ops[argv[0]](Path(argv[1]))
    except Foreign as e:
        print(f"owned.py: {e}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
