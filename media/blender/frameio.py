"""Writing rendered pictures so that a killed render never leaves a partial one where a kept one
would be: render.py renders each picture to <name>.part and renames it to <name> only once it is a
complete PNG, and on a rerun keeps a picture only if it is complete (resume). Standard library
only, so the tests run without Blender.

A .part name matches no frame glob (f*.png) and no picture count: Blender is told to write the
exact path given (render.use_file_extension off), so it never appends .png to it."""

from __future__ import annotations

import os
from pathlib import Path

PART = ".part"
PNG_SIGNATURE = bytes([0x89]) + b"PNG" + bytes([0x0D, 0x0A, 0x1A, 0x0A])
# The IEND chunk every complete PNG ends with: length 0, type IEND, its CRC.
PNG_END = bytes(4) + b"IEND" + bytes([0xAE, 0x42, 0x60, 0x82])


def part(path: Path) -> Path:
    return path.with_name(path.name + PART)


def complete_png(path: Path) -> bool:
    """True if path is a PNG from its signature to its IEND chunk (a cut-off write has no end)."""
    try:
        size = path.stat().st_size
        if size < len(PNG_SIGNATURE) + len(PNG_END):
            return False
        with open(path, "rb") as f:
            head = f.read(len(PNG_SIGNATURE))
            f.seek(size - len(PNG_END))
            tail = f.read()
    except OSError:
        return False
    return head == PNG_SIGNATURE and tail == PNG_END


def resume(folder: Path, names: list[str]) -> list[str]:
    """The names still to render in folder: every leftover <name>.part is removed, and a picture is
    kept only if it is complete; an incomplete one is removed and rendered again."""
    for p in folder.glob("*" + PART):
        if p.is_file() and not p.is_symlink():
            p.unlink()
    todo = []
    for n in names:
        f = folder / n
        if complete_png(f):
            continue
        if f.is_file() and not f.is_symlink():
            f.unlink()
        todo.append(n)
    return todo


def commit(path: Path) -> None:
    """Rename path's .part to path once it is a complete PNG; SystemExit otherwise."""
    tmp = part(path)
    if not complete_png(tmp):
        raise SystemExit(f"frameio: {tmp} is not a complete PNG after rendering")
    os.replace(tmp, path)
