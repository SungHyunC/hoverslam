#!/usr/bin/env python3
"""The output set is published, so no file of it may name this machine: no absolute path, no home
directory, no user name, no host name.

  public.py FILE...         exit 1, listing each hit, if any file holds one
  public.py --walk DIR      the same over DIR's deliverables: every file under DIR except the
                            intermediates (flight/, frames/, stills/ and scene.blend*)

make_3d.sh walks its --out; overview_3d.sh checks each file it is about to copy out (its RESULTS).

What counts as local, matched without regard to case:
- a path under a machine root (/home/, /mnt/, /tmp/, /Users/, /root/, /var/, /run/, /private/,
  /Volumes/, /opt/, /srv/, /__w/, /github/workspace/), wherever it starts: after a space, a word
  (log:/home/...) or file://. Only a URL's own path (https://host/home/...) is not one;
- a Windows drive path (C:\\ or C:/), a UNC path (\\\\server\\share, \\\\wsl.localhost, \\\\wsl$) and
  a path from ~/;
- the values of $HOME, $USER, $LOGNAME, the login name, and the host name, full and short.
The text is also read URL-decoded (%2Fhome%2F..., C%3A%5CUsers...). ALLOWED holds the public
identifiers that may appear anyway; it is masked before matching.

Binaries are read by kind: a PNG's text chunks (tEXt, zTXt, iTXt), a JPEG's APPn and COM segments
and an MP4's tags (moov/udta) are text, and get every check above. Then the raw bytes of every file,
read as ASCII and as UTF-16 (LE and BE) at both alignments, get the checks whose needles are long enough not to
turn up by chance in compressed data: the roots, the UNC forms and the names of 5 or more characters
(the drive and ~/ forms are 3 and 2 bytes, which do).
Standard library only."""

from __future__ import annotations

import getpass
import os
import re
import socket
import struct
import sys
import zlib
from pathlib import Path
from urllib.parse import unquote

# Public identifiers that the set may name: the repository (the closing caption shows it).
ALLOWED = ("github.com/SungHyunC/hoverslam",)

ROOTS = r"(?:home|mnt|tmp|users|root|var|run|private|volumes|opt|srv|__w|github/workspace)"
STRONG = (
    r"/" + ROOTS + r"/"                              # a machine root, after anything
    r"|\\\\(?:wsl\$|[A-Za-z0-9_.-]{3,}\\)"           # \\server\share, \\wsl$\..., \\wsl.localhost\...
)
WEAK = (
    r"|(?<![A-Za-z])[A-Za-z]:[\\/]"                  # C:\ or C:/, not https://
    r"|(?<![\w.])~/"                                  # ~/...
)
# A URL other than file:// up to its path: what follows its host is the URL's, not this machine's.
URL = re.compile(r"\b(?!file:)[a-z][a-z0-9+.-]*://[^\s\"'<>()\\]*", re.I)
INTERMEDIATE_DIRS = {"flight", "frames", "stills"}


def local_names() -> list[str]:
    """This machine's names: home, user, login, host (full and short)."""
    names = [os.environ.get(k, "") for k in ("HOME", "USER", "LOGNAME", "USERNAME")]
    try:
        names.append(getpass.getuser())
    except Exception:  # noqa: BLE001 - no login name is not an error here
        pass
    host = socket.gethostname()
    names += [host, host.split(".")[0]]
    return sorted({n for n in names if len(n) > 2 and n != "/"}, key=len, reverse=True)


def needles(names: list[str], strong_only: bool = False) -> re.Pattern:
    alts = [STRONG + ("" if strong_only else WEAK)]
    for n in names:
        if strong_only:
            # Raw bytes: the bytes next to a name are anything, so no word edges; a name of 5 or
            # more characters is long enough not to turn up by chance.
            if len(n) >= 5:
                alts.append(re.escape(n))
        elif "/" in n or "\\" in n:
            alts.append(re.escape(n))
        else:
            alts.append(r"(?<![A-Za-z0-9])" + re.escape(n) + r"(?![A-Za-z0-9])")
    return re.compile("|".join(alts), re.I)


def _mask(text: str, pattern: re.Pattern) -> str:
    return pattern.sub(lambda m: " " * len(m.group()), text)


ALLOWED_RE = re.compile("|".join(map(re.escape, ALLOWED)), re.I)


def hits(text: str, names: list[str] | None = None, strong_only: bool = False) -> list[str]:
    """Each local thing in text, with a little context. names: local_names() unless given."""
    pat = needles(local_names() if names is None else names, strong_only)
    views = [text]
    if "%" in text:
        views.append(unquote(unquote(text)))
    out: list[str] = []
    for v in views:
        v = _mask(_mask(v, ALLOWED_RE), URL)
        for m in pat.finditer(v):
            ctx = v[max(0, m.start() - 20):m.start() + 40].replace("\n", " ")
            if ctx not in out:
                out.append(ctx)
    return out


def png_text(data: bytes) -> str:
    """A PNG's text chunks (tEXt, zTXt, iTXt), decompressed."""
    out, i = [], 8
    while i + 8 <= len(data):
        n, kind = struct.unpack(">I4s", data[i:i + 8])
        body = data[i + 8:i + 8 + n]
        if kind == b"tEXt":
            out.append(body.decode("latin-1"))
        elif kind == b"zTXt":
            key, _, rest = body.partition(b"\0")
            out.append(key.decode("latin-1") + "=" + zlib.decompress(rest[1:]).decode("latin-1"))
        elif kind == b"iTXt":
            key, _, rest = body.partition(b"\0")
            compressed, rest = rest[0], rest[2:]
            _lang, _, rest = rest.partition(b"\0")
            _tkey, _, txt = rest.partition(b"\0")
            out.append(key.decode("latin-1") + "=" + (zlib.decompress(txt) if compressed else txt)
                       .decode("utf-8", "replace"))
        i += 12 + n
    return "\n".join(out)


def jpeg_text(data: bytes) -> str:
    """A JPEG's APPn and COM segments, up to the scan."""
    out, i = [], 2
    while i + 4 <= len(data) and data[i] == 0xFF:
        marker = data[i + 1]
        if marker == 0xDA:  # start of scan: no more segments
            break
        n = struct.unpack(">H", data[i + 2:i + 4])[0]
        if 0xE0 <= marker <= 0xEF or marker == 0xFE:
            out.append(data[i + 4:i + 2 + n].decode("latin-1"))
        i += 2 + n
    return "\n".join(out)


def mp4_text(data: bytes) -> str:
    """An MP4's tags: every moov/udta box, whole."""
    out = []

    def boxes(lo: int, hi: int, path: tuple[str, ...]):
        i = lo
        while i + 8 <= hi:
            n, kind = struct.unpack(">I4s", data[i:i + 8])
            head = 8
            if n == 1:
                n, head = struct.unpack(">Q", data[i + 8:i + 16])[0], 16
            elif n == 0:
                n = hi - i
            if n < head:
                return
            name = kind.decode("latin-1")
            if path == ("moov",) and name == "udta":
                out.append(data[i + head:i + n].decode("latin-1"))
            elif name == "moov":
                boxes(i + head, i + n, path + (name,))
            i += n

    boxes(0, len(data), ())
    return "\n".join(out)


def raw_views(data: bytes) -> list[str]:
    return [data.decode("latin-1")] + [data[at:].decode(enc, "replace") for enc in ("utf-16-le", "utf-16-be")
                                        for at in (0, 1)]


def file_hits(f: Path, names: list[str]) -> list[str]:
    data = f.read_bytes()
    found: list[str] = []
    if data.startswith(b"\x89PNG\r\n\x1a\n"):
        found += hits(png_text(data), names)
    elif data.startswith(b"\xff\xd8"):
        found += hits(jpeg_text(data), names)
    elif data[4:8] == b"ftyp":
        found += hits(mp4_text(data), names)
    else:
        try:
            found += hits(data.decode("utf-8"), names)
        except UnicodeDecodeError:
            pass
    for v in raw_views(data):
        found += [h for h in hits(v, names, strong_only=True) if h not in found]
    return found


def deliverables(root: Path) -> list[Path]:
    """Every file under root but the intermediates: flight/, frames/, stills/, scene.blend*."""
    out = []
    for dirpath, dirs, files in os.walk(root):
        if Path(dirpath) == root:
            dirs[:] = [d for d in dirs if d not in INTERMEDIATE_DIRS]
        out += [Path(dirpath) / f for f in files if not f.startswith("scene.blend")]
    return sorted(out)


def main(argv: list[str]) -> int:
    if argv[:1] == ["--walk"] and len(argv) == 2:
        root = Path(argv[1])
        files = deliverables(root)
        if not files:
            print(f"public.py: nothing to check in {root.name}/", file=sys.stderr)
            return 2
    elif argv and not argv[0].startswith("-"):
        root, files = None, [Path(a) for a in argv]
    else:
        print("usage: public.py FILE... | public.py --walk DIR", file=sys.stderr)
        return 2
    names = local_names()
    bad = 0
    for f in files:
        label = f.relative_to(root).as_posix() if root else f.name
        for h in file_hits(f, names):
            print(f"public.py: {label}: a local path or name: ...{h}...", file=sys.stderr)
            bad += 1
    if bad:
        print(f"public.py: {bad} local paths or names in the output set; it would publish them", file=sys.stderr)
        return 1
    print(f"public.py: {len(files)} files, no local path or name", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
