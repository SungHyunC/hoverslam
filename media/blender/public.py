#!/usr/bin/env python3
"""The output set is published, so no file of it may name this machine: no absolute path, no home
directory, no user name, no host name.

  public.py FILE...         exit 1, listing each hit, if any file holds one
  public.py --walk DIR      the same over DIR's deliverables: every file under DIR except the
                            intermediates (DIR's own flight/, frames/ and stills/, and files named
                            exactly scene.blend or scene.blend1)
  public.py --rates         the raw-byte needles and each one's chance rate per byte

make_3d.sh walks its --out; overview_3d.sh checks each file it is about to copy out (its RESULTS).

In text, matched without regard to case:
- a path under a machine root (/home/, /mnt/, /tmp/, /Users/, /root/, /var/, /run/, /private/,
  /Volumes/, /opt/, /srv/, /__w/, /github/workspace/), wherever it starts: after a space, a word
  (log:/home/...), file://, vscode://, sftp://. Only a web address's own path
  (http(s)://host/home/...) is not one: WEB is masked for this check, and only for it;
- a Windows drive path (C:\\, C:/, C://; a drive letter is not a scheme), a UNC path
  (\\\\server\\share, \\\\wsl.localhost, \\\\wsl$) and a path from ~/;
- the values of $HOME, $USER, $LOGNAME, the login name, and the host name, full and short: checked
  everywhere, web addresses included (http://host:5173/, https://example.org/~user/).
The text is also read URL-decoded (%2Fhome%2F..., C%3A%5CUsers...). ALLOWED holds the public
identifiers that may appear anyway; it is masked before every check.

Binaries are read by kind: a PNG's text chunks (tEXt, zTXt, iTXt), a JPEG's APPn and COM segments
and an MP4's tags (moov/udta) are text, and get every check above. Then the raw bytes of every file,
read as ASCII and as UTF-16 (LE and BE) at both alignments, get RAW: needles long enough that
compressed data does not hold them by chance. Each needle's chance rate per byte offset is computed
from its parts (a class of k bytes, exactly once: k/256; at least n times: (k/256)^n / (1 - k/256),
the sum over every longer run too), and their sum is kept at or below RAW_BUDGET (1e-12): a set of
50 MB, read five ways, then fails by chance with odds of about 2.5e-4.
The raw needles:
- a root as written in paths (/home/, /Home/, ...: lower case or capitalised, not any case) followed
  by a path: a name of 3 or more characters and a separator (/home/someone/...);
- a UNC path with its share: \\\\, a host of 3 or more characters, \\, a share of 3 or more, \\
  (\\\\wsl.localhost\\Ubuntu\\..., \\\\wsl$\\Ubuntu\\..., \\\\server\\share\\...);
- a Windows user folder, whatever the name: a drive letter, :\\Users\\, a name of 3 or more
  characters and \\ (C:\\Users\\someone\\...); and a WSL drive mount: /mnt/, a drive letter and /
  (/mnt/c/...);
- each name: a path-like one ($HOME) exactly; 7 or more characters in any case; 6 exactly, in lower
  and in upper case; a shorter name is not looked for in raw bytes (only in text and metadata).
Standard library only."""

from __future__ import annotations

import functools
import getpass
import os
import re
import socket
import string
import struct
import sys
import zlib
from pathlib import Path
from urllib.parse import unquote

# Public identifiers that the set may name: the repository (the closing caption shows it).
ALLOWED = ("github.com/SungHyunC/hoverslam",)

ROOT_WORDS = ("home", "mnt", "tmp", "users", "root", "var", "run", "private", "volumes", "opt", "srv", "__w",
              "github/workspace")
PATHS = (
    r"/(?:" + "|".join(map(re.escape, ROOT_WORDS)) + r")/"   # a machine root, after anything
    r"|\\\\(?:wsl\$|[A-Za-z0-9_.-]{3,}\\)"                  # \\server\share, \\wsl$\..., \\wsl.localhost\...
    r"|(?<![A-Za-z])[A-Za-z]:[\\/]"                         # C:\ or C:/ (C:// too), not https://
    r"|(?<![\w.])~/"                                         # ~/...
)
PATHS_RE = re.compile(PATHS, re.I)
# Web addresses up to the end of their path: what follows the host is the site's, not this machine's.
# Masked for the path check only (names are looked for everywhere). Other schemes are not masked:
# file://, vscode://file/..., sftp://box/home/... name this machine's or a local share's paths.
WEB = re.compile(r"\bhttps?://[^\s\"'<>()\\]*", re.I)
ALLOWED_RE = re.compile("|".join(map(re.escape, ALLOWED)), re.I)
INTERMEDIATE_DIRS = {"flight", "frames", "stills"}
INTERMEDIATE_FILES = {"scene.blend", "scene.blend1"}  # build.py's scene and Blender's backup of it

RAW_BUDGET = 1e-12
PATH_CHARS = string.ascii_letters + string.digits + "._-"
UNC_CHARS = PATH_CHARS + "$"
DRIVES = string.ascii_letters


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


def names_re(names: list[str]) -> re.Pattern | None:
    """The names in text: any case, a path-like one anywhere, a word between word edges."""
    alts = [re.escape(n) if ("/" in n or "\\" in n) else r"(?<![A-Za-z0-9])" + re.escape(n) + r"(?![A-Za-z0-9])"
            for n in names]
    return re.compile("|".join(alts), re.I) if alts else None


# A raw needle is a list of parts: (bytes it may be, how many: exactly 1, or at least n if n > 1).
# Its regex and its chance rate per byte offset both come from the parts, so the rate is the regex's.
Part = tuple[str, int]


def _lit(s: str, fold: bool = False) -> list[Part]:
    return [((c.lower() + c.upper()) if fold and c.isalpha() else c, 1) for c in s]


def _regex(parts: list[Part]) -> str:
    out = []
    for chars, n in parts:
        one = re.escape(chars) if len(chars) == 1 else "[" + "".join(re.escape(c) for c in chars) + "]"
        out.append(one if n == 1 and len(chars) == 1 else one + "{%d,}" % n if n > 1 else one)
    return "".join(out)


def rate(parts: list[Part]) -> float:
    """The chance that uniform random bytes at one offset match. A part of k bytes once: k/256. A
    part of k bytes at least n times matches a run of any length m >= n with what follows it, so
    it counts the sum over m of (k/256)^m: (k/256)^n / (1 - k/256)."""
    r = 1.0
    for chars, n in parts:
        p = len(set(chars)) / 256
        r *= p ** n / (1 - p) if n > 1 else p
    return r


def raw_needles(names: list[str]) -> list[tuple[str, list[Part]]]:
    """(label, parts) of each needle the raw bytes are searched for."""
    out: list[tuple[str, list[Part]]] = []
    for w in ROOT_WORDS:
        for form in dict.fromkeys((w, w.capitalize())):
            out.append((f"/{form}/ + path", _lit(f"/{form}/") + [(PATH_CHARS, 3), ("/\\", 1)]))
    out.append(("\\\\host\\share\\", _lit("\\\\") + [(UNC_CHARS, 3)] + _lit("\\") + [(UNC_CHARS, 3)] + _lit("\\")))
    out.append(("X:\\Users\\ + name\\", [(DRIVES, 1)] + _lit(":\\Users\\") + [(PATH_CHARS, 3)] + _lit("\\")))
    out.append(("/mnt/x/", _lit("/mnt/") + [(DRIVES, 1)] + _lit("/")))
    for n in names:
        if "/" in n or "\\" in n:
            out.append((f"name ({len(n)} characters, exact)", _lit(n)))
        elif len(n) >= 7:
            out.append((f"name ({len(n)} characters, any case)", _lit(n, fold=True)))
        elif len(n) == 6:
            for form in dict.fromkeys((n.lower(), n.upper())):
                out.append((f"name (6 characters, {'lower' if form == n.lower() else 'upper'} case)", _lit(form)))
    total = sum(rate(p) for _, p in out)
    if total > RAW_BUDGET:
        raise ValueError(f"public.py: the raw needles' chance rate {total:.2e} per byte is over {RAW_BUDGET:.0e}")
    return out


@functools.lru_cache(maxsize=8)
def _raw_re(names: tuple[str, ...]) -> re.Pattern:
    return re.compile("|".join(_regex(p) for _, p in raw_needles(list(names))))


def raw_re(names: list[str]) -> re.Pattern:
    return _raw_re(tuple(names))


def _mask(text: str, pattern: re.Pattern) -> str:
    return pattern.sub(lambda m: " " * len(m.group()), text)


def hits(text: str, names: list[str] | None = None, raw: bool = False) -> list[str]:
    """Each local thing in text, with a little context. names: local_names() unless given. raw:
    the text is a binary's bytes, searched for RAW's needles only."""
    names = local_names() if names is None else names
    views = [text]
    if not raw and "%" in text:
        views.append(unquote(unquote(text)))
    out: list[str] = []

    def add(v: str, ms) -> None:
        for m in ms:
            ctx = v[max(0, m.start() - 20):m.start() + 40].replace("\n", " ")
            if ctx not in out:
                out.append(ctx)

    for v in views:
        v = _mask(v, ALLOWED_RE)
        if raw:
            add(v, raw_re(names).finditer(v))
            continue
        n_re = names_re(names)
        if n_re:
            add(v, n_re.finditer(v))
        add(v, PATHS_RE.finditer(_mask(v, WEB)))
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
        found += [h for h in hits(v, names, raw=True) if h not in found]
    return found


def deliverables(root: Path) -> list[Path]:
    """Every file under root but the intermediates: root's own flight/, frames/ and stills/ (not
    a folder of that name deeper down), and the files named exactly scene.blend or scene.blend1."""
    out = []
    for dirpath, dirs, files in os.walk(root):
        if Path(dirpath) == root:
            dirs[:] = [d for d in dirs if d not in INTERMEDIATE_DIRS]
        out += [Path(dirpath) / f for f in files if f not in INTERMEDIATE_FILES]
    return sorted(out)


def main(argv: list[str]) -> int:
    if argv == ["--rates"]:
        needles = raw_needles(local_names())
        for label, parts in needles:
            print(f"{rate(parts):.2e}  {label}")
        print(f"{sum(rate(p) for _, p in needles):.2e}  total per byte offset (budget {RAW_BUDGET:.0e})")
        return 0
    if argv[:1] == ["--walk"] and len(argv) == 2:
        root = Path(argv[1])
        files = deliverables(root)
        if not files:
            print(f"public.py: nothing to check in {root.name}/", file=sys.stderr)
            return 2
    elif argv and not argv[0].startswith("-"):
        root, files = None, [Path(a) for a in argv]
    else:
        print("usage: public.py FILE... | public.py --walk DIR | public.py --rates", file=sys.stderr)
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
